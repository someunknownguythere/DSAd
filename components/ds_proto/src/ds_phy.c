/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_phy.c
 * @brief Hiện thực lớp vật lý (PHY) cho giao thức 2 dây Pure Data-Strobe (D/S).
 *
 * Các cơ chế cốt lõi trong file:
 * - Mã hóa Pure Data-Strobe: `b != d_prev` đổi dây D, ngược lại đảo dây S.
 * - Xung Wake: kéo `(0,0)` trong 150 µs, pre-charge `(1,1)` 20 µs, nhả bus + phần còn lại của 200 µs gap.
 * - Khung truyền: SOF `(0,0)` -> các bit MSB-first -> Active Push-Pull STOP `(1,1)` pre-charge.
 * - Quy tắc A1 (Tx): tính `t_next = ds_hal_get_cycles() + hold_cycles` không cộng dồn sai số.
 * - Quy tắc B4: Tx không khóa critical section; Rx bọc toàn khung trong critical section.
 * - Quy tắc A2 (Rx): tách biệt xung Wake khỏi SOF khi `(0,0)` kéo dài `>= 80 µs`.
 * - Quy tắc A3 (Rx): chỉ đếm `right_samples` trên dây đổi trạng thái; `wrong_samples` gồm cả crosstalk.
 * - Glitch Reject (`<= 3` lần/bit), phát hiện `DS_VIOLATION`, `IDLE_QUALIFY`, và điểm thoát duy nhất `goto cleanup:`.
 */
#include "ds_phy.h"

#include <string.h>

#include "ds_config_priv.h"

/* Ghi 1 bit vừa giải mã vào bộ đệm theo thứ tự MSB-first (bit 7 trước, bit 0 sau). */
DS_ALWAYS_INLINE void phy_store_bit(uint8_t *buf, size_t bit_idx, uint8_t bit_val) {
    size_t byte_idx = bit_idx >> 3;
    uint8_t shift = (uint8_t)(7U - (bit_idx & 7U));
    if (bit_val != 0U) {
        buf[byte_idx] |= (uint8_t)(1U << shift);
    } else {
        buf[byte_idx] &= (uint8_t)~(1U << shift);
    }
}

/* Chờ bus được nhả về trạng thái IDLE `(1,1)` (0x03) trong giới hạn `timeout_us`. */
static ds_err_t phy_wait_idle_release(const ds_hal_port_t *p, uint32_t timeout_us) {
    uint32_t start = ds_hal_get_cycles();
    uint32_t limit = ds_hal_us_to_cycles(timeout_us);
    while (ds_hal_read_pair(p) != 0x03U) {
        if ((uint32_t)(ds_hal_get_cycles() - start) >= limit) {
            return DS_ERR_TIMEOUT_STOP;
        }
    }
    return DS_OK;
}

ds_err_t ds_phy_send_wake(ds_hal_port_t *p) {
    ds_err_t err = DS_OK;
    if (p == NULL || p->initialized == 0U) {
        return DS_ERR_ARG;
    }

    /* Dùng cường độ dòng lái thấp (drive_low = 1) cho xung Wake và chiếm quyền lái bus. */
    ds_hal_set_drive_if_changed(p, 1U);
    ds_hal_bus_acquire_tx(p);

    /* Kéo cả 2 dây về (0,0) trong thời gian T_wake (150 µs) để đánh thức Rx. */
    ds_hal_write_pair(p, 0U, 0U);
    ds_hal_delay_us(DS_T_WAKE_US);

    /* Chủ động pre-charge push-pull về (1,1) trong 20 µs để cạnh lên sắc nét trước khi nhả bus. */
    ds_hal_write_pair(p, 1U, 1U);
    ds_hal_delay_us(20U);

    /* Luôn nhả 2 chân về trạng thái an toàn INPUT + PULL-UP. */
    ds_hal_bus_release(p);

    /* Chờ nốt phần còn lại của khoảng nghỉ T_wake_gap (tổng 200 µs) để Rx kịp chuẩn bị nhận SYNC. */
    if (DS_T_WAKE_GAP_US > 20U) {
        ds_hal_delay_us(DS_T_WAKE_GAP_US - 20U);
    }
    return err;
}

ds_err_t ds_phy_wait_wake(ds_hal_port_t *p, uint32_t timeout_ms,
                          int64_t *t_wake_us_out) {
    if (p == NULL || p->initialized == 0U) {
        return DS_ERR_ARG;
    }

    const int64_t deadline_us = ds_hal_time_us() + (int64_t)timeout_ms * 1000LL;
    const uint32_t min_wake_cyc = ds_hal_us_to_cycles(DS_T_WAKE_MIN_VALID_US);

    while (true) {
        int64_t now_us = ds_hal_time_us();
        if (now_us >= deadline_us) {
            return DS_ERR_TIMEOUT_WAKE;
        }
        uint32_t rem_ms = (uint32_t)((deadline_us - now_us + 999LL) / 1000LL);
        /* Ngủ chờ ngắt cạnh xuống (hoặc polling fallback trên ESP8266) cho đến khi có hoạt động bus. */
        if (!ds_hal_wait_wake_irq(p, rem_ms)) {
            return DS_ERR_TIMEOUT_WAKE;
        }

        if (ds_hal_read_pair(p) != 0x00U) {
            /* Chờ nhanh 2 µs phòng trường hợp 1 dây xuống sớm hơn dây kia một chút (skew). */
            ds_hal_delay_us(2U);
            if (ds_hal_read_pair(p) != 0x00U) {
                continue;
            }
        }

        /* Chống rung (debounce): yêu cầu (0,0) giữ liên tục ít nhất DS_T_WAKE_MIN_VALID_US (80 µs)
         * để phân biệt xung Wake thật với xung nhiễu ngắn hoặc SOF. */
        uint32_t t_low_start = ds_hal_get_cycles();
        bool valid_low = true;
        while ((uint32_t)(ds_hal_get_cycles() - t_low_start) < min_wake_cyc) {
            if (ds_hal_read_pair(p) != 0x00U) {
                valid_low = false;
                break;
            }
        }
        if (!valid_low) {
            continue;
        }

        /* Chờ bên phát nhả xung Wake về lại mức IDLE (1,1). */
        if (phy_wait_idle_release(p, DS_T_WAKE_US + 500U) != DS_OK) {
            continue;
        }

        /* Ghi nhận mốc thời gian kết thúc Wake (t_wake) để đo tổng độ trễ phiên. */
        if (t_wake_us_out != NULL) {
            *t_wake_us_out = ds_hal_time_us();
        }
        return DS_OK;
    }
}

/* Kiểm chuẩn IDLE_QUALIFY: đảm bảo bus đứng yên ở (1,1) liên tục đủ T_idle_rearm(rate_id)
 * trước khi quay lại dò SOF, tránh bắt nhầm vào phần đuôi của khung lỗi trước đó. */
ds_err_t DS_IRAM_ATTR ds_phy_idle_qualify(const ds_hal_port_t *p,
                                          uint8_t rate_id,
                                          uint32_t timeout_us) {
    if (p == NULL || p->initialized == 0U) {
        return DS_ERR_ARG;
    }

    const uint32_t need_us = ds_config_idle_rearm_us(rate_id);
    const uint32_t need_cyc = ds_hal_us_to_cycles(need_us);
    const uint32_t to_cyc = ds_hal_us_to_cycles(timeout_us);
    const uint32_t t_start = ds_hal_get_cycles();

    bool in_idle = false;
    uint32_t t_idle_start = 0U;

    while ((uint32_t)(ds_hal_get_cycles() - t_start) < to_cyc) {
        if (ds_hal_read_pair(p) == 0x03U) {
            uint32_t now = ds_hal_get_cycles();
            if (!in_idle) {
                /* Bắt đầu đếm khoảng rỗi liên tục mới. */
                in_idle = true;
                t_idle_start = now;
            } else if ((uint32_t)(now - t_idle_start) >= need_cyc) {
                return DS_OK;
            }
        } else {
            /* Bus bị kéo xuống -> đặt lại bộ đếm rỗi. */
            in_idle = false;
        }
    }

    return DS_ERR_TIMEOUT_STOP;
}

ds_err_t DS_IRAM_ATTR ds_phy_send_raw(ds_hal_port_t *p, const uint8_t *buf,
                                      size_t len, uint8_t rate_id,
                                      int64_t *t_end_us_out) {
    ds_err_t err = DS_OK;
    if (p == NULL || buf == NULL || len == 0U ||
        rate_id >= DS_RATE_COUNT || p->initialized == 0U) {
        return DS_ERR_ARG;
    }

    const ds_rate_profile_t *prof = ds_config_get_rate(rate_id);
    const uint32_t hold_cyc = prof->hold_cycles;

    /* Cập nhật cường độ dòng lái phù hợp với tốc độ hiện tại (chỉ ghi phần cứng nếu đổi). */
    ds_hal_set_drive_if_changed(p, prof->drive_low);

    /* Quy tắc B4: Tx KHÔNG bọc khung phát trong critical section để không khóa ngắt hệ thống. */
    ds_hal_bus_acquire_tx(p);

    /* SOF: kéo đồng thời (1,1) -> (0,0) và giữ trong 1 * T_hold để báo đầu khung. */
    ds_hal_write_pair(p, 0U, 0U);
    /* Quy tắc A1: neo mốc bit tiếp theo vào thời điểm ghi cạnh thực tế (không cộng dồn),
     * đảm bảo nếu có trễ ngắt/CPU nhỏ thì thời gian giữ mỗi bit vẫn >= T_hold. */
    uint32_t t_next = ds_hal_get_cycles() + hold_cyc;
    uint8_t d_prev = 0U;
    uint8_t s_prev = 0U;

    /* Mã hóa Pure Data-Strobe cho từng byte (MSB-first):
     * - Nếu bit dữ liệu `b != d_prev`: đổi dây D sang `b`, giữ nguyên dây S.
     * - Nếu `b == d_prev`: giữ nguyên dây D, đảo trạng thái dây S (`s_prev ^ 1`). */
    for (size_t i = 0U; i < len; i++) {
        uint8_t byte_val = buf[i];
        for (int bit = 7; bit >= 0; bit--) {
            uint8_t b = (uint8_t)((byte_val >> (uint8_t)bit) & 1U);
            uint8_t d_new = d_prev;
            uint8_t s_new = s_prev;

            if (b != d_prev) {
                d_new = b;
            } else {
                s_new = (uint8_t)(s_prev ^ 1U);
            }

            ds_hal_wait_until(t_next);
            ds_hal_write_pair(p, d_new, s_new);
            /* Quy tắc A1: tính lại t_next từ chu kỳ hiện tại sau mỗi lần ghi cạnh. */
            t_next = ds_hal_get_cycles() + hold_cyc;
            d_prev = d_new;
            s_prev = s_new;
        }
    }

    /* STOP: chủ động kéo push-pull pre-charge (1,1) trong 1 * T_hold để sạc nhanh điện dung dây
     * rồi mới nhả về pull-up, giúp Rx nhận STOP dứt khoát và tránh phản xạ. */
    ds_hal_wait_until(t_next);
    ds_hal_write_pair(p, 1U, 1U);
    t_next = ds_hal_get_cycles() + hold_cyc;
    ds_hal_wait_until(t_next);

    /* Điểm thoát duy nhất: LUÔN nhả chân về INPUT + PULL-UP trước khi rời hàm. */
    ds_hal_bus_release(p);
    if (t_end_us_out != NULL) {
        *t_end_us_out = ds_hal_time_us();
    }
    return err;
}

/* Chẩn đoán nguyên nhân hết thời gian chờ bit dựa trên trạng thái 2 dây:
 * - raw == 0x01 (D=1, S=0): nghi đứt/hở dây D (bị kéo lên pull-up) hoặc kẹt S.
 * - raw == 0x02 (D=0, S=1): nghi đứt/hở dây S hoặc kẹt D.
 * - Khác: lỗi timeout bit thông thường. */
static ds_err_t DS_IRAM_ATTR phy_diagnose_timeout(uint8_t raw) {
    if (raw == 0x01U) {
        return DS_ERR_WIRE_OPEN_D;
    }
    if (raw == 0x02U) {
        return DS_ERR_WIRE_OPEN_S;
    }
    return DS_ERR_TIMEOUT_BIT;
}

ds_err_t DS_IRAM_ATTR ds_phy_recv_raw(ds_hal_port_t *p, uint8_t *buf,
                                      size_t max_len, size_t fixed_len,
                                      ds_phy_len_cb_t len_cb, void *cb_ctx,
                                      uint8_t rate_id, uint32_t sof_timeout_us,
                                      size_t *out_len,
                                      ds_phy_rx_metrics_t *metrics) {
    ds_err_t err = DS_OK;
    bool in_crit = false;
    size_t total_bytes = (fixed_len > 0U) ? fixed_len : 1U;
    ds_phy_rx_metrics_t local_m;
    memset(&local_m, 0, sizeof(local_m));

    if (out_len != NULL) {
        *out_len = 0U;
    }
    if (p == NULL || buf == NULL || max_len == 0U ||
        rate_id >= DS_RATE_COUNT || p->initialized == 0U) {
        return DS_ERR_ARG;
    }
    if (fixed_len > max_len) {
        return DS_ERR_BAD_LEN;
    }

    const ds_rate_profile_t *prof = ds_config_get_rate(rate_id);
    const uint32_t win_start = prof->win_start_cycles;
    const uint32_t win_step = prof->win_step_cycles;
    const uint8_t vote_n = prof->vote_n;
    const uint8_t vote_thresh = prof->vote_thresh;
    const uint32_t bit_to_cyc = ds_hal_us_to_cycles(DS_T_BIT_TIMEOUT_US);
    const uint32_t wake_min_cyc = ds_hal_us_to_cycles(DS_T_WAKE_MIN_VALID_US);

    /* Bước 1: Chờ SOF (0,0) với bộ lọc 2 mẫu liên tiếp (chưa vào critical section để không khóa ngắt khi chờ rỗi). */
    const int64_t sof_deadline_us = ds_hal_time_us() + (int64_t)sof_timeout_us;
    bool got_sof = false;
    uint32_t t_sof_start = 0U;

    while (ds_hal_time_us() < sof_deadline_us) {
        if (ds_hal_read_pair(p) == 0x00U) {
            if (ds_hal_read_pair(p) == 0x00U) {
                t_sof_start = ds_hal_get_cycles();
                got_sof = true;
                break;
            }
        }
    }
    if (!got_sof) {
        err = DS_ERR_TIMEOUT_SOF;
        goto cleanup;
    }

    /* Quy tắc B4: bọc toàn bộ quá trình nhận khung trong critical section
     * (tối đa ~6.48 ms ở RATE 0) để đảm bảo chính xác tuyệt đối thời điểm lấy mẫu từng bit. */
    ds_hal_crit_enter(p);
    in_crit = true;

    /* Bước 2: Chờ cạnh chuyển mạch đầu tiên của bit 0, đồng thời tách biệt xung Wake khỏi SOF (Quy tắc A2). */
    uint8_t prev = 0x00U;
    uint8_t raw = 0x00U;
    uint32_t t_edge = 0U;

    while (true) {
        raw = ds_hal_read_pair(p);
        uint32_t now = ds_hal_get_cycles();
        if (raw != 0x00U) {
            t_edge = now;
            break;
        }
        if ((uint32_t)(now - t_sof_start) >= wake_min_cyc) {
            /* Quy tắc A2: (0,0) giữ liên tục >= 80 µs -> đây là xung Wake, KHÔNG phải DS_VIOLATION.
             * Thoát critical section trước khi chờ bus nhả về (1,1) rồi báo DS_ERR_WAKE_DETECTED. */
            ds_hal_crit_exit(p);
            in_crit = false;
            (void)phy_wait_idle_release(p, DS_T_WAKE_US + 500U);
            err = DS_ERR_WAKE_DETECTED;
            goto cleanup;
        }
    }

    /* Bước 3-5: Giải mã từng byte (MSB-first) bằng biểu quyết đa số neo theo cạnh chuyển mạch. */
    size_t bit_idx = 0U;
    while (bit_idx < total_bytes * 8U) {
        uint8_t glitches_this_bit = 0U;
        uint32_t t_wait_start = (bit_idx == 0U) ? t_edge : ds_hal_get_cycles();
        bool have_first_edge = (bit_idx == 0U);

        while (true) {
            /* Chờ phát hiện cạnh thay đổi trên ít nhất 1 trong 2 dây D/S. */
            if (!have_first_edge) {
                while (true) {
                    raw = ds_hal_read_pair(p);
                    uint32_t now = ds_hal_get_cycles();
                    if (raw != prev) {
                        t_edge = now;
                        break;
                    }
                    if ((uint32_t)(now - t_wait_start) >= bit_to_cyc) {
                        err = phy_diagnose_timeout(raw);
                        goto cleanup;
                    }
                }
            }
            have_first_edge = false;

            /* Biểu quyết đa số (Majority Vote) trên N mẫu lẻ trong cửa sổ [20% .. 75%] * T_hold
             * tính từ cạnh chuyển mạch `t_edge` để loại bỏ nhiễu cạnh và rung tín hiệu. */
            uint32_t t_samp = t_edge + win_start;
            uint8_t d_ones = 0U;
            uint8_t s_ones = 0U;

            for (uint8_t s_i = 0U; s_i < vote_n; s_i++) {
                ds_hal_wait_until(t_samp);
                uint8_t sr = ds_hal_read_pair(p);
                d_ones = (uint8_t)(d_ones + (sr & 1U));
                s_ones = (uint8_t)(s_ones + ((sr >> 1) & 1U));
                t_samp += win_step;
            }

            uint8_t d_curr = (d_ones >= vote_thresh) ? 1U : 0U;
            uint8_t s_curr = (s_ones >= vote_thresh) ? 1U : 0U;
            uint8_t curr = (uint8_t)(d_curr | (s_curr << 1));

            /* Glitch Reject: nếu sau biểu quyết đa số trạng thái vẫn bằng `prev`, cạnh vừa bắt
             * chỉ là xung nhiễu ngắn. Cho phép bỏ qua tối đa DS_MAX_GLITCH_PER_BIT (<= 3) lần/bit. */
            if (curr == prev) {
                local_m.glitch_count++;
                glitches_this_bit++;
                if (glitches_this_bit > DS_MAX_GLITCH_PER_BIT) {
                    err = DS_ERR_GLITCH_FLOOD;
                    goto cleanup;
                }
                continue;
            }

            /* Kiểm tra vi phạm mã Data-Strobe (DS_VIOLATION): theo luật Pure D-S, trong mỗi bit
             * chỉ được phép có ĐÚNG 1 dây đổi trạng thái; cả 2 dây cùng đổi là lỗi vật lý nghiêm trọng. */
            uint8_t d_prev = (uint8_t)(prev & 1U);
            uint8_t s_prev = (uint8_t)((prev >> 1) & 1U);
            if (d_curr != d_prev && s_curr != s_prev) {
                local_m.ds_violations++;
                err = DS_ERR_DS_VIOLATION;
                goto cleanup;
            }

            /* Quy tắc A3:
             * - `right_samples` CHỈ cộng số mẫu đúng của dây vừa chuyển trạng thái.
             * - `wrong_samples` cộng cả mẫu sai trên dây đổi trạng thái lẫn mẫu sai (crosstalk)
             *   trên dây đứng yên để phát hiện sớm suy hao hoặc nhiễu xuyên âm. */
            uint8_t d_right = (d_curr != 0U) ? d_ones : (uint8_t)(vote_n - d_ones);
            uint8_t d_wrong = (uint8_t)(vote_n - d_right);
            uint8_t s_right = (s_curr != 0U) ? s_ones : (uint8_t)(vote_n - s_ones);
            uint8_t s_wrong = (uint8_t)(vote_n - s_right);

            if (d_curr != d_prev) {
                local_m.right_samples += (uint32_t)d_right;
                local_m.wrong_samples += (uint32_t)d_wrong + (uint32_t)s_wrong;
            } else {
                local_m.right_samples += (uint32_t)s_right;
                local_m.wrong_samples += (uint32_t)s_wrong + (uint32_t)d_wrong;
            }

            /* Giá trị bit giải mã chính là mức logic của dây D (`d_curr`). */
            phy_store_bit(buf, bit_idx, d_curr);
            prev = curr;
            break;
        }

        /* Bước 6: Sau khi nhận đủ 8 bit của HDR0 (byte 0), gọi callback để biết tổng số byte khung. */
        if (bit_idx == 7U && fixed_len == 0U && len_cb != NULL) {
            size_t expected = len_cb(buf[0], cb_ctx);
            if (expected < 4U || expected > max_len) {
                err = DS_ERR_BAD_LEN;
                goto cleanup;
            }
            total_bytes = expected;
        }
        bit_idx++;
    }

    /* Xác nhận điều kiện STOP (1,1): nếu trạng thái cuối chưa là (1,1) thì chờ cạnh lên về (1,1). */
    if (prev != 0x03U) {
        uint32_t t_stop_start = ds_hal_get_cycles();
        bool got_stop = false;
        while ((uint32_t)(ds_hal_get_cycles() - t_stop_start) < bit_to_cyc) {
            if (ds_hal_read_pair(p) == 0x03U) {
                got_stop = true;
                break;
            }
        }
        if (!got_stop) {
            err = DS_ERR_TIMEOUT_STOP;
            goto cleanup;
        }
    }

cleanup:
    /* Điểm thoát duy nhất (single-exit cleanup): luôn bảo đảm thoát critical section,
     * chốt dấu thời gian kết thúc khung và trả về chỉ số đo + chiều dài hợp lệ. */
    if (in_crit) {
        ds_hal_crit_exit(p);
    }
    local_m.t_frame_end_us = ds_hal_time_us();
    if (metrics != NULL) {
        *metrics = local_m;
    }
    if (out_len != NULL) {
        *out_len = (err == DS_OK) ? total_bytes : 0U;
    }
    return err;
}
