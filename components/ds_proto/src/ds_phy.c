/* Giao thức DSAd — Data Strobe Adaptive Transfer protocol (thư viện ds_proto) */
/**
 * @file ds_phy.c
 * @brief Hiện thực lớp vật lý (PHY) cho giao thức 2 dây Pure Data-Strobe (D/S).
 *
 * Các cơ chế cốt lõi trong file:
 * - Mã hóa Pure Data-Strobe: `b != d_prev` đổi dây D, ngược lại đảo dây S.
 * - Xung Wake: kéo `(0,0)` trong 150 µs, pre-charge `(1,1)` 20 µs, nhả bus + phần còn lại của 200 µs gap.
 * - Khung truyền: SOF `(0,0)` (sàn `>= 3 µs` trên fast-path) -> các bit MSB-first (chỉ ghi 1 dây đổi) -> Active Push-Pull STOP `(1,1)`.
 * - 3 bộ giải mã RX tách biệt để tối ưu thanh ghi: `phy_recv_fast_1pt()` (`vote_n=1`, `R8..R13`, bitmask 20%),
 *   `phy_recv_fast_vote()` (`vote_n=9/7/5`, `R0..R7`, `[15%..55%]`), và `phy_recv_mock()` (HAL giả lập).
 * - Quy tắc A1 (Tx): tính `t_next = cycles + hold_cycles` không cộng dồn sai số.
 * - Quy tắc B4: Tx không khóa critical section; Rx bọc toàn khung trong critical section.
 * - Quy tắc A2 (Rx): tách biệt xung Wake khỏi SOF khi `(0,0)` kéo dài `>= 80 µs`.
 * - Quy tắc A3 (Rx): chỉ đếm `right_samples` trên dây đổi trạng thái; `wrong_samples` gồm cả crosstalk.
 * - Glitch Reject (`<= 3` lần/bit), phát hiện `DS_VIOLATION`, `IDLE_QUALIFY`, và điểm thoát duy nhất `goto cleanup:`.
 */
#include "ds_phy.h"

#include <string.h>

#include "ds_config_priv.h"

/* Chờ bus được nhả về trạng thái IDLE `(1,1)` (0x03) trong giới hạn `timeout_us`. */
static ds_err_t DS_IRAM_ATTR phy_wait_idle_release(const ds_hal_port_t *p, uint32_t timeout_us) {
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

    if (p->reg_w1ts != NULL) {
        /* Fast-path trực tiếp thanh ghi (0 lời gọi hàm con, chỉ ghi đúng 1 dây đổi mỗi bit). */
        volatile uint32_t *const w1ts = p->reg_w1ts;
        volatile uint32_t *const w1tc = p->reg_w1tc;
        const uint32_t mask_d = p->mask_d;
        const uint32_t mask_s = p->mask_s;
        const uint32_t mask_pair = mask_d | mask_s;

        /* SOF: giữ (0,0) tối thiểu 3 µs để Rx kịp vào critical section trước cạnh Bit 0 ở R8..R13 (vẫn << 80 µs Wake). */
        const uint32_t min_sof_cyc = 3U * p->cpu_mhz;
        const uint32_t sof_cyc = (hold_cyc > min_sof_cyc) ? hold_cyc : min_sof_cyc;
        *w1tc = mask_pair;
        uint32_t t_next = ds_hal_fast_cycles() + sof_cyc;
        uint8_t d_prev = 0U;
        uint8_t s_prev = 0U;

        for (size_t i = 0U; i < len; i++) {
            uint8_t byte_val = buf[i];
            for (uint8_t bit = 0U; bit < 8U; bit++) {
                uint8_t b = (uint8_t)(byte_val >> 7);
                byte_val = (uint8_t)(byte_val << 1);
                volatile uint32_t *reg;
                uint32_t m;
                if (b != d_prev) {
                    reg = b ? w1ts : w1tc;
                    m = mask_d;
                    d_prev = b;
                } else {
                    s_prev = (uint8_t)(s_prev ^ 1U);
                    reg = s_prev ? w1ts : w1tc;
                    m = mask_s;
                }
                while ((int32_t)(ds_hal_fast_cycles() - t_next) < 0) {}
                *reg = m;
                t_next = ds_hal_fast_cycles() + hold_cyc;
            }
        }

        /* STOP: kéo push-pull pre-charge (1,1) trong 1 * T_hold trước khi nhả bus. */
        while ((int32_t)(ds_hal_fast_cycles() - t_next) < 0) {}
        *w1ts = mask_pair;
        t_next = ds_hal_fast_cycles() + hold_cyc;
        while ((int32_t)(ds_hal_fast_cycles() - t_next) < 0) {}
    } else {
        /* Fallback di động cho Mock HAL. */
        ds_hal_write_pair(p, 0U, 0U);
        uint32_t t_next = ds_hal_get_cycles() + hold_cyc;
        uint8_t d_prev = 0U;
        uint8_t s_prev = 0U;

        for (size_t i = 0U; i < len; i++) {
            uint8_t byte_val = buf[i];
            for (uint8_t bit = 0U; bit < 8U; bit++) {
                uint8_t b = (uint8_t)(byte_val >> 7);
                byte_val = (uint8_t)(byte_val << 1);
                if (b != d_prev) {
                    d_prev = b;
                } else {
                    s_prev = (uint8_t)(s_prev ^ 1U);
                }
                ds_hal_wait_until(t_next);
                ds_hal_write_pair(p, d_prev, s_prev);
                t_next = ds_hal_get_cycles() + hold_cyc;
            }
        }
        ds_hal_wait_until(t_next);
        ds_hal_write_pair(p, 1U, 1U);
        t_next = ds_hal_get_cycles() + hold_cyc;
        ds_hal_wait_until(t_next);
    }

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

static ds_err_t DS_IRAM_ATTR phy_diagnose_timeout_mask(uint32_t rv_m,
                                                       uint32_t mask_d,
                                                       uint32_t mask_s) {
    uint8_t raw = (uint8_t)(((rv_m & mask_d) ? 1U : 0U) |
                            ((rv_m & mask_s) ? 2U : 0U));
    return phy_diagnose_timeout(raw);
}

/* Chờ SOF (0,0) 2 mẫu liên tiếp, vào critical section và bắt cạnh Bit 0.
 * - Nếu (0,0) giữ >= 80 µs: nhả critical section, chờ thả bus và trả DS_ERR_WAKE_DETECTED.
 * - Nếu trả DS_OK: critical section ĐANG ĐƯỢC GIỮ, caller chịu trách nhiệm gọi ds_hal_crit_exit(). */
static ds_err_t DS_IRAM_ATTR phy_wait_sof_and_edge_fast(ds_hal_port_t *p,
                                                        uint32_t sof_timeout_us,
                                                        uint32_t *t_edge_out) {
    volatile const uint32_t *const in_reg = p->reg_in;
    const uint32_t mask_pair = p->mask_d | p->mask_s;
    const uint32_t wake_min_cyc = DS_T_WAKE_MIN_VALID_US * p->cpu_mhz;

    uint32_t t_sof_start = 0U;
    bool got_sof = false;
    uint32_t rem_us = sof_timeout_us;
    while (rem_us > 0U && !got_sof) {
        uint32_t slice_us = (rem_us > 1000000U) ? 1000000U : rem_us;
        uint32_t slice_cyc = slice_us * p->cpu_mhz;
        uint32_t t0 = ds_hal_fast_cycles();
        while (true) {
            if ((*in_reg & mask_pair) == 0U && (*in_reg & mask_pair) == 0U) {
                t_sof_start = ds_hal_fast_cycles();
                got_sof = true;
                break;
            }
            if ((uint32_t)(ds_hal_fast_cycles() - t0) >= slice_cyc) {
                break;
            }
        }
        rem_us -= slice_us;
    }
    if (!got_sof) {
        return DS_ERR_TIMEOUT_SOF;
    }

    ds_hal_crit_enter(p);
    while (true) {
        uint32_t rv = *in_reg;
        uint32_t now = ds_hal_fast_cycles();
        if ((rv & mask_pair) != 0U) {
            *t_edge_out = now;
            return DS_OK;
        }
        if ((uint32_t)(now - t_sof_start) >= wake_min_cyc) {
            ds_hal_crit_exit(p);
            (void)phy_wait_idle_release(p, DS_T_WAKE_US + 500U);
            return DS_ERR_WAKE_DETECTED;
        }
    }
}

/* Chờ điều kiện STOP (1,1) nếu bit cuối cùng chưa nằm ở mức (1,1). */
static ds_err_t DS_IRAM_ATTR phy_wait_stop_fast(const ds_hal_port_t *p,
                                                uint32_t prev_m,
                                                uint32_t bit_to_cyc) {
    volatile const uint32_t *const in_reg = p->reg_in;
    const uint32_t mask_pair = p->mask_d | p->mask_s;
    if (prev_m == mask_pair) {
        return DS_OK;
    }
    uint32_t t_stop_start = ds_hal_fast_cycles();
    while ((uint32_t)(ds_hal_fast_cycles() - t_stop_start) < bit_to_cyc) {
        if ((*in_reg & mask_pair) == mask_pair) {
            return DS_OK;
        }
    }
    return DS_ERR_TIMEOUT_STOP;
}

/* Fast-path IRAM lấy mẫu đơn 1 điểm bằng bitmask cho RATE 8..13 (vote_n == 1). */
static ds_err_t DS_IRAM_ATTR phy_recv_fast_1pt(ds_hal_port_t *p, uint8_t *buf,
                                               size_t max_len, size_t fixed_len,
                                               ds_phy_len_cb_t len_cb, void *cb_ctx,
                                               const ds_rate_profile_t *prof,
                                               uint32_t sof_timeout_us,
                                               size_t *out_len,
                                               ds_phy_rx_metrics_t *local_m) {
    volatile const uint32_t *const in_reg = p->reg_in;
    const uint32_t mask_d = p->mask_d;
    const uint32_t mask_s = p->mask_s;
    const uint32_t mask_pair = mask_d | mask_s;
    const uint32_t win_start = prof->win_start_cycles;
    const uint32_t bit_to_cyc = DS_T_BIT_TIMEOUT_US * p->cpu_mhz;

    uint32_t t_edge = 0U;
    ds_err_t err = phy_wait_sof_and_edge_fast(p, sof_timeout_us, &t_edge);
    if (err != DS_OK) {
        return err;
    }

    size_t total_bytes = (fixed_len > 0U) ? fixed_len : 1U;
    size_t byte_idx = 0U;
    uint32_t prev_m = 0U;
    bool have_first_edge = true;

    while (byte_idx < total_bytes) {
        uint8_t cur_byte = 0U;
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            uint8_t glitches_this_bit = 0U;
            uint32_t t_wait_start = t_edge;

            while (true) {
                if (!have_first_edge) {
                    while (true) {
                        uint32_t rv_m = *in_reg & mask_pair;
                        uint32_t now = ds_hal_fast_cycles();
                        if (rv_m != prev_m) {
                            t_edge = now;
                            break;
                        }
                        if ((uint32_t)(now - t_wait_start) >= bit_to_cyc) {
                            err = phy_diagnose_timeout_mask(rv_m, mask_d, mask_s);
                            goto cleanup;
                        }
                    }
                }
                have_first_edge = false;

                uint32_t t_samp = t_edge + win_start;
                while ((int32_t)(ds_hal_fast_cycles() - t_samp) < 0) {}
                uint32_t rv_m = *in_reg & mask_pair;
                uint32_t changed = rv_m ^ prev_m;

                if (changed == 0U) {
                    local_m->glitch_count++;
                    glitches_this_bit++;
                    if (glitches_this_bit > DS_MAX_GLITCH_PER_BIT) {
                        err = DS_ERR_GLITCH_FLOOD;
                        goto cleanup;
                    }
                    continue;
                }
                if (changed == mask_pair) {
                    local_m->ds_violations++;
                    err = DS_ERR_DS_VIOLATION;
                    goto cleanup;
                }

                cur_byte = (uint8_t)((cur_byte << 1) | ((rv_m & mask_d) ? 1U : 0U));
                prev_m = rv_m;
                break;
            }
        }

        buf[byte_idx++] = cur_byte;
        if (byte_idx == 1U && fixed_len == 0U && len_cb != NULL) {
            size_t expected = len_cb(buf[0], cb_ctx);
            if (expected < 4U || expected > max_len) {
                err = DS_ERR_BAD_LEN;
                goto cleanup;
            }
            total_bytes = expected;
        }
    }

    err = phy_wait_stop_fast(p, prev_m, bit_to_cyc);

cleanup:
    ds_hal_crit_exit(p);
    if (err == DS_OK) {
        local_m->right_samples = (uint32_t)(total_bytes * 8U);
    }
    if (out_len != NULL) {
        *out_len = (err == DS_OK) ? total_bytes : 0U;
    }
    return err;
}

/* Fast-path IRAM bỏ phiếu đa số cho RATE 0..7 (vote_n > 1). */
static ds_err_t DS_IRAM_ATTR phy_recv_fast_vote(ds_hal_port_t *p, uint8_t *buf,
                                                size_t max_len, size_t fixed_len,
                                                ds_phy_len_cb_t len_cb, void *cb_ctx,
                                                const ds_rate_profile_t *prof,
                                                uint32_t sof_timeout_us,
                                                size_t *out_len,
                                                ds_phy_rx_metrics_t *local_m) {
    volatile const uint32_t *const in_reg = p->reg_in;
    const uint32_t mask_d = p->mask_d;
    const uint32_t mask_s = p->mask_s;
    const uint32_t mask_pair = mask_d | mask_s;
    const uint32_t win_start = prof->win_start_cycles;
    const uint32_t win_step = prof->win_step_cycles;
    const uint8_t vote_n = prof->vote_n;
    const uint8_t vote_thresh = prof->vote_thresh;
    const uint32_t bit_to_cyc = DS_T_BIT_TIMEOUT_US * p->cpu_mhz;

    uint32_t t_edge = 0U;
    ds_err_t err = phy_wait_sof_and_edge_fast(p, sof_timeout_us, &t_edge);
    if (err != DS_OK) {
        return err;
    }

    size_t total_bytes = (fixed_len > 0U) ? fixed_len : 1U;
    size_t byte_idx = 0U;
    uint8_t prev = 0x00U;
    uint32_t prev_m = 0U;
    uint32_t right_sum = 0U;
    uint32_t wrong_sum = 0U;
    bool have_first_edge = true;

    while (byte_idx < total_bytes) {
        uint8_t cur_byte = 0U;
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            uint8_t glitches_this_bit = 0U;
            uint32_t t_wait_start = t_edge;

            while (true) {
                if (!have_first_edge) {
                    while (true) {
                        uint32_t rv_m = *in_reg & mask_pair;
                        uint32_t now = ds_hal_fast_cycles();
                        if (rv_m != prev_m) {
                            t_edge = now;
                            break;
                        }
                        if ((uint32_t)(now - t_wait_start) >= bit_to_cyc) {
                            err = phy_diagnose_timeout_mask(rv_m, mask_d, mask_s);
                            goto cleanup;
                        }
                    }
                }
                have_first_edge = false;

                uint32_t t_samp = t_edge + win_start;
                uint8_t d_ones = 0U;
                uint8_t s_ones = 0U;
                for (uint8_t s_i = 0U; s_i < vote_n; s_i++) {
                    while ((int32_t)(ds_hal_fast_cycles() - t_samp) < 0) {}
                    uint32_t rv = *in_reg;
                    if (rv & mask_d) d_ones++;
                    if (rv & mask_s) s_ones++;
                    t_samp += win_step;
                }

                uint8_t d_curr = (d_ones >= vote_thresh) ? 1U : 0U;
                uint8_t s_curr = (s_ones >= vote_thresh) ? 1U : 0U;
                uint8_t curr = (uint8_t)(d_curr | (s_curr << 1));
                uint8_t diff = (uint8_t)(curr ^ prev);

                if (diff == 0U) {
                    local_m->glitch_count++;
                    glitches_this_bit++;
                    if (glitches_this_bit > DS_MAX_GLITCH_PER_BIT) {
                        err = DS_ERR_GLITCH_FLOOD;
                        goto cleanup;
                    }
                    continue;
                }
                if (diff == 3U) {
                    local_m->ds_violations++;
                    err = DS_ERR_DS_VIOLATION;
                    goto cleanup;
                }

                uint8_t d_right = d_curr ? d_ones : (uint8_t)(vote_n - d_ones);
                uint8_t s_right = s_curr ? s_ones : (uint8_t)(vote_n - s_ones);
                right_sum += (diff == 1U) ? (uint32_t)d_right : (uint32_t)s_right;
                wrong_sum += (uint32_t)(vote_n - d_right) + (uint32_t)(vote_n - s_right);

                cur_byte = (uint8_t)((cur_byte << 1) | d_curr);
                prev = curr;
                prev_m = (d_curr ? mask_d : 0U) | (s_curr ? mask_s : 0U);
                break;
            }
        }

        buf[byte_idx++] = cur_byte;
        if (byte_idx == 1U && fixed_len == 0U && len_cb != NULL) {
            size_t expected = len_cb(buf[0], cb_ctx);
            if (expected < 4U || expected > max_len) {
                err = DS_ERR_BAD_LEN;
                goto cleanup;
            }
            total_bytes = expected;
        }
    }

    err = phy_wait_stop_fast(p, prev_m, bit_to_cyc);

cleanup:
    local_m->right_samples = right_sum;
    local_m->wrong_samples = wrong_sum;
    ds_hal_crit_exit(p);
    if (out_len != NULL) {
        *out_len = (err == DS_OK) ? total_bytes : 0U;
    }
    return err;
}

/* Fallback di động cho Mock HAL (khi `p->reg_in == NULL`). */
static ds_err_t phy_recv_mock(ds_hal_port_t *p, uint8_t *buf,
                              size_t max_len, size_t fixed_len,
                              ds_phy_len_cb_t len_cb, void *cb_ctx,
                              const ds_rate_profile_t *prof,
                              uint32_t sof_timeout_us,
                              size_t *out_len,
                              ds_phy_rx_metrics_t *local_m) {
    const uint32_t bit_to_cyc = ds_hal_us_to_cycles(DS_T_BIT_TIMEOUT_US);
    const uint32_t wake_min_cyc = ds_hal_us_to_cycles(DS_T_WAKE_MIN_VALID_US);
    const int64_t sof_deadline_us = ds_hal_time_us() + (int64_t)sof_timeout_us;
    uint32_t t_sof_start = 0U;

    while (true) {
        if (ds_hal_time_us() >= sof_deadline_us) {
            return DS_ERR_TIMEOUT_SOF;
        }
        if (ds_hal_read_pair(p) == 0x00U && ds_hal_read_pair(p) == 0x00U) {
            t_sof_start = ds_hal_get_cycles();
            break;
        }
    }

    ds_hal_crit_enter(p);
    uint32_t t_edge = 0U;
    while (true) {
        uint8_t raw = ds_hal_read_pair(p);
        uint32_t now = ds_hal_get_cycles();
        if (raw != 0x00U) {
            t_edge = now;
            break;
        }
        if ((uint32_t)(now - t_sof_start) >= wake_min_cyc) {
            ds_hal_crit_exit(p);
            (void)phy_wait_idle_release(p, DS_T_WAKE_US + 500U);
            return DS_ERR_WAKE_DETECTED;
        }
    }

    ds_err_t err = DS_OK;
    size_t total_bytes = (fixed_len > 0U) ? fixed_len : 1U;
    size_t byte_idx = 0U;
    uint8_t prev = 0x00U;
    bool have_first_edge = true;

    while (byte_idx < total_bytes) {
        uint8_t cur_byte = 0U;
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            uint8_t glitches_this_bit = 0U;
            uint32_t t_wait_start = t_edge;

            while (true) {
                if (!have_first_edge) {
                    while (true) {
                        uint8_t raw = ds_hal_read_pair(p);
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

                uint32_t t_samp = t_edge + prof->win_start_cycles;
                uint8_t d_ones = 0U;
                uint8_t s_ones = 0U;
                for (uint8_t s_i = 0U; s_i < prof->vote_n; s_i++) {
                    ds_hal_wait_until(t_samp);
                    uint8_t sr = ds_hal_read_pair(p);
                    d_ones = (uint8_t)(d_ones + (sr & 1U));
                    s_ones = (uint8_t)(s_ones + ((sr >> 1) & 1U));
                    t_samp += prof->win_step_cycles;
                }

                uint8_t d_curr = (d_ones >= prof->vote_thresh) ? 1U : 0U;
                uint8_t s_curr = (s_ones >= prof->vote_thresh) ? 1U : 0U;
                uint8_t curr = (uint8_t)(d_curr | (s_curr << 1));
                uint8_t diff = (uint8_t)(curr ^ prev);

                if (diff == 0U) {
                    local_m->glitch_count++;
                    glitches_this_bit++;
                    if (glitches_this_bit > DS_MAX_GLITCH_PER_BIT) {
                        err = DS_ERR_GLITCH_FLOOD;
                        goto cleanup;
                    }
                    continue;
                }
                if (diff == 3U) {
                    local_m->ds_violations++;
                    err = DS_ERR_DS_VIOLATION;
                    goto cleanup;
                }

                uint8_t d_right = d_curr ? d_ones : (uint8_t)(prof->vote_n - d_ones);
                uint8_t s_right = s_curr ? s_ones : (uint8_t)(prof->vote_n - s_ones);
                local_m->right_samples += (diff == 1U) ? (uint32_t)d_right : (uint32_t)s_right;
                local_m->wrong_samples += (uint32_t)(prof->vote_n - d_right) + (uint32_t)(prof->vote_n - s_right);

                cur_byte = (uint8_t)((cur_byte << 1) | d_curr);
                prev = curr;
                break;
            }
        }

        buf[byte_idx++] = cur_byte;
        if (byte_idx == 1U && fixed_len == 0U && len_cb != NULL) {
            size_t expected = len_cb(buf[0], cb_ctx);
            if (expected < 4U || expected > max_len) {
                err = DS_ERR_BAD_LEN;
                goto cleanup;
            }
            total_bytes = expected;
        }
    }

    if (prev != 0x03U) {
        uint32_t t_stop_start = ds_hal_get_cycles();
        err = DS_ERR_TIMEOUT_STOP;
        while ((uint32_t)(ds_hal_get_cycles() - t_stop_start) < bit_to_cyc) {
            if (ds_hal_read_pair(p) == 0x03U) {
                err = DS_OK;
                break;
            }
        }
    }

cleanup:
    ds_hal_crit_exit(p);
    if (out_len != NULL) {
        *out_len = (err == DS_OK) ? total_bytes : 0U;
    }
    return err;
}

ds_err_t DS_IRAM_ATTR ds_phy_recv_raw(ds_hal_port_t *p, uint8_t *buf,
                                      size_t max_len, size_t fixed_len,
                                      ds_phy_len_cb_t len_cb, void *cb_ctx,
                                      uint8_t rate_id, uint32_t sof_timeout_us,
                                      size_t *out_len,
                                      ds_phy_rx_metrics_t *metrics) {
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

    ds_phy_rx_metrics_t local_m;
    memset(&local_m, 0, sizeof(local_m));
    const ds_rate_profile_t *prof = ds_config_get_rate(rate_id);

    ds_err_t err;
    if (p->reg_in == NULL) {
        err = phy_recv_mock(p, buf, max_len, fixed_len, len_cb, cb_ctx, prof,
                            sof_timeout_us, out_len, &local_m);
    } else if (prof->vote_n == 1U) {
        err = phy_recv_fast_1pt(p, buf, max_len, fixed_len, len_cb, cb_ctx, prof,
                                sof_timeout_us, out_len, &local_m);
    } else {
        err = phy_recv_fast_vote(p, buf, max_len, fixed_len, len_cb, cb_ctx, prof,
                                 sof_timeout_us, out_len, &local_m);
    }

    local_m.t_frame_end_us = ds_hal_time_us();
    if (metrics != NULL) {
        *metrics = local_m;
    }
    return err;
}
