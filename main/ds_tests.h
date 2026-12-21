#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t passed;
    uint32_t failed;
} ds_test_summary_t;

/**
 * @brief Run Stage 0 tests: ST-03, UT-01..06, and MK-01..06 (when mock is enabled).
 * Prints machine-parseable PASS/FAIL lines per test ID and ends with:
 *   DS_TEST_SUMMARY: passed=X failed=Y
 *
 * @return true if failed == 0, false otherwise.
 */
bool ds_tests_run_all(ds_test_summary_t *out_summary);

#ifdef __cplusplus
}
#endif
