/**
 * @file reset_netcfg.c
 * @brief Triple-reset network configuration clear.
 *
 * Logic (same as TuyaOpen switch_demo):
 *   - Every boot increments the "rst_cnt" KV entry.
 *   - A 5 s one-shot timer clears it once the device stays up.
 *   - If the device is reset 3 times before the timer elapses,
 *     tuya_iot_reset() unregisters the device and re-enters pairing mode.
 */

#include "tal_api.h"
#include "tuya_iot.h"
#include "reset_netcfg.h"

#define RESET_NETCNT_NAME   "rst_cnt"
#define RESET_NETCNT_MAX    3
#define RESET_NETCNT_WINDOW_MS  5000U

static TIMER_ID s_rst_timer = NULL;

static int reset_count_read(uint8_t *count)
{
    uint8_t *read_buf = NULL;
    size_t   read_len = 0U;

    *count = 0U;
    int rt = tal_kv_get(RESET_NETCNT_NAME, &read_buf, &read_len);
    if (rt != OPRT_OK || read_buf == NULL || read_len == 0U) {
        if (read_buf != NULL) {
            tal_kv_free(read_buf);
        }
        return OPRT_OK;
    }
    *count = read_buf[0];
    tal_kv_free(read_buf);
    return OPRT_OK;
}

static int reset_count_write(uint8_t count)
{
    return tal_kv_set(RESET_NETCNT_NAME, &count, 1);
}

static void reset_netconfig_timer(TIMER_ID timer_id, void *arg)
{
    (void)timer_id;
    (void)arg;
    (void)reset_count_write(0U);
    PR_DEBUG("reset cnt clear!");
}

static OPERATE_RET __reset_netconfig_clear(void *data)
{
    (void)data;
    (void)reset_count_write(0U);
    PR_DEBUG("reset cnt clear by reset event!");
    return OPRT_OK;
}

int reset_netconfig_check(void)
{
    int rt = OPRT_OK;
    uint8_t rst_cnt = 0U;

    TUYA_CALL_ERR_LOG(reset_count_read(&rst_cnt));
    if (rst_cnt < RESET_NETCNT_MAX) {
        return rt;
    }

    tal_event_subscribe(EVENT_RESET, "reset_netconfig",
                        __reset_netconfig_clear, SUBSCRIBE_TYPE_NORMAL);

    PR_DEBUG("Reset ctrl data!");
    tuya_iot_reset(tuya_iot_client_get());
    return rt;
}

int reset_netconfig_start(void)
{
    int rt = OPRT_OK;
    uint8_t rst_cnt = 0U;

    TUYA_CALL_ERR_LOG(reset_count_read(&rst_cnt));
    if (rst_cnt < 255U) {
        rst_cnt++;
    }
    TUYA_CALL_ERR_LOG(reset_count_write(rst_cnt));

    if (s_rst_timer == NULL) {
        TUYA_CALL_ERR_LOG(tal_sw_timer_create(reset_netconfig_timer, NULL,
                                              &s_rst_timer));
    }
    if (s_rst_timer != NULL) {
        (void)tal_sw_timer_stop(s_rst_timer);
        (void)tal_sw_timer_start(s_rst_timer, RESET_NETCNT_WINDOW_MS,
                                 TAL_TIMER_ONCE);
    }
    return rt;
}
