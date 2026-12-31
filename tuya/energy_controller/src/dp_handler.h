/**
 * @file dp_handler.h
 * @brief Tuya Data Point mapping: incoming DP commands -> safety queue,
 *        safety snapshot -> reported DP objects (telemetry thread).
 */

#ifndef DP_HANDLER_H
#define DP_HANDLER_H

#include "tuya_cloud_types.h"
#include "tuya_iot.h"
#include "dp_schema.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Handle an incoming structured DP command from the cloud.
 *        Must be called from the Tuya event handler (TUYA_EVENT_DP_RECEIVE_OBJ).
 */
void dp_handler_on_received(tuya_iot_client_t *client, dp_obj_recv_t *dpobj);

/**
 * @brief Start the telemetry reporting thread (on-change + 1 s heartbeat).
 * @return 0 on success, negative on failure
 */
int dp_handler_start(void);

#ifdef __cplusplus
}
#endif

#endif /* DP_HANDLER_H */
