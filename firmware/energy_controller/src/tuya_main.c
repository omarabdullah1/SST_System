/**
 * @file tuya_main.c
 * @brief TuyaOpen application entry for the ESP32-S3 energy controller.
 *
 * Based on the TuyaOpen switch_demo application structure, with the local
 * safety controller, board port and DP handler wired in.
 */

#include "cJSON.h"
#include "netmgr.h"
#include "tal_api.h"
#include "tkl_output.h"
#include "tkl_ota.h"
#include "tuya_config.h"
#include "tuya_iot.h"
#include "tuya_iot_dp.h"
#include "tal_cli.h"
#include "tuya_authorize.h"
#include <assert.h>

#if defined(ENABLE_WIFI) && (ENABLE_WIFI == 1)
#include "netconn_wifi.h"
#endif

#include "reset_netcfg.h"
#include "app_config.h"
#include "board_port.h"
#include "safety_controller.h"
#include "dp_handler.h"

/* Tuya device handle */
tuya_iot_client_t client;

/* Tuya license information (uuid + authkey) */
tuya_iot_license_t license;

/**
 * @brief User defined upgrade notify callback: cloud OTA request received.
 *        Firmware flashing itself is handled by the ESP32 platform TKL OTA.
 */
static void user_upgrade_notify_on(tuya_iot_client_t *client, cJSON *upgrade)
{
    (void)client;
    PR_INFO("----- OTA upgrade request -----");
    if (!upgrade) {
        PR_WARN("upgrade JSON is NULL");
        return;
    }
    cJSON *type_item    = cJSON_GetObjectItem(upgrade, "type");
    cJSON *version_item = cJSON_GetObjectItem(upgrade, "version");
    cJSON *size_item    = cJSON_GetObjectItem(upgrade, "size");
    cJSON *md5_item     = cJSON_GetObjectItem(upgrade, "md5");
    cJSON *url_item     = cJSON_GetObjectItem(upgrade, "url");

    PR_INFO("OTA Channel: %d", cJSON_IsNumber(type_item) ? type_item->valueint : -1);
    PR_INFO("Version: %s", cJSON_IsString(version_item) ? version_item->valuestring : "N/A");
    PR_INFO("Size: %s", cJSON_IsString(size_item) ? size_item->valuestring : "N/A");
    PR_INFO("MD5: %s", cJSON_IsString(md5_item) ? md5_item->valuestring : "N/A");
    PR_INFO("URL: %s", cJSON_IsString(url_item) ? url_item->valuestring : "N/A");
}

/**
 * @brief User defined Tuya event handler.
 */
static void user_event_handler_on(tuya_iot_client_t *client, tuya_event_msg_t *event)
{
    PR_DEBUG("Tuya Event ID:%d(%s)", event->id, EVENT_ID2STR(event->id));

    switch (event->id) {
    case TUYA_EVENT_BIND_START:
        PR_INFO("Device Bind Start!");
        break;

    case TUYA_EVENT_MQTT_CONNECTED:
        PR_INFO("Cloud MQTT connected, free heap=%d",
                tal_system_get_free_heap_size());
        break;

    case TUYA_EVENT_DIRECT_MQTT_CONNECTED: {
        /* Print the pairing URL that the Tuya / Smart Life app can scan or
         * open while the device is in direct-connect (unbound) mode. */
        char buffer[160];
        snprintf(buffer, sizeof(buffer),
                 "https://smartapp.tuya.com/s/p?p=%s&uuid=%s&v=2.0",
                 TUYA_PRODUCT_ID, license.uuid ? license.uuid : "");
        PR_NOTICE("Tuya Bind URL: %s", buffer);
        break;
    }

    case TUYA_EVENT_UPGRADE_NOTIFY:
        user_upgrade_notify_on(client, event->value.asJSON);
        break;

    case TUYA_EVENT_RESET: {
        tuya_reset_type_t reset_type = (tuya_reset_type_t)event->value.asInteger;
        PR_INFO("Device Reset:%d", reset_type);
        break;
    }

    case TUYA_EVENT_RESET_COMPLETE:
        PR_INFO("Device Reset Complete, restarting...");
        tal_system_reset();
        break;

    case TUYA_EVENT_DP_RECEIVE_OBJ: {
        dp_obj_recv_t *dpobj = event->value.dpobj;
        if (dpobj == NULL) {
            break;
        }
        PR_DEBUG("SOC Rev DP Cmd t1:%d t2:%d CNT:%u",
                 dpobj->cmd_tp, dpobj->dtt_tp, dpobj->dpscnt);
        dp_handler_on_received(client, dpobj);
        break;
    }

    default:
        break;
    }
}

/**
 * @brief Network availability check callback used by the Tuya SDK.
 */
static bool user_network_check(void)
{
    netmgr_status_e status = NETMGR_LINK_DOWN;
    netmgr_conn_get(NETCONN_AUTO, NETCONN_CMD_STATUS, &status);
    return status != NETMGR_LINK_DOWN;
}

/* Platform OTA callbacks injected into core. */
static const TAL_OTA_CBS_T s_ota_cbs = {
    .start_notify = tkl_ota_start_notify,
    .data_process = tkl_ota_data_process,
    .end_notify   = tkl_ota_end_notify,
};

void user_main(void)
{
    int rt = OPRT_OK;

    cJSON_InitHooks(&(cJSON_Hooks){.malloc_fn = tal_malloc, .free_fn = tal_free});
    /* Every log line timestamps itself through the time service. */
    tal_time_service_init();
    tal_log_init(TAL_LOG_LEVEL_DEBUG, 1024, (TAL_LOG_OUTPUT_CB)tkl_log_output);

    PR_NOTICE("Application information:");
    PR_NOTICE("Project name:        %s", PROJECT_NAME);
    PR_NOTICE("App version:         %s", PROJECT_VERSION);
    PR_NOTICE("Compile time:        %s", __DATE__);
    PR_NOTICE("TuyaOpen version:    %s", OPEN_VERSION);
    PR_NOTICE("TuyaOpen commit-id:  %s", OPEN_COMMIT);
    PR_NOTICE("Platform chip:       %s", PLATFORM_CHIP);
    PR_NOTICE("Platform board:      %s", PLATFORM_BOARD);
    PR_NOTICE("Platform commit-id:  %s", PLATFORM_COMMIT);

    tal_kv_init(&(tal_kv_cfg_t){
        .seed = "vmlkasdh93dlvlcy",
        .key  = "dflfuap134ddlduq",
    });
    tal_sw_timer_init();
    tal_workq_init();

#if !defined(PLATFORM_UBUNTU) || (PLATFORM_UBUNTU == 0)
    tal_cli_init();
    tuya_authorize_init();
#endif

    /* Register before the cloud connection so OTA commands reach the platform. */
    tal_ota_register_cbs(&s_ota_cbs);

    /* ---- Local hardware: SPI2, GPIOs, meter, actuators, FRAM, safety task ---- */
    if (board_port_init() != 0) {
        PR_ERR("Board port init failed!");
    }
    if (safety_controller_init() != 0) {
        PR_ERR("Safety controller init failed!");
    }
    if (safety_controller_start() != 0) {
        PR_ERR("Safety controller thread failed to start!");
    }

    /* ---- Pairing / network configuration ---- */
    reset_netconfig_start();

    if (OPRT_OK != tuya_authorize_read(&license)) {
        license.uuid    = TUYA_OPENSDK_UUID;
        license.authkey = TUYA_OPENSDK_AUTHKEY;
        PR_WARN("Replace TUYA_PRODUCT_ID / TUYA_OPENSDK_UUID / TUYA_OPENSDK_AUTHKEY "
                "in tuya_config_secrets.h, otherwise the device cannot activate.");
    }

    /* Initialise Tuya device configuration */
    rt = tuya_iot_init(&client, &(const tuya_iot_config_t){
                                    .software_ver  = PROJECT_VERSION,
                                    .productkey    = TUYA_PRODUCT_ID,
                                    .uuid          = license.uuid,
                                    .authkey       = license.authkey,
                                    .event_handler = user_event_handler_on,
                                    .network_check = user_network_check,
                                });
    assert(rt == OPRT_OK);

    /* Network init (2.4 GHz Wi-Fi) */
    netmgr_type_e type = 0;
#if defined(ENABLE_WIFI) && (ENABLE_WIFI == 1)
    type |= NETCONN_WIFI;
#endif
    netmgr_init(type);

#if defined(ENABLE_WIFI) && (ENABLE_WIFI == 1)
    netmgr_conn_set(NETCONN_WIFI, NETCONN_CMD_NETCFG,
                    &(netcfg_args_t){.type = NETCFG_TUYA_BLE | NETCFG_TUYA_WIFI_AP});
#endif

    PR_DEBUG("tuya_iot_init success");

    /* Start Tuya IoT task */
    tuya_iot_start(&client);

    /* Start cloud telemetry reporting (on-change + heartbeat) */
    dp_handler_start();

    reset_netconfig_check();

    for (;;) {
        /* Loop to receive packets and handle client keepalive */
        tuya_iot_yield(&client);
    }
}

#if OPERATING_SYSTEM == SYSTEM_LINUX
void main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    user_main();
}
#else

/* Tuya application thread handle */
static THREAD_HANDLE ty_app_thread = NULL;

static void tuya_app_thread(void *arg)
{
    (void)arg;
    user_main();

    tal_thread_delete(ty_app_thread);
    ty_app_thread = NULL;
}

void tuya_app_main(void)
{
    THREAD_CFG_T thrd_param = {0};
    thrd_param.stackDepth   = APP_THREAD_STACK_BYTES;
    thrd_param.priority     = THREAD_PRIO_1;
    thrd_param.thrdname     = "tuya_app_main";
    tal_thread_create_and_start(&ty_app_thread, NULL, NULL,
                                tuya_app_thread, NULL, &thrd_param);
}
#endif
