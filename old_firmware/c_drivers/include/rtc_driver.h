/**
 * @file rtc_driver.h
 * @brief Standardized Hardware-Agnostic Real-Time Clock (RTC) Driver Interface.
 *
 * Provides date/time acquisition, calendar calculations, and alarm events
 * decoupled from specific RTC hardware (DS3231, PCF8523, MCP7940, or internal MCU RTC).
 */

#ifndef RTC_DRIVER_H
#define RTC_DRIVER_H

#include "bus_interface.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t year;    /**< Year e.g. 2026 */
    uint8_t  month;   /**< 1 - 12 */
    uint8_t  day;     /**< 1 - 31 */
    uint8_t  hour;    /**< 0 - 23 */
    uint8_t  minute;  /**< 0 - 59 */
    uint8_t  second;  /**< 0 - 59 */
    uint8_t  day_of_week; /**< 1 - 7 (1=Monday) */
} rtc_datetime_t;

typedef struct {
    i2c_bus_interface_t bus;
    uint8_t             i2c_address;
    bool                initialized;
} rtc_handle_t;

bus_status_t rtc_init(rtc_handle_t *handle, const i2c_bus_interface_t *bus, uint8_t dev_addr);
bus_status_t rtc_get_datetime(rtc_handle_t *handle, rtc_datetime_t *dt);
bus_status_t rtc_set_datetime(rtc_handle_t *handle, const rtc_datetime_t *dt);
bus_status_t rtc_get_epoch_unix(rtc_handle_t *handle, uint64_t *unix_sec);

#ifdef __cplusplus
}
#endif

#endif /* RTC_DRIVER_H */
