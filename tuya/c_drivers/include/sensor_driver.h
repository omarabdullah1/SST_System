/**
 * @file sensor_driver.h
 * @brief Unified Telemetry/Power Sensor Abstraction (ACS71020 / STPM33 over SPI or I2C)
 *        and Grid Voltage Stability State Contracts.
 *
 * Provides a single driver surface for the High-Priority Safety Task regardless
 * of whether the metering IC is ACS71020 or STPM33, and whether it is wired
 * via SPI or I2C.
 */

#ifndef SENSOR_DRIVER_H
#define SENSOR_DRIVER_H

#include "bus_interface.h"
#include "sensor_driver_acs71020.h"
#include "stpm33.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SENSOR_CHIP_ACS71020 = 0,
    SENSOR_CHIP_STPM33   = 1
} sensor_chip_type_t;

typedef enum {
    SENSOR_BUS_SPI = 0,
    SENSOR_BUS_I2C = 1
} sensor_bus_type_t;

typedef enum {
    GRID_STATE_NORMAL             = 0, /* Voltage stable within thresholds */
    GRID_STATE_STABILIZING_HOLD   = 1, /* Grid returned/changed, waiting stability window */
    GRID_STATE_OUTAGE_EMERGENCY   = 2, /* Grid brownout/outage, emergency inverter active */
    GRID_STATE_FAULT_TRIP         = 3  /* Hard overcurrent/overvoltage/comm trip */
} grid_stability_state_t;

typedef struct {
    float    v_rms;
    float    i_rms;
    float    p_active;
    float    p_apparent;
    float    p_reactive;
    float    power_factor;
    uint32_t raw_status;
    bool     fault_overcurrent;
    bool     fault_overvoltage;
    bool     fault_undervoltage;
} unified_sensor_telemetry_t;

typedef struct {
    sensor_chip_type_t chip_type;
    sensor_bus_type_t  bus_type;
    union {
        acs71020_handle_t acs71020;
        stpm33_handle_t   stpm33;
    } impl;
    bool initialized;
} sensor_driver_handle_t;

bus_status_t sensor_driver_init_acs_spi(sensor_driver_handle_t *handle,
                                        const spi_bus_interface_t *bus,
                                        const acs71020_config_t *config);

bus_status_t sensor_driver_init_acs_i2c(sensor_driver_handle_t *handle,
                                        const i2c_bus_interface_t *bus,
                                        uint8_t i2c_addr,
                                        const acs71020_config_t *config);

bus_status_t sensor_driver_init_stpm_spi(sensor_driver_handle_t *handle,
                                         const spi_bus_interface_t *bus,
                                         const stpm33_config_t *config);

bus_status_t sensor_driver_read_telemetry(sensor_driver_handle_t *handle,
                                          unified_sensor_telemetry_t *out);

bus_status_t sensor_driver_clear_faults(sensor_driver_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_DRIVER_H */
