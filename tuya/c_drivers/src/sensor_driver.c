/**
 * @file sensor_driver.c
 * @brief Unified Power/Telemetry Sensor Driver Implementation (ACS71020 / STPM33).
 */

#include "sensor_driver.h"
#include <string.h>

bus_status_t sensor_driver_init_acs_spi(sensor_driver_handle_t *handle,
                                        const spi_bus_interface_t *bus,
                                        const acs71020_config_t *config) {
    if (!handle || !bus || !config) {
        return BUS_ERR_INVALID_PARAM;
    }
    memset(handle, 0, sizeof(*handle));
    handle->chip_type = SENSOR_CHIP_ACS71020;
    handle->bus_type = SENSOR_BUS_SPI;
    bus_status_t st = acs71020_init(&handle->impl.acs71020, bus, config);
    if (st == BUS_OK) {
        handle->initialized = true;
    }
    return st;
}

bus_status_t sensor_driver_init_acs_i2c(sensor_driver_handle_t *handle,
                                        const i2c_bus_interface_t *bus,
                                        uint8_t i2c_addr,
                                        const acs71020_config_t *config) {
    if (!handle || !bus || !config) {
        return BUS_ERR_INVALID_PARAM;
    }
    memset(handle, 0, sizeof(*handle));
    handle->chip_type = SENSOR_CHIP_ACS71020;
    handle->bus_type = SENSOR_BUS_I2C;
    bus_status_t st = acs71020_init_i2c(&handle->impl.acs71020, bus, i2c_addr, config);
    if (st == BUS_OK) {
        handle->initialized = true;
    }
    return st;
}

bus_status_t sensor_driver_init_stpm_spi(sensor_driver_handle_t *handle,
                                         const spi_bus_interface_t *bus,
                                         const stpm33_config_t *config) {
    if (!handle || !bus || !config) {
        return BUS_ERR_INVALID_PARAM;
    }
    memset(handle, 0, sizeof(*handle));
    handle->chip_type = SENSOR_CHIP_STPM33;
    handle->bus_type = SENSOR_BUS_SPI;
    bus_status_t st = stpm33_init(&handle->impl.stpm33, bus, config);
    if (st == BUS_OK) {
        handle->initialized = true;
    }
    return st;
}

bus_status_t sensor_driver_read_telemetry(sensor_driver_handle_t *handle,
                                          unified_sensor_telemetry_t *out) {
    if (!handle || !out || !handle->initialized) {
        return BUS_ERR_INVALID_PARAM;
    }

    memset(out, 0, sizeof(*out));
    if (handle->chip_type == SENSOR_CHIP_ACS71020) {
        acs71020_telemetry_t t;
        bus_status_t st = acs71020_read_telemetry(&handle->impl.acs71020, &t);
        if (st != BUS_OK) {
            return st;
        }
        out->v_rms = t.v_rms;
        out->i_rms = t.i_rms;
        out->p_active = t.p_active;
        out->p_apparent = t.p_apparent;
        out->p_reactive = t.p_reactive;
        out->power_factor = t.power_factor;
        out->raw_status = t.raw_status;
        out->fault_overcurrent = t.fault_overcurrent;
        out->fault_overvoltage = t.fault_overvoltage;
        out->fault_undervoltage = (t.raw_status & ACS71020_FAULT_UNDERVOLTAGE) != 0;
        return BUS_OK;
    } else if (handle->chip_type == SENSOR_CHIP_STPM33) {
        stpm33_telemetry_t t;
        bus_status_t st = stpm33_read_telemetry(&handle->impl.stpm33, &t);
        if (st != BUS_OK) {
            return st;
        }
        out->v_rms = t.v1_rms;
        out->i_rms = t.i1_rms;
        out->p_active = t.active_power;
        out->p_apparent = t.apparent_power;
        out->p_reactive = t.reactive_power;
        out->power_factor = (t.apparent_power > 0.001f) ? (t.active_power / t.apparent_power) : 1.0f;
        out->raw_status = t.tamper_detected ? 1U : 0U;
        out->fault_overcurrent = false;
        out->fault_overvoltage = false;
        out->fault_undervoltage = false;
        return BUS_OK;
    }

    return BUS_ERR_INVALID_PARAM;
}

bus_status_t sensor_driver_clear_faults(sensor_driver_handle_t *handle) {
    if (!handle || !handle->initialized) {
        return BUS_ERR_INVALID_PARAM;
    }
    if (handle->chip_type == SENSOR_CHIP_ACS71020) {
        return acs71020_clear_faults(&handle->impl.acs71020);
    }
    return BUS_OK;
}
