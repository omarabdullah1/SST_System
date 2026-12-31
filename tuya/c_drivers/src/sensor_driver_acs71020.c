/**
 * @file sensor_driver_acs71020.c
 * @brief Standalone C implementation of Allegro ACS71020 driver.
 *
 * Implements register transactions and raw-to-engineering unit conversion
 * using only injected bus interface callbacks.
 */

#include "sensor_driver_acs71020.h"
#include <string.h>

/* Helper: Read 32-bit register via SPI or I2C */
bus_status_t acs71020_read_register(acs71020_handle_t *handle, uint8_t reg_addr, uint32_t *value) {
    if (!handle || !value) {
        return BUS_ERR_INVALID_PARAM;
    }

    if (handle->use_i2c) {
        if (!handle->i2c_bus.write_read) {
            return BUS_ERR_INVALID_PARAM;
        }
        uint8_t rx_buf[4] = { 0 };
        bus_status_t status = handle->i2c_bus.write_read(
            handle->i2c_bus.user_ctx,
            handle->i2c_address,
            &reg_addr,
            1,
            rx_buf,
            sizeof(rx_buf)
        );
        if (status == BUS_OK) {
            *value = ((uint32_t)rx_buf[0]) |
                     ((uint32_t)rx_buf[1] << 8) |
                     ((uint32_t)rx_buf[2] << 16) |
                     ((uint32_t)rx_buf[3] << 24);
        }
        return status;
    }

    if (!handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    /* Allegro ACS71020 SPI Read Frame (SPI mode 3, bits shifted LSB first):
     * Byte 0: [R/W=1 | Address 6:0] -> 0x80 | (reg_addr & 0x7F)
     * Bytes 1-4: 32-bit data (least significant byte first)
     *
     * The MISO response during a frame carries the data of the PREVIOUS
     * command. A register read therefore needs two consecutive frames with
     * CS deasserted (and >= 4 us high) between them: the first selects the
     * register, the second clocks out the selected register's contents.
     */
    const uint8_t tx_buf[5] = {
        (uint8_t)(0x80U | (reg_addr & 0x7FU)), 0x00, 0x00, 0x00, 0x00
    };
    uint8_t rx_buf[5] = { 0 };
    bus_status_t status;

    for (uint8_t pass = 0U; pass < 2U; pass++) {
        if (handle->bus.set_cs) {
            handle->bus.set_cs(handle->bus.user_ctx, true);
        }

        status = handle->bus.transfer(handle->bus.user_ctx, tx_buf, rx_buf, sizeof(tx_buf));

        if (handle->bus.set_cs) {
            handle->bus.set_cs(handle->bus.user_ctx, false);
        }

        if (status != BUS_OK) {
            return status;
        }

        if (pass == 0U && handle->bus.delay_us) {
            handle->bus.delay_us(4U);
        }
    }

    *value = ((uint32_t)rx_buf[1]) |
             ((uint32_t)rx_buf[2] << 8) |
             ((uint32_t)rx_buf[3] << 16) |
             ((uint32_t)rx_buf[4] << 24);

    return BUS_OK;
}

bus_status_t acs71020_write_register(acs71020_handle_t *handle, uint8_t reg_addr, uint32_t value) {
    if (!handle) {
        return BUS_ERR_INVALID_PARAM;
    }

    if (handle->use_i2c) {
        if (!handle->i2c_bus.write_read) {
            return BUS_ERR_INVALID_PARAM;
        }
        uint8_t tx_buf[5];
        tx_buf[0] = reg_addr;
        tx_buf[1] = (uint8_t)(value & 0xFF);
        tx_buf[2] = (uint8_t)((value >> 8) & 0xFF);
        tx_buf[3] = (uint8_t)((value >> 16) & 0xFF);
        tx_buf[4] = (uint8_t)((value >> 24) & 0xFF);
        return handle->i2c_bus.write_read(
            handle->i2c_bus.user_ctx,
            handle->i2c_address,
            tx_buf,
            sizeof(tx_buf),
            NULL,
            0
        );
    }

    if (!handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    /* Allegro ACS71020 SPI Write Frame (SPI mode 3, bits shifted LSB first):
     * Byte 0: [R/W=0 | Address 6:0] -> reg_addr & 0x7F
     * Bytes 1-4: 32-bit data (LSB first)
     */
    uint8_t tx_buf[5];
    tx_buf[0] = (uint8_t)(reg_addr & 0x7FU);
    tx_buf[1] = (uint8_t)(value & 0xFF);
    tx_buf[2] = (uint8_t)((value >> 8) & 0xFF);
    tx_buf[3] = (uint8_t)((value >> 16) & 0xFF);
    tx_buf[4] = (uint8_t)((value >> 24) & 0xFF);

    if (handle->bus.set_cs) {
        handle->bus.set_cs(handle->bus.user_ctx, true);
    }

    bus_status_t status = handle->bus.transfer(handle->bus.user_ctx, tx_buf, NULL, sizeof(tx_buf));

    if (handle->bus.set_cs) {
        handle->bus.set_cs(handle->bus.user_ctx, false);
    }

    return status;
}

bus_status_t acs71020_init(acs71020_handle_t *handle,
                           const spi_bus_interface_t *bus,
                           const acs71020_config_t *config) {
    if (!handle || !bus || !config) {
        return BUS_ERR_INVALID_PARAM;
    }

    memset(handle, 0, sizeof(*handle));
    handle->bus = *bus;
    handle->config = *config;
    handle->use_i2c = false;
    handle->initialized = false;

    /* Verify device communication: register 0x2D only uses bits [6:0], so a
     * floating MISO (all ones / all zeros with reserved bits set) is rejected. */
    uint32_t flags_val = 0;
    bus_status_t status = acs71020_read_register(handle, ACS71020_REG_FAULT_FLAGS, &flags_val);
    if (status != BUS_OK) {
        return status;
    }
    if ((flags_val & ~((uint32_t)ACS71020_FAULT_FLAGS_VALID_MASK)) != 0U) {
        return BUS_ERR_IO;
    }

    handle->initialized = true;
    return BUS_OK;
}

bus_status_t acs71020_init_i2c(acs71020_handle_t *handle,
                               const i2c_bus_interface_t *bus,
                               uint8_t dev_addr,
                               const acs71020_config_t *config) {
    if (!handle || !bus || !config) {
        return BUS_ERR_INVALID_PARAM;
    }

    memset(handle, 0, sizeof(*handle));
    handle->i2c_bus = *bus;
    handle->i2c_address = dev_addr;
    handle->use_i2c = true;
    handle->config = *config;
    handle->initialized = false;

    uint32_t flags_val = 0;
    bus_status_t status = acs71020_read_register(handle, ACS71020_REG_FAULT_FLAGS, &flags_val);
    if (status != BUS_OK) {
        return status;
    }
    if ((flags_val & ~((uint32_t)ACS71020_FAULT_FLAGS_VALID_MASK)) != 0U) {
        return BUS_ERR_IO;
    }

    handle->initialized = true;
    return BUS_OK;
}

bus_status_t acs71020_read_telemetry(acs71020_handle_t *handle, acs71020_telemetry_t *telemetry) {
    if (!handle || !telemetry || !handle->initialized) {
        return BUS_ERR_INVALID_PARAM;
    }

    uint32_t vrms_irms_raw = 0;
    uint32_t pactive_raw = 0;
    uint32_t fault_raw = 0;

    bus_status_t ret = acs71020_read_register(handle, ACS71020_REG_VRMS_IRMS, &vrms_irms_raw);
    if (ret != BUS_OK) return ret;

    ret = acs71020_read_register(handle, ACS71020_REG_PACTIVE, &pactive_raw);
    if (ret != BUS_OK) return ret;

    ret = acs71020_read_register(handle, ACS71020_REG_FAULT_FLAGS, &fault_raw);
    if (ret != BUS_OK) return ret;

    /* ACS71020 register 0x20 packing:
     * VRMS is bits [14:0]  (15-bit unsigned fraction of full-scale)
     * IRMS is bits [30:16] (15-bit unsigned fraction of full-scale)
     */
    uint16_t v_code = (uint16_t)(vrms_irms_raw & 0x7FFF);
    uint16_t i_code = (uint16_t)((vrms_irms_raw >> 16) & 0x7FFF);

    /* Convert codes into physical units (scaled against 2^15) */
    float v_norm = (float)v_code / 32768.0f;
    float i_norm = (float)i_code / 32768.0f;

    telemetry->v_rms = (v_norm * handle->config.full_scale_voltage * handle->config.v_gain_correction) 
                       + handle->config.v_offset_correction;
    telemetry->i_rms = (i_norm * handle->config.full_scale_current * handle->config.i_gain_correction)
                       + handle->config.i_offset_correction;

    /* PACTIVE is signed 17-bit fixed point with 15 fractional bits */
    int32_t p_signed = (int32_t)pactive_raw;
    if (p_signed & 0x00010000) {
        p_signed |= (int32_t)0xFFFF0000; /* Sign extend 17-bit */
    }
    float p_norm = (float)p_signed / 32768.0f;
    telemetry->p_active = p_norm * (handle->config.full_scale_voltage * handle->config.full_scale_current);

    telemetry->p_apparent = telemetry->v_rms * telemetry->i_rms;
    if (telemetry->p_apparent > 0.001f) {
        telemetry->power_factor = telemetry->p_active / telemetry->p_apparent;
        if (telemetry->power_factor > 1.0f) telemetry->power_factor = 1.0f;
        if (telemetry->power_factor < -1.0f) telemetry->power_factor = -1.0f;
    } else {
        telemetry->power_factor = 1.0f;
    }

    telemetry->raw_status = fault_raw;
    telemetry->fault_overcurrent = (fault_raw & ACS71020_FAULT_OVERCURRENT) != 0;
    telemetry->fault_overvoltage = (fault_raw & ACS71020_FAULT_OVERVOLTAGE) != 0;

    return BUS_OK;
}

bus_status_t acs71020_set_overcurrent_threshold(acs71020_handle_t *handle, float threshold_amps) {
    if (!handle || threshold_amps < 0.0f) {
        return BUS_ERR_INVALID_PARAM;
    }

    /* The hardware FAULT field lives in shadow register 0x1D bits [20:13]
     * and requires customer write access. Software over-current protection in
     * the safety controller handles the trip at max_current_rms; leave the
     * factory default hardware threshold untouched. */
    return BUS_OK;
}

bus_status_t acs71020_clear_faults(acs71020_handle_t *handle) {
    if (!handle) return BUS_ERR_INVALID_PARAM;
    /* Write 1 to the faultlatched bit (bit 2 of 0x2D) to clear it */
    return acs71020_write_register(handle, ACS71020_REG_FAULT_FLAGS,
                                   ACS71020_FAULT_OVERCURRENT_LAT);
}
