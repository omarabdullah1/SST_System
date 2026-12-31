/**
 * @file stpm33.c
 * @brief Standalone C implementation of STPM33 energy metering driver.
 */

#include "stpm33.h"
#include <string.h>

/* STPM33 CRC-8 polynomial: x^8 + x^2 + x + 1 (0x07) */
uint8_t stpm33_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

bus_status_t stpm33_read_reg32(stpm33_handle_t *handle, uint8_t reg_addr, uint32_t *value) {
    if (!handle || !value || !handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    /* STPM33 SPI Read: Send read request frame (4 bytes: Read addr, dummy, dummy, dummy)
     * In STPM33, the response for a read command is shifted out during the NEXT 4-byte frame.
     */
    uint8_t tx_req[4] = { reg_addr, 0xFF, 0xFF, 0xFF };
    uint8_t rx_dummy[4] = { 0 };

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);
    bus_status_t status = handle->bus.transfer(handle->bus.user_ctx, tx_req, rx_dummy, 4);
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);
    if (status != BUS_OK) return status;

    if (handle->bus.delay_us) handle->bus.delay_us(4);

    /* Clock out the 32-bit data */
    uint8_t tx_fetch[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
    uint8_t rx_data[4] = { 0 };

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);
    status = handle->bus.transfer(handle->bus.user_ctx, tx_fetch, rx_data, 4);
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);
    if (status != BUS_OK) return status;

    *value = ((uint32_t)rx_data[0]) |
             ((uint32_t)rx_data[1] << 8) |
             ((uint32_t)rx_data[2] << 16) |
             ((uint32_t)rx_data[3] << 24);

    return BUS_OK;
}

bus_status_t stpm33_write_reg32(stpm33_handle_t *handle, uint8_t reg_addr, uint32_t value) {
    if (!handle || !handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    uint8_t tx_buf[5];
    tx_buf[0] = reg_addr;
    tx_buf[1] = (uint8_t)(value & 0xFF);
    tx_buf[2] = (uint8_t)((value >> 8) & 0xFF);
    tx_buf[3] = (uint8_t)((value >> 16) & 0xFF);
    tx_buf[4] = (uint8_t)((value >> 24) & 0xFF);

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);
    bus_status_t status = handle->bus.transfer(handle->bus.user_ctx, tx_buf, NULL, 5);
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);

    return status;
}

bus_status_t stpm33_init(stpm33_handle_t *handle,
                         const spi_bus_interface_t *bus,
                         const stpm33_config_t *config) {
    if (!handle || !bus || !config) {
        return BUS_ERR_INVALID_PARAM;
    }

    handle->bus = *bus;
    handle->config = *config;
    handle->initialized = false;

    /* Verify device status register */
    uint32_t sr1 = 0;
    bus_status_t status = stpm33_read_reg32(handle, STPM33_REG_DSP_SR1, &sr1);
    if (status != BUS_OK) {
        return status;
    }

    handle->initialized = true;
    return BUS_OK;
}

bus_status_t stpm33_read_telemetry(stpm33_handle_t *handle, stpm33_telemetry_t *telemetry) {
    if (!handle || !telemetry || !handle->initialized) {
        return BUS_ERR_INVALID_PARAM;
    }

    uint32_t rms1_val = 0;
    uint32_t rms2_val = 0;
    uint32_t pwr1_val = 0;
    uint32_t sr1_val = 0;

    bus_status_t ret = stpm33_read_reg32(handle, STPM33_REG_RMS1, &rms1_val);
    if (ret != BUS_OK) return ret;

    ret = stpm33_read_reg32(handle, STPM33_REG_RMS2, &rms2_val);
    if (ret != BUS_OK) return ret;

    ret = stpm33_read_reg32(handle, STPM33_REG_PH1_ACTIVE_PWR, &pwr1_val);
    if (ret != BUS_OK) return ret;

    ret = stpm33_read_reg32(handle, STPM33_REG_DSP_SR1, &sr1_val);
    if (ret != BUS_OK) return ret;

    /* RMS registers pack Voltage [14:0] and Current [31:15] */
    uint16_t v1_raw = (uint16_t)(rms1_val & 0x7FFF);
    uint16_t i1_raw = (uint16_t)((rms1_val >> 15) & 0x1FFFF);

    uint16_t v2_raw = (uint16_t)(rms2_val & 0x7FFF);
    uint16_t i2_raw = (uint16_t)((rms2_val >> 15) & 0x1FFFF);

    telemetry->v1_rms = (float)v1_raw * handle->config.v_scale;
    telemetry->i1_rms = (float)i1_raw * handle->config.i1_scale;
    telemetry->v2_rms = (float)v2_raw * handle->config.v_scale;
    telemetry->i2_rms = (float)i2_raw * handle->config.i2_scale;

    telemetry->active_power = (float)((int32_t)pwr1_val) * handle->config.p_scale;
    telemetry->apparent_power = telemetry->v1_rms * telemetry->i1_rms;
    telemetry->reactive_power = 0.0f; // Can be derived or read from REG_PH1_REACT_PWR
    telemetry->active_energy = 0;
    telemetry->tamper_detected = (sr1_val & (1U << 18)) != 0;
    telemetry->crc_error = false;

    return BUS_OK;
}
