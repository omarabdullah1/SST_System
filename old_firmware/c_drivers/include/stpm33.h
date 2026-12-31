/**
 * @file stpm33.h
 * @brief Standardized Hardware-Agnostic Driver for STMicroelectronics STPM33 Energy Metering IC.
 *
 * Implements polyphase / dual-channel power metering, RMS voltage/current acquisition,
 * energy accumulation, and tamper detection via injected bus interface.
 *
 * Compliant with IEC 62304 Class B / MISRA C:2012.
 */

#ifndef STPM33_H
#define STPM33_H

#include "bus_interface.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* STPM33 Internal Register Addresses (32-bit words) */
#define STPM33_REG_DSP_CR1        0x00
#define STPM33_REG_DSP_CR2        0x02
#define STPM33_REG_DSP_CR3        0x04
#define STPM33_REG_DSP_CR4        0x06
#define STPM33_REG_DFE_CR1        0x18
#define STPM33_REG_DFE_CR2        0x1A
#define STPM33_REG_DSP_EV1        0x20
#define STPM33_REG_DSP_EV2        0x22
#define STPM33_REG_DSP_SR1        0x24
#define STPM33_REG_DSP_SR2        0x26
#define STPM33_REG_V1_DATA        0x48
#define STPM33_REG_C1_DATA        0x4A
#define STPM33_REG_V2_DATA        0x4C
#define STPM33_REG_C2_DATA        0x4E
#define STPM33_REG_RMS1           0x50  /* Channel 1 V_RMS & I_RMS */
#define STPM33_REG_RMS2           0x52  /* Channel 2 V_RMS & I_RMS */
#define STPM33_REG_PH1_ACTIVE_PWR 0x54
#define STPM33_REG_PH1_REACT_PWR  0x58
#define STPM33_REG_PH1_APP_PWR    0x5C

/**
 * @brief STPM33 Telemetry Output Snapshot
 */
typedef struct {
    float    v1_rms;         /**< Channel 1 RMS Voltage (V) */
    float    i1_rms;         /**< Channel 1 RMS Current (A) */
    float    v2_rms;         /**< Channel 2 RMS Voltage (V) */
    float    i2_rms;         /**< Channel 2 RMS Current (A) */
    float    active_power;   /**< Total Active Power (W) */
    float    reactive_power; /**< Total Reactive Power (VAR) */
    float    apparent_power; /**< Apparent Power (VA) */
    uint32_t active_energy;  /**< Accumulated Energy pulses */
    bool     tamper_detected;
    bool     crc_error;
} stpm33_telemetry_t;

/**
 * @brief Calibration & Scale Factors for STPM33
 */
typedef struct {
    float v_scale;           /**< Volts per LSB */
    float i1_scale;          /**< Amps per LSB channel 1 */
    float i2_scale;          /**< Amps per LSB channel 2 */
    float p_scale;           /**< Watts per LSB */
    bool  enable_crc;        /**< Enable STPM33 CRC8 verification */
} stpm33_config_t;

/**
 * @brief STPM33 Driver Handle
 */
typedef struct {
    spi_bus_interface_t bus;
    stpm33_config_t     config;
    bool                initialized;
} stpm33_handle_t;

/**
 * @brief Initialize STPM33 metering IC
 */
bus_status_t stpm33_init(stpm33_handle_t *handle,
                         const spi_bus_interface_t *bus,
                         const stpm33_config_t *config);

/**
 * @brief Read 32-bit register from STPM33 with optional CRC verification
 */
bus_status_t stpm33_read_reg32(stpm33_handle_t *handle, uint8_t reg_addr, uint32_t *value);

/**
 * @brief Write 32-bit register to STPM33
 */
bus_status_t stpm33_write_reg32(stpm33_handle_t *handle, uint8_t reg_addr, uint32_t value);

/**
 * @brief Read full telemetry from both channels
 */
bus_status_t stpm33_read_telemetry(stpm33_handle_t *handle, stpm33_telemetry_t *telemetry);

/**
 * @brief Calculate CRC8 according to STPM33 polynomial (x^8 + x^2 + x + 1, 0x07)
 */
uint8_t stpm33_crc8(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* STPM33_H */
