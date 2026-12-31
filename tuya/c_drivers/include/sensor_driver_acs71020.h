/**
 * @file sensor_driver_acs71020.h
 * @brief Standardized Hardware-Agnostic Driver for Allegro ACS71020 Power & Energy IC.
 *
 * Provides single-responsibility telemetry acquisition (RMS Voltage, RMS Current,
 * Active/Apparent/Reactive Power, Power Factor, and Overcurrent Faults) over an
 * injected bus interface (SPI or I2C).
 *
 * Compliant with IEC 62304 Class B / MISRA C:2012.
 */

#ifndef SENSOR_DRIVER_ACS71020_H
#define SENSOR_DRIVER_ACS71020_H

#include "bus_interface.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ACS71020 Register Map (volatile memory, datasheet register table) */
#define ACS71020_REG_VRMS_IRMS    0x20
#define ACS71020_REG_PACTIVE      0x21
#define ACS71020_REG_PAPPARENT    0x22
#define ACS71020_REG_PREACTIVE    0x23
#define ACS71020_REG_PFACTOR      0x24
#define ACS71020_REG_NUMPTSOUT    0x25
#define ACS71020_REG_AVG_1SEC     0x26
#define ACS71020_REG_AVG_1MIN     0x27
#define ACS71020_REG_FAULT_FLAGS  0x2D
#define ACS71020_REG_OVERCUR_TH   0x1D /* shadow of EEPROM 0x0D (bits 20:13 FAULT) */
#define ACS71020_REG_OVERVOLT_TH  0x1F /* shadow of EEPROM 0x0F */

/* Fault/status bitmasks for register 0x2D */
#define ACS71020_FAULT_ZERO_CROSS      (1U << 0)
#define ACS71020_FAULT_OVERCURRENT     (1U << 1) /* faultout (instantaneous) */
#define ACS71020_FAULT_OVERCURRENT_LAT (1U << 2) /* faultlatched */
#define ACS71020_FAULT_OVERVOLTAGE     (1U << 3)
#define ACS71020_FAULT_UNDERVOLTAGE    (1U << 4)
#define ACS71020_FAULT_POS_ANGLE       (1U << 5)
#define ACS71020_FAULT_POS_PF          (1U << 6)
#define ACS71020_FAULT_FLAGS_VALID_MASK 0x7FU

/**
 * @brief Engineering Telemetry Snapshot from ACS71020
 */
typedef struct {
    float    v_rms;          /**< True RMS Voltage (Volts) */
    float    i_rms;          /**< True RMS Current (Amperes) */
    float    p_active;       /**< Active Real Power (Watts) */
    float    p_apparent;     /**< Apparent Power (Volt-Amperes) */
    float    p_reactive;     /**< Reactive Power (VAR) */
    float    power_factor;   /**< Power Factor (-1.0 to 1.0) */
    uint32_t raw_status;     /**< Hardware status and fault flags */
    bool     fault_overcurrent;
    bool     fault_overvoltage;
} acs71020_telemetry_t;

/**
 * @brief Scaling & Calibration Coefficients
 */
typedef struct {
    float full_scale_voltage;   /**< e.g., 250.0V or 400.0V RMS */
    float full_scale_current;   /**< e.g., 30.0A or 50.0A RMS */
    float v_offset_correction;  /**< Additive voltage offset */
    float i_offset_correction;  /**< Additive current offset */
    float v_gain_correction;    /**< Multiplicative voltage gain */
    float i_gain_correction;    /**< Multiplicative current gain */
} acs71020_config_t;

/**
 * @brief Driver Instance Handle
 */
typedef struct {
    spi_bus_interface_t bus;
    i2c_bus_interface_t i2c_bus;
    uint8_t             i2c_address;
    bool                use_i2c;
    acs71020_config_t   config;
    bool                initialized;
} acs71020_handle_t;

/**
 * @brief Initialize the ACS71020 driver with injected SPI bus and scaling parameters
 * @param handle Pointer to driver instance handle
 * @param bus    SPI bus abstraction interface
 * @param config Pointer to calibration/scaling config
 * @return BUS_OK on success, negative error on bus failure
 */
bus_status_t acs71020_init(acs71020_handle_t *handle,
                           const spi_bus_interface_t *bus,
                           const acs71020_config_t *config);

/**
 * @brief Initialize the ACS71020 driver with injected I2C bus and 7-bit address
 * @param handle   Pointer to driver instance handle
 * @param bus      I2C bus abstraction interface
 * @param dev_addr 7-bit I2C device address (e.g. 0x60..0x6F)
 * @param config   Pointer to calibration/scaling config
 * @return BUS_OK on success, negative error on bus failure
 */
bus_status_t acs71020_init_i2c(acs71020_handle_t *handle,
                               const i2c_bus_interface_t *bus,
                               uint8_t dev_addr,
                               const acs71020_config_t *config);

/**
 * @brief Read raw 32-bit internal register over SPI
 * @param handle Pointer to driver handle
 * @param reg_addr 7-bit register address
 * @param[out] value Pointer to store 32-bit register value
 * @return BUS_OK or error
 */
bus_status_t acs71020_read_register(acs71020_handle_t *handle, uint8_t reg_addr, uint32_t *value);

/**
 * @brief Write raw 32-bit internal register over SPI
 * @param handle Pointer to driver handle
 * @param reg_addr 7-bit register address
 * @param value 32-bit register value to write
 * @return BUS_OK or error
 */
bus_status_t acs71020_write_register(acs71020_handle_t *handle, uint8_t reg_addr, uint32_t value);

/**
 * @brief Read full telemetry snapshot in one non-blocking sequence
 * @param handle Pointer to driver handle
 * @param[out] telemetry Converted physical readings
 * @return BUS_OK on success, negative error otherwise
 */
bus_status_t acs71020_read_telemetry(acs71020_handle_t *handle, acs71020_telemetry_t *telemetry);

/**
 * @brief Configure instantaneous hardware overcurrent trip threshold
 * @param handle Pointer to driver handle
 * @param threshold_amps Trip threshold in Amperes
 * @return BUS_OK or error
 */
bus_status_t acs71020_set_overcurrent_threshold(acs71020_handle_t *handle, float threshold_amps);

/**
 * @brief Clear latched fault registers
 * @param handle Pointer to driver handle
 * @return BUS_OK or error
 */
bus_status_t acs71020_clear_faults(acs71020_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_DRIVER_ACS71020_H */
