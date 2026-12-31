/**
 * @file fram_mb85rs64.h
 * @brief Standardized Hardware-Agnostic Driver for Fujitsu MB85RS64 (64-Kbit SPI FRAM).
 *
 * Provides zero-wear persistent non-volatile memory operations (8192 x 8 bit).
 * Relies entirely on injected SPI bus interface. Zero wait-state writes, no sector
 * erase required.
 *
 * Compliant with IEC 62304 Class B / MISRA C:2012.
 */

#ifndef FRAM_MB85RS64_H
#define FRAM_MB85RS64_H

#include "bus_interface.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Memory Dimensions */
#define MB85RS64_CAPACITY_BYTES    8192U
#define MB85RS64_MAX_ADDRESS       0x1FFFU

/* SPI Commands */
#define MB85RS64_CMD_WREN          0x06U  /**< Set Write Enable Latch */
#define MB85RS64_CMD_WRDI          0x04U  /**< Reset Write Enable Latch */
#define MB85RS64_CMD_RDSR          0x05U  /**< Read Status Register */
#define MB85RS64_CMD_WRSR          0x01U  /**< Write Status Register */
#define MB85RS64_CMD_READ          0x03U  /**< Read Memory Code */
#define MB85RS64_CMD_WRITE         0x02U  /**< Write Memory Code */
#define MB85RS64_CMD_RDID          0x9FU  /**< Read Device ID */
#define MB85RS64_CMD_SLEEP         0xB9U  /**< Enter Sleep Mode */

/* Device Identification (Fujitsu MB85RS64) */
#define MB85RS64_MANUFACTURER_ID   0x04U
#define MB85RS64_DENSITY_CODE      0x03U

typedef struct {
    spi_bus_interface_t bus;
    bool                initialized;
} fram_mb85rs64_handle_t;

/**
 * @brief Initialize MB85RS64 driver and verify device ID
 * @param handle Pointer to driver handle
 * @param bus Injected SPI bus interface
 * @return BUS_OK on success, BUS_ERR_IO on device ID mismatch
 */
bus_status_t fram_mb85rs64_init(fram_mb85rs64_handle_t *handle, const spi_bus_interface_t *bus);

/**
 * @brief Read bytes from FRAM starting at address
 * @param handle Pointer to driver handle
 * @param address 13-bit memory address (0x0000 to 0x1FFF)
 * @param[out] buffer Destination buffer
 * @param len Number of bytes to read
 * @return BUS_OK or error
 */
bus_status_t fram_mb85rs64_read(fram_mb85rs64_handle_t *handle,
                                uint16_t address,
                                uint8_t *buffer,
                                size_t len);

/**
 * @brief Write bytes to FRAM starting at address (auto-asserts WREN)
 * @param handle Pointer to driver handle
 * @param address 13-bit memory address (0x0000 to 0x1FFF)
 * @param data Source buffer
 * @param len Number of bytes to write
 * @return BUS_OK or error
 */
bus_status_t fram_mb85rs64_write(fram_mb85rs64_handle_t *handle,
                                 uint16_t address,
                                 const uint8_t *data,
                                 size_t len);

/**
 * @brief Read Device ID (4 bytes)
 * @param handle Pointer to driver handle
 * @param[out] id_bytes Buffer of at least 4 bytes
 * @return BUS_OK or error
 */
bus_status_t fram_mb85rs64_read_id(fram_mb85rs64_handle_t *handle, uint8_t id_bytes[4]);

/**
 * @brief Put FRAM into low-power sleep mode
 */
bus_status_t fram_mb85rs64_sleep(fram_mb85rs64_handle_t *handle);

/**
 * @brief Wake FRAM up from sleep mode
 */
bus_status_t fram_mb85rs64_wakeup(fram_mb85rs64_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif /* FRAM_MB85RS64_H */
