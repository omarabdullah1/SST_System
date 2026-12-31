/**
 * @file bus_interface.h
 * @brief Hardware-agnostic peripheral bus abstraction contracts (SPI, I2C, UART, GPIO).
 * 
 * Provides dependency injection interfaces for standalone C drivers.
 * Zero hardware register calls exist inside device drivers; all bus operations
 * are dispatched via these function pointer contracts.
 * 
 * Complies with MISRA C:2012 and IEC 62304 / IEC 61508 portable driver design.
 */

#ifndef BUS_INTERFACE_H
#define BUS_INTERFACE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bus Status Return Codes */
typedef enum {
    BUS_OK                =  0,
    BUS_ERR_TIMEOUT       = -1,
    BUS_ERR_BUSY          = -2,
    BUS_ERR_NACK          = -3,
    BUS_ERR_ARBITRATION   = -4,
    BUS_ERR_INVALID_PARAM = -5,
    BUS_ERR_IO            = -6
} bus_status_t;

/* ============================================================================
 * SPI Bus Interface
 * ============================================================================ */

/**
 * @brief SPI Full-Duplex Transfer Function Pointer
 * @param user_ctx Pointer to platform-specific peripheral context (e.g., HAL handle)
 * @param tx_buf   Transmit buffer (can be NULL for RX-only operations)
 * @param rx_buf   Receive buffer (can be NULL for TX-only operations)
 * @param len      Number of bytes to transfer
 * @return BUS_OK on success, or negative error code
 */
typedef bus_status_t (*spi_transfer_fn)(void *user_ctx, const uint8_t *tx_buf, uint8_t *rx_buf, size_t len);

/**
 * @brief Chip Select Assert/Deassert Callback
 * @param user_ctx Pointer to platform-specific peripheral context
 * @param assert   true to assert CS (typically active low -> pull low), false to deassert (pull high)
 */
typedef void (*spi_cs_control_fn)(void *user_ctx, bool assert);

/**
 * @brief Microsecond Delay Callback for timing-sensitive sensor sequences
 * @param us Microseconds to delay
 */
typedef void (*delay_us_fn)(uint32_t us);

typedef struct {
    spi_transfer_fn   transfer;
    spi_cs_control_fn set_cs;
    delay_us_fn       delay_us;
    void             *user_ctx;
} spi_bus_interface_t;

/* ============================================================================
 * I2C Bus Interface
 * ============================================================================ */

/**
 * @brief I2C Write-Read Combined Transaction
 * @param user_ctx  Pointer to platform-specific peripheral context
 * @param dev_addr  7-bit device I2C address
 * @param tx_buf    Transmit buffer
 * @param tx_len    Bytes to transmit
 * @param rx_buf    Receive buffer
 * @param rx_len    Bytes to receive
 * @return BUS_OK on success, or negative error code
 */
typedef bus_status_t (*i2c_write_read_fn)(void *user_ctx, uint8_t dev_addr,
                                          const uint8_t *tx_buf, size_t tx_len,
                                          uint8_t *rx_buf, size_t rx_len);

typedef struct {
    i2c_write_read_fn write_read;
    delay_us_fn       delay_us;
    void             *user_ctx;
} i2c_bus_interface_t;

/* ============================================================================
 * GPIO / Actuator Control Interface
 * ============================================================================ */

typedef void (*gpio_set_fn)(void *user_ctx, bool high);
typedef bool (*gpio_get_fn)(void *user_ctx);

typedef struct {
    gpio_set_fn  set_level;
    gpio_get_fn  get_level;
    void        *user_ctx;
} gpio_interface_t;

#ifdef __cplusplus
}
#endif

#endif /* BUS_INTERFACE_H */
