/**
 * @file fram_mb85rs64.c
 * @brief Standalone C implementation of Fujitsu MB85RS64 SPI FRAM driver.
 */

#include "fram_mb85rs64.h"

bus_status_t fram_mb85rs64_read_id(fram_mb85rs64_handle_t *handle, uint8_t id_bytes[4]) {
    if (!handle || !id_bytes || !handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    uint8_t tx_buf[5] = { MB85RS64_CMD_RDID, 0, 0, 0, 0 };
    uint8_t rx_buf[5] = { 0 };

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);
    bus_status_t status = handle->bus.transfer(handle->bus.user_ctx, tx_buf, rx_buf, 5);
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);

    if (status == BUS_OK) {
        id_bytes[0] = rx_buf[1]; // Manufacturer ID (0x04)
        id_bytes[1] = rx_buf[2]; // Continuation code
        id_bytes[2] = rx_buf[3]; // Product ID (1st byte)
        id_bytes[3] = rx_buf[4]; // Product ID (2nd byte - density)
    }

    return status;
}

bus_status_t fram_mb85rs64_init(fram_mb85rs64_handle_t *handle, const spi_bus_interface_t *bus) {
    if (!handle || !bus) {
        return BUS_ERR_INVALID_PARAM;
    }

    handle->bus = *bus;
    handle->initialized = false;

    /* Verify device ID */
    uint8_t id[4] = {0};
    bus_status_t status = fram_mb85rs64_read_id(handle, id);
    if (status != BUS_OK) {
        return status;
    }

    /* Fujitsu Manufacturer ID is 0x04 */
    if (id[0] != MB85RS64_MANUFACTURER_ID) {
        return BUS_ERR_IO;
    }

    handle->initialized = true;
    return BUS_OK;
}

bus_status_t fram_mb85rs64_read(fram_mb85rs64_handle_t *handle,
                                uint16_t address,
                                uint8_t *buffer,
                                size_t len) {
    if (!handle || !buffer || (address + len > MB85RS64_CAPACITY_BYTES) || !handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    /* MB85RS64 READ frame:
     * Byte 0: 0x03 (READ)
     * Byte 1: Address High [15:8]
     * Byte 2: Address Low  [7:0]
     * Followed by len bytes of data
     */
    uint8_t header[3];
    header[0] = MB85RS64_CMD_READ;
    header[1] = (uint8_t)((address >> 8) & 0x1F); // 13-bit address
    header[2] = (uint8_t)(address & 0xFF);

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);

    /* Send opcode and 16-bit address */
    bus_status_t status = handle->bus.transfer(handle->bus.user_ctx, header, NULL, 3);
    if (status == BUS_OK) {
        /* Read data bytes */
        status = handle->bus.transfer(handle->bus.user_ctx, NULL, buffer, len);
    }

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);

    return status;
}

bus_status_t fram_mb85rs64_write(fram_mb85rs64_handle_t *handle,
                                 uint16_t address,
                                 const uint8_t *data,
                                 size_t len) {
    if (!handle || !data || (address + len > MB85RS64_CAPACITY_BYTES) || !handle->bus.transfer) {
        return BUS_ERR_INVALID_PARAM;
    }

    /* Step 1: Issue WREN (Write Enable) */
    uint8_t wren_cmd = MB85RS64_CMD_WREN;
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);
    bus_status_t status = handle->bus.transfer(handle->bus.user_ctx, &wren_cmd, NULL, 1);
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);
    if (status != BUS_OK) return status;

    /* Step 2: Issue WRITE command + address + data payload */
    uint8_t header[3];
    header[0] = MB85RS64_CMD_WRITE;
    header[1] = (uint8_t)((address >> 8) & 0x1F);
    header[2] = (uint8_t)(address & 0xFF);

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);

    status = handle->bus.transfer(handle->bus.user_ctx, header, NULL, 3);
    if (status == BUS_OK) {
        status = handle->bus.transfer(handle->bus.user_ctx, data, NULL, len);
    }

    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);

    return status;
}

bus_status_t fram_mb85rs64_sleep(fram_mb85rs64_handle_t *handle) {
    if (!handle || !handle->bus.transfer) return BUS_ERR_INVALID_PARAM;
    uint8_t cmd = MB85RS64_CMD_SLEEP;
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, true);
    bus_status_t st = handle->bus.transfer(handle->bus.user_ctx, &cmd, NULL, 1);
    if (handle->bus.set_cs) handle->bus.set_cs(handle->bus.user_ctx, false);
    return st;
}

bus_status_t fram_mb85rs64_wakeup(fram_mb85rs64_handle_t *handle) {
    if (!handle) return BUS_ERR_INVALID_PARAM;
    /* Toggle CS low for tREC (400us) to wake up */
    if (handle->bus.set_cs) {
        handle->bus.set_cs(handle->bus.user_ctx, true);
        if (handle->bus.delay_us) handle->bus.delay_us(450);
        handle->bus.set_cs(handle->bus.user_ctx, false);
    }
    return BUS_OK;
}
