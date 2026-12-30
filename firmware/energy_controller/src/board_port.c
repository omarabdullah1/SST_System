/**
 * @file board_port.c
 * @brief ESP32-S3 TKL implementation of the SPI2/GPIO board support layer.
 *
 * SPI2 wiring (shared by MB85RS64 FRAM and ACS71020 meter):
 *   SCK = GPIO14, MOSI = GPIO13, MISO = GPIO12
 *   CS_FRAM = GPIO15, CS_METER = GPIO16 (active low, software driven)
 *
 * Actuators (active high, LOW = open / safe):
 *   GPIO2  main triac (fast cut-off)
 *   GPIO4  emergency / inverter relay driven by the safety state machine
 *   GPIO5  auxiliary load relay (user switch DP102)
 */

#include "board_port.h"
#include "app_config.h"
#include "platform_config.h"

#include "tkl_gpio.h"
#include "tkl_pinmux.h"
#include "tkl_spi.h"
#include "tal_api.h"

#include <stdbool.h>
#include <stddef.h>

#define BOARD_SPI_PORT          TUYA_SPI_NUM_0   /* SPI2_HOST (FSPI) on ESP32-S3 */
#define BOARD_SPI_FREQ_HZ       (10U * 1000U * 1000U)

typedef struct {
    uint32_t cs_pin;
} board_spi_ctx_t;

static board_spi_ctx_t s_fram_ctx  = { .cs_pin = PIN_CS_FRAM };
static board_spi_ctx_t s_meter_ctx = { .cs_pin = PIN_CS_METER };
static bool s_spi_ready = false;

/* ----------------------------------------------------------------------------
 * Low-level GPIO helpers (GPIO number maps 1:1 to TUYA_GPIO_NUM_x on S3)
 * -------------------------------------------------------------------------- */
static void board_gpio_write_raw(uint32_t pin, bool high)
{
    if (pin >= (uint32_t)TUYA_GPIO_NUM_MAX) {
        return;
    }
    (void)tkl_gpio_write((TUYA_GPIO_NUM_E)pin,
                         high ? TUYA_GPIO_LEVEL_HIGH : TUYA_GPIO_LEVEL_LOW);
}

static int board_gpio_init_output(uint32_t pin, bool initial_high)
{
    if (pin >= (uint32_t)TUYA_GPIO_NUM_MAX) {
        return -1;
    }
    TUYA_GPIO_BASE_CFG_T cfg = {
        .mode   = TUYA_GPIO_PUSH_PULL,
        .direct = TUYA_GPIO_OUTPUT,
        .level  = initial_high ? TUYA_GPIO_LEVEL_HIGH : TUYA_GPIO_LEVEL_LOW,
    };
    return (tkl_gpio_init((TUYA_GPIO_NUM_E)pin, &cfg) == OPRT_OK) ? 0 : -1;
}

static void board_gpio_set_level(void *user_ctx, bool high)
{
    uintptr_t pin = (uintptr_t)user_ctx;
    board_gpio_write_raw((uint32_t)pin, high);
}

static bool board_gpio_get_level(void *user_ctx)
{
    uintptr_t pin = (uintptr_t)user_ctx;
    TUYA_GPIO_LEVEL_E level = TUYA_GPIO_LEVEL_LOW;
    if (pin < (uintptr_t)TUYA_GPIO_NUM_MAX) {
        (void)tkl_gpio_read((TUYA_GPIO_NUM_E)pin, &level);
    }
    return level == TUYA_GPIO_LEVEL_HIGH;
}

/* ----------------------------------------------------------------------------
 * SPI bus callbacks implementing spi_bus_interface_t
 * -------------------------------------------------------------------------- */
static void board_spi_set_cs(void *user_ctx, bool assert)
{
    board_spi_ctx_t *ctx = (board_spi_ctx_t *)user_ctx;
    if (ctx == NULL) {
        return;
    }
    /* Chip-select is active low: assert -> drive LOW, deassert -> drive HIGH */
    board_gpio_write_raw(ctx->cs_pin, !assert);
}

static bus_status_t board_spi_transfer(void *user_ctx, const uint8_t *tx_buf,
                                       uint8_t *rx_buf, size_t len)
{
    (void)user_ctx;
    if (!s_spi_ready || (tx_buf == NULL && rx_buf == NULL)) {
        return BUS_ERR_INVALID_PARAM;
    }
    if (len == 0U) {
        return BUS_OK;
    }

    if (tx_buf != NULL && rx_buf != NULL) {
        /* Full-duplex transfer (register reads, ID reads) */
        if (tkl_spi_transfer(BOARD_SPI_PORT, (void *)(uintptr_t)tx_buf, rx_buf,
                             (uint32_t)len) != OPRT_OK) {
            return BUS_ERR_IO;
        }
    } else if (tx_buf != NULL) {
        /* Transmit only (register writes, FRAM command/address) */
        if (tkl_spi_send(BOARD_SPI_PORT, (void *)(uintptr_t)tx_buf,
                         (uint32_t)len) != OPRT_OK) {
            return BUS_ERR_IO;
        }
    } else {
        /* Receive only: clock out zeros while capturing MISO.
         * Chunked to fit a small zero TX buffer while CS stays asserted. */
        static const uint8_t zero_tx[64] = {0};
        size_t offset = 0U;
        while (offset < len) {
            size_t chunk = len - offset;
            if (chunk > sizeof(zero_tx)) {
                chunk = sizeof(zero_tx);
            }
            if (tkl_spi_transfer(BOARD_SPI_PORT, (void *)zero_tx, rx_buf + offset,
                                 (uint32_t)chunk) != OPRT_OK) {
                return BUS_ERR_IO;
            }
            offset += chunk;
        }
    }

    return BUS_OK;
}

static void board_delay_us(uint32_t us)
{
    if (us == 0U) {
        return;
    }
    /* Only the FRAM wake-up delay (450 us) is used by the drivers on this
     * board; round up to whole TAL milliseconds (1 ms >= 450 us). */
    tal_system_sleep((us + 999U) / 1000U);
}

/* ----------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */
int board_port_init(void)
{
    static bool s_initialized = false;
    if (s_initialized) {
        return 0;
    }

    /* 1. SPI2 pin mux: MOSI=13, MISO=12, SCK=14.
     * The TKL SPI adapter defaults hardware CS to GPIO10; this board shares
     * SPI2 between two slaves with software-driven CS (GPIO15/16), so CS is
     * deliberately mapped to pin 0 which the adapter treats as "no hardware
     * CS" (spics_io_num = -1). */
    if (tkl_io_pinmux_config(TUYA_IO_PIN_13, TUYA_SPI0_MOSI) != OPRT_OK ||
        tkl_io_pinmux_config(TUYA_IO_PIN_12, TUYA_SPI0_MISO) != OPRT_OK ||
        tkl_io_pinmux_config(TUYA_IO_PIN_14, TUYA_SPI0_CLK)  != OPRT_OK ||
        tkl_io_pinmux_config(TUYA_IO_PIN_0,  TUYA_SPI0_CS)   != OPRT_OK) {
        return -1;
    }

    /* 2. Chip-select GPIOs: deselected (HIGH) on boot */
    if (board_gpio_init_output(PIN_CS_FRAM, true) != 0 ||
        board_gpio_init_output(PIN_CS_METER, true) != 0) {
        return -1;
    }

    /* 3. Actuator outputs: LOW = open = safe state on boot */
    if (board_gpio_init_output(PIN_ACTUATOR_TRIAC, false) != 0 ||
        board_gpio_init_output(PIN_ACTUATOR_RELAY_MAIN, false) != 0 ||
        board_gpio_init_output(PIN_ACTUATOR_RELAY_AUX, false) != 0) {
        return -1;
    }

    /* 4. SPI2 master, mode 0, 8-bit, MSB first, 10 MHz, polling (no DMA) */
    TUYA_SPI_BASE_CFG_T spi_cfg = {
        .role          = TUYA_SPI_ROLE_MASTER,
        .mode          = TUYA_SPI_MODE0,
        .type          = TUYA_SPI_SOFT_TYPE,
        .databits      = TUYA_SPI_DATA_BIT8,
        .bitorder      = TUYA_SPI_ORDER_MSB2LSB,
        .freq_hz       = BOARD_SPI_FREQ_HZ,
        .spi_dma_flags = 0,
    };
    if (tkl_spi_init(BOARD_SPI_PORT, &spi_cfg) != OPRT_OK) {
        return -1;
    }

    s_spi_ready   = true;
    s_initialized = true;
    return 0;
}

static spi_bus_interface_t make_spi_bus(board_spi_ctx_t *ctx)
{
    spi_bus_interface_t bus = {
        .transfer = board_spi_transfer,
        .set_cs   = board_spi_set_cs,
        .delay_us = board_delay_us,
        .user_ctx = ctx,
    };
    return bus;
}

spi_bus_interface_t board_port_fram_spi(void)
{
    return make_spi_bus(&s_fram_ctx);
}

spi_bus_interface_t board_port_meter_spi(void)
{
    return make_spi_bus(&s_meter_ctx);
}

gpio_interface_t board_port_gpio(uint8_t pin)
{
    gpio_interface_t iface = {
        .set_level = board_gpio_set_level,
        .get_level = board_gpio_get_level,
        .user_ctx  = (void *)(uintptr_t)pin,
    };
    return iface;
}
