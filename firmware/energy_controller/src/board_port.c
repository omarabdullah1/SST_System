/**
 * @file board_port.c
 * @brief ESP32-S3 TKL implementation of the SPI2/GPIO board support layer.
 *
 * Shared SPI2 bus (3x ACS71020 power meters, software chip-selects):
 *   MOSI = GPIO35, SCK = GPIO36, MISO = GPIO37
 *   CS1 = GPIO38 (U8), CS2 = GPIO45 (U9), CS3 = GPIO46 (U10)
 *
 * Actuators (active high, LOW = open / safe):
 *   GPIO6  channel 1 triac (via VOM160RT -> BTA316B)
 *   GPIO7  channel 2 triac (via VOM160RT -> BTA316B)
 *   GPIO5  channel 3 latching relay SET coil  (ADW1205HLW)
 *   GPIO4  channel 3 latching relay REST coil (ADW1205HLW)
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

static board_spi_ctx_t s_meter_ctx[BOARD_NUM_CHANNELS] = {
    { .cs_pin = PIN_CS_METER_1 },
    { .cs_pin = PIN_CS_METER_2 },
    { .cs_pin = PIN_CS_METER_3 },
};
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

static int board_gpio_init_input(uint32_t pin)
{
    if (pin >= (uint32_t)TUYA_GPIO_NUM_MAX) {
        return -1;
    }
    TUYA_GPIO_BASE_CFG_T cfg = {
        .mode   = TUYA_GPIO_PULLUP,
        .direct = TUYA_GPIO_INPUT,
        .level  = TUYA_GPIO_LEVEL_HIGH,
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
        /* Transmit only (register writes) */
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

    /* 1. SPI2 pin mux: MOSI=35, MISO=37, SCK=36.
     * The TKL SPI adapter defaults hardware CS to GPIO10; this board shares
     * SPI2 between three slaves with software-driven CS (GPIO38/45/46), so
     * CS is deliberately mapped to pin 0 which the adapter treats as
     * "no hardware CS" (spics_io_num = -1). */
    if (tkl_io_pinmux_config(TUYA_IO_PIN_35, TUYA_SPI0_MOSI) != OPRT_OK ||
        tkl_io_pinmux_config(TUYA_IO_PIN_37, TUYA_SPI0_MISO) != OPRT_OK ||
        tkl_io_pinmux_config(TUYA_IO_PIN_36, TUYA_SPI0_CLK)  != OPRT_OK ||
        tkl_io_pinmux_config(TUYA_IO_PIN_0,  TUYA_SPI0_CS)   != OPRT_OK) {
        return -1;
    }

    /* 2. Meter chip-select GPIOs: deselected (HIGH) on boot */
    if (board_gpio_init_output(PIN_CS_METER_1, true) != 0 ||
        board_gpio_init_output(PIN_CS_METER_2, true) != 0 ||
        board_gpio_init_output(PIN_CS_METER_3, true) != 0) {
        return -1;
    }

    /* 3. Actuator outputs: LOW = open = safe state on boot */
    if (board_gpio_init_output(PIN_ACTUATOR_TRIAC_1, false) != 0 ||
        board_gpio_init_output(PIN_ACTUATOR_TRIAC_2, false) != 0 ||
        board_gpio_init_output(PIN_ACTUATOR_RELAY_SET, false) != 0 ||
        board_gpio_init_output(PIN_ACTUATOR_RELAY_REST, false) != 0) {
        return -1;
    }

    /* 4. Zero-cross detector input (GPIO8, unused by on/off control) */
    if (board_gpio_init_input(PIN_ZCD_INPUT) != 0) {
        return -1;
    }

    /* 5. SPI2 master, mode 0, 8-bit, MSB first, 10 MHz, polling (no DMA) */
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

spi_bus_interface_t board_port_meter_spi(uint8_t channel)
{
    if (channel >= BOARD_NUM_CHANNELS) {
        spi_bus_interface_t empty = {0};
        return empty;
    }
    return make_spi_bus(&s_meter_ctx[channel]);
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
