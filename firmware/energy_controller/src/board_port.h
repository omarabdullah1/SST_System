/**
 * @file board_port.h
 * @brief Board support layer mapping ESP32-S3 SPI2/GPIOs onto the portable
 *        c_drivers bus interfaces, using TuyaOpen TKL APIs.
 */

#ifndef BOARD_PORT_H
#define BOARD_PORT_H

#include <stdint.h>
#include "bus_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configure SPI2 pinmux, software chip-select GPIOs (15/16) and
 *        actuator GPIOs (2/4/5) into their safe initial state (open / deselected).
 * @return 0 on success, negative on failure
 */
int board_port_init(void);

/**
 * @brief SPI bus interface bound to the FRAM chip-select (GPIO15).
 */
spi_bus_interface_t board_port_fram_spi(void);

/**
 * @brief SPI bus interface bound to the meter chip-select (GPIO16).
 */
spi_bus_interface_t board_port_meter_spi(void);

/**
 * @brief GPIO interface controlling the given ESP32-S3 GPIO number.
 *        The pin must have been configured as an output by board_port_init().
 */
gpio_interface_t board_port_gpio(uint8_t pin);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_PORT_H */
