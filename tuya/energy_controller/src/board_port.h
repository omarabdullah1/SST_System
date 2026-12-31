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
 * @brief Configure the shared SPI2 pinmux (MOSI=35, MISO=37, SCK=36),
 *        the three meter chip-select GPIOs (38/45/46) and the actuator GPIOs
 *        (triacs 6/7, relay SET/REST 5/4) into their safe initial state
 *        (chip-selects deselected HIGH, outputs LOW = open).
 * @return 0 on success, negative on failure
 */
int board_port_init(void);

/**
 * @brief SPI bus interface bound to one ACS71020 chip-select.
 * @param channel 0..2 -> CS1 (GPIO38), CS2 (GPIO45), CS3 (GPIO46)
 */
spi_bus_interface_t board_port_meter_spi(uint8_t channel);

/**
 * @brief GPIO interface controlling the given ESP32-S3 GPIO number.
 *        The pin must have been configured as an output by board_port_init().
 */
gpio_interface_t board_port_gpio(uint8_t pin);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_PORT_H */
