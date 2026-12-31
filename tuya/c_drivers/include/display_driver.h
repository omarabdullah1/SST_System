/**
 * @file display_driver.h
 * @brief Standardized Hardware-Agnostic Graphic / Character Display Driver Interface.
 *
 * Decouples rendering and UI generation from physical display controllers
 * (SSD1306, ST7789, ILI9341, e-Paper).
 */

#ifndef DISPLAY_DRIVER_H
#define DISPLAY_DRIVER_H

#include "bus_interface.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    COLOR_FORMAT_MONO_1BPP,
    COLOR_FORMAT_RGB565,
    COLOR_FORMAT_RGB888
} display_color_format_t;

typedef struct {
    uint16_t x0;
    uint16_t y0;
    uint16_t x1;
    uint16_t y1;
} display_rect_t;

typedef struct {
    spi_bus_interface_t bus;
    gpio_interface_t    pin_dc;     /**< Data/Command control pin */
    gpio_interface_t    pin_reset;  /**< Hardware reset pin */
    uint16_t            width;
    uint16_t            height;
    display_color_format_t color_fmt;
    bool                initialized;
} display_handle_t;

bus_status_t display_init(display_handle_t *handle);
bus_status_t display_flush_window(display_handle_t *handle, const display_rect_t *rect, const uint8_t *pixel_data);
bus_status_t display_set_backlight(display_handle_t *handle, uint8_t brightness_pct);
bus_status_t display_sleep(display_handle_t *handle, bool enable_sleep);

#ifdef __cplusplus
}
#endif

#endif /* DISPLAY_DRIVER_H */
