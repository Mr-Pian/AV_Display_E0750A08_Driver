#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"

#define PIN_SDA   GPIO_NUM_4
#define PIN_CLK   GPIO_NUM_5
#define PIN_CS    GPIO_NUM_6
#define PIN_DC    GPIO_NUM_7
#define PIN_RST   GPIO_NUM_15
#define PIN_BUSY  GPIO_NUM_16

enum {
    HALF_CLOCK_US = 10,
    SPI_CLOCK_HZ = 10000000,
    SPI_DMA_CHUNK_BYTES = 4096,
    BUSY_FAST_POLLS = 32,
    CMD_DUMMY = 0x08,
    CMD_PSR = 0x00,
    CMD_PWR = 0x01,
    CMD_POF = 0x02,
    CMD_PON = 0x04,
    CMD_DTM1 = 0x10,
    CMD_DSP = 0x11,
    CMD_DRF = 0x12,
    CMD_DTM2 = 0x13,
    CMD_CDI = 0x50,
    CMD_TCON = 0x60,
    CMD_TRES = 0x61,
    CMD_LUTC = 0x20,
    CMD_LUTWW = 0x21,
    CMD_LUTBW = 0x22,
    CMD_LUTWB = 0x23,
    CMD_LUTBB = 0x24,
    CMD_OSC = 0x30,
    CMD_FLG = 0x71,
    CMD_TDY = 0xF8,
    CMD_VCOM = 0x82,
    CMD_POWER_SAVING = 0xE8,
    CMD_GROUP = 0x26,
    FLG_READY = 0x01,
    FLG_PON = 0x04,
    IDLE_BASELINE = 0x13,  // Measured on this panel, not a silicon ID.
    PON_TIMEOUT_MS = 3000,
    POF_TIMEOUT_MS = 3000,
    REFRESH_TIMEOUT_MS = 30000,
    DISPLAY_WIDTH = 800,
    DISPLAY_HEIGHT = 480,
};

void drive(gpio_num_t pin, unsigned level);
void setup_pins(void);
bool wait_ready(void);
void spi_send_command(uint8_t command);
void spi_send_data(const uint8_t *data, size_t length);
void spi_send_fill_data(uint8_t value, size_t length);
void initialise_spi(void);
void shutdown_spi(void);
bool write_command_data(uint8_t command, const uint8_t *data, size_t length);
void reset_panel(void);
bool check_baseline(void);
bool wait_busy_level(int level, uint32_t timeout_ms, const char *name);
