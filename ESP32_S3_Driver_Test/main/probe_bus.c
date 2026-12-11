#include "probe_bus.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_BIT(pin) (UINT64_C(1) << (pin))

static const char *const TAG = "e0750_s3";
static spi_device_handle_t panel_spi;
static bool spi_bus_ready;
DMA_ATTR static uint8_t spi_tx_chunk[SPI_DMA_CHUNK_BYTES] __attribute__((aligned(4)));

static void half_clock(void)
{
    esp_rom_delay_us(HALF_CLOCK_US);
}

void drive(gpio_num_t pin, unsigned level)
{
    ESP_ERROR_CHECK(gpio_set_level(pin, level));
}

void setup_pins(void)
{
    const uint64_t outputs = PIN_BIT(PIN_CLK) | PIN_BIT(PIN_CS) |
                             PIN_BIT(PIN_DC) | PIN_BIT(PIN_RST);
    gpio_config_t cfg = {
        .pin_bit_mask = outputs,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    drive(PIN_CLK, 0);
    drive(PIN_CS, 1);
    drive(PIN_DC, 1);
    drive(PIN_RST, 1);

    cfg.pin_bit_mask = PIN_BIT(PIN_SDA);
    cfg.mode = GPIO_MODE_INPUT;
    ESP_ERROR_CHECK(gpio_config(&cfg));

    cfg.pin_bit_mask = PIN_BIT(PIN_BUSY);
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&cfg));
}

bool wait_ready(void)
{
    for (unsigned i = 0; i < 100; ++i) {
        if (gpio_get_level(PIN_BUSY))
            return true;
        vTaskDelay(pdMS_TO_TICKS(10) + 1);
    }
    ESP_LOGW(TAG, "BUSY_N stayed low; stopping SPI traffic");
    return false;
}

static void transmit_byte(uint8_t value)
{
    for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
        drive(PIN_SDA, (value & mask) != 0);
        half_clock();
        drive(PIN_CLK, 1);
        half_clock();
        drive(PIN_CLK, 0);
    }
}

static void send_command(uint8_t command)
{
    drive(PIN_DC, 0);
    ESP_ERROR_CHECK(gpio_set_direction(PIN_SDA, GPIO_MODE_OUTPUT));
    drive(PIN_SDA, 0);
    half_clock();
    drive(PIN_CS, 0);
    transmit_byte(command);
    drive(PIN_CS, 1);
    ESP_ERROR_CHECK(gpio_set_direction(PIN_SDA, GPIO_MODE_INPUT));
    drive(PIN_DC, 1);
    half_clock();
}

static void gpio_send_command(uint8_t command)
{
    send_command(command);
}

void spi_send_command(uint8_t command)
{
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 8,
    };
    transaction.tx_data[0] = command;
    drive(PIN_DC, 0);
    ESP_ERROR_CHECK(spi_device_transmit(panel_spi, &transaction));
}

void spi_send_data(const uint8_t *data, size_t length)
{
    if (length == 0u)
        return;

    ESP_ERROR_CHECK(spi_device_acquire_bus(panel_spi, portMAX_DELAY));
    drive(PIN_DC, 1);
    while (length > 0u) {
        const size_t chunk = length < sizeof(spi_tx_chunk)
                                 ? length : sizeof(spi_tx_chunk);
        memcpy(spi_tx_chunk, data, chunk);
        spi_transaction_t transaction = {
            .length = chunk * 8u,
            .tx_buffer = spi_tx_chunk,
            .flags = chunk < length ? SPI_TRANS_CS_KEEP_ACTIVE : 0u,
        };
        ESP_ERROR_CHECK(spi_device_transmit(panel_spi, &transaction));
        data += chunk;
        length -= chunk;
    }
    spi_device_release_bus(panel_spi);
}

void spi_send_fill_data(uint8_t value, size_t length)
{
    ESP_ERROR_CHECK(spi_device_acquire_bus(panel_spi, portMAX_DELAY));
    drive(PIN_DC, 1);
    while (length > 0u) {
        const size_t chunk = length < sizeof(spi_tx_chunk)
                                 ? length : sizeof(spi_tx_chunk);
        memset(spi_tx_chunk, value, chunk);
        spi_transaction_t transaction = {
            .length = chunk * 8u,
            .tx_buffer = spi_tx_chunk,
            .flags = chunk < length ? SPI_TRANS_CS_KEEP_ACTIVE : 0u,
        };
        ESP_ERROR_CHECK(spi_device_transmit(panel_spi, &transaction));
        length -= chunk;
    }
    spi_device_release_bus(panel_spi);
}

void initialise_spi(void)
{
    spi_bus_config_t bus_config = {
        .mosi_io_num = PIN_SDA,
        .miso_io_num = -1,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_DMA_CHUNK_BYTES,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t device_config = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &device_config, &panel_spi));
    spi_bus_ready = true;
    ESP_LOGI(TAG, "SPI2 ready: MOSI=%d SCLK=%d CS=%d mode=0 clock=%d Hz",
             PIN_SDA, PIN_CLK, PIN_CS, SPI_CLOCK_HZ);
}

void shutdown_spi(void)
{
    if (panel_spi != NULL) {
        ESP_ERROR_CHECK(spi_bus_remove_device(panel_spi));
        panel_spi = NULL;
    }
    if (spi_bus_ready) {
        ESP_ERROR_CHECK(spi_bus_free(SPI2_HOST));
        spi_bus_ready = false;
    }
    // Return SDA to GPIO input mode so the next 0x71 baseline read can
    // observe the controller's response instead of the SPI MOSI output.
    ESP_ERROR_CHECK(gpio_set_direction(PIN_SDA, GPIO_MODE_INPUT));
}

bool write_command_data(uint8_t command, const uint8_t *data, size_t length)
{
    if (!wait_ready())
        return false;
    spi_send_command(command);
    if (length != 0u)
        spi_send_data(data, length);
    return true;
}

static uint8_t read_byte(void)
{
    uint8_t value = 0;
    drive(PIN_CS, 0);
    for (unsigned bit = 0; bit < 8; ++bit) {
        half_clock();
        drive(PIN_CLK, 1);
        half_clock();
        value = (uint8_t)((value << 1) | gpio_get_level(PIN_SDA));
        drive(PIN_CLK, 0);
    }
    drive(PIN_CS, 1);
    half_clock();
    return value;
}

static bool read_register(uint8_t command, uint8_t *data, size_t length)
{
    if (!wait_ready())
        return false;
    gpio_send_command(command);
    for (size_t i = 0; i < length; ++i) {
        if (!gpio_get_level(PIN_BUSY)) {
            ESP_LOGW(TAG, "BUSY_N fell during command %02X; stopping", command);
            drive(PIN_CS, 1);
            return false;
        }
        data[i] = read_byte();
    }
    return true;
}

void reset_panel(void)
{
    drive(PIN_CS, 1);
    drive(PIN_CLK, 0);
    drive(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
    drive(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50) + 1);
}

static const gpio_pull_mode_t biases[] = {GPIO_PULLUP_ONLY, GPIO_PULLDOWN_ONLY};
static const char *const bias_names[] = {"up", "down"};

bool check_baseline(void)
{
    uint8_t flg[2];
    for (unsigned i = 0; i < 2; ++i) {
        ESP_ERROR_CHECK(gpio_set_pull_mode(PIN_SDA, biases[i]));
        if (!read_register(CMD_FLG, &flg[i], 1))
            return false;
        ESP_LOGI(TAG, "SDA=%s FLG(71)=%02X BUSY_N=%d", bias_names[i],
                 (unsigned)flg[i], gpio_get_level(PIN_BUSY));
    }
    if (flg[0] == 0xff && flg[1] == 0) {
        ESP_LOGW(TAG, "SDA follows pulls (FF/00); refresh test skipped. Check SDA return path.");
        return false;
    }
    if (flg[0] != flg[1] || !(flg[0] & FLG_READY) || (flg[0] & FLG_PON)) {
        ESP_LOGW(TAG, "No repeatable ready, power-off status; refresh test skipped.");
        return false;
    }
    if (flg[0] != IDLE_BASELINE)
        ESP_LOGW(TAG, "Idle status differs from earlier C5 reading 13.");
    return true;
}

bool wait_busy_level(int level, uint32_t timeout_ms, const char *name)
{
    const TickType_t start = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    const int64_t wait_start_us = esp_timer_get_time();
    int64_t last_report_us = wait_start_us;
    // At 100 Hz a one-tick sleep can round a sub-ms DRF pulse up to 10 ms.
    // Poll for the rising edge at 50 us initially, then yield for long refreshes.
    size_t fast_polls = level == 0 ? BUSY_FAST_POLLS : 320;
    const uint32_t poll_us = level == 0 ? 1000 : 50;
    do {
        if (gpio_get_level(PIN_BUSY) == level)
            return true;
        if (level == 1) {
            const int64_t now_us = esp_timer_get_time();
            if (now_us - last_report_us >= 5000000) {
                ESP_LOGW(TAG, "%s still busy: BUSY_N=%d elapsed=%lld ms (limit %lu ms)",
                         name, gpio_get_level(PIN_BUSY),
                         (long long)((now_us - wait_start_us) / 1000),
                         (unsigned long)timeout_ms);
                last_report_us = now_us;
            }
        }
        if (fast_polls > 0) {
            --fast_polls;
            esp_rom_delay_us(poll_us);
        } else {
            vTaskDelay(1);
        }
    } while ((TickType_t)(xTaskGetTickCount() - start) < timeout);
    return gpio_get_level(PIN_BUSY) == level;
}
