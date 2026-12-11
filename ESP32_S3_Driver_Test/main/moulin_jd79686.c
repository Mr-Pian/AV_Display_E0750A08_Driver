// Adapted from avanx/Moulin-EPDPanel src/epd/ctrl/jd79686.c
// at b7eb3bfc4cf963ed95f362a9238ca7b44f744d0c. See Moulin-LICENSE.txt.
#include "probe_bus.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *const TAG = "e0750_s3";

// 1: upstream register-LUT partial update. 0: previously tested OTP full update.
#ifndef MOULIN_REGISTER_PARTIAL
#define MOULIN_REGISTER_PARTIAL 1
#endif
_Static_assert(MOULIN_REGISTER_PARTIAL == 0 || MOULIN_REGISTER_PARTIAL == 1, "Unknown test mode");

// Register LUT mode: 1 clears the screen then draws the notice, 0 tests the center window.
#ifndef MOULIN_FULL_WINDOW
#define MOULIN_FULL_WINDOW 1
#endif
_Static_assert(MOULIN_FULL_WINDOW == 0 || MOULIN_FULL_WINDOW == 1, "Unknown window size");

enum {
    WHITE_HOLD_MS = 1000,
    MOULIN_WHITE = 0x00, MOULIN_BLACK = 0xFF,
    PATCH_WIDTH = MOULIN_FULL_WINDOW ? DISPLAY_WIDTH : 160,
    PATCH_HEIGHT = MOULIN_FULL_WINDOW ? DISPLAY_HEIGHT : 96,
    PATCH_X = (DISPLAY_WIDTH - PATCH_WIDTH) / 2, PATCH_Y = (DISPLAY_HEIGHT - PATCH_HEIGHT) / 2,
    PATCH_RIGHT = PATCH_X + PATCH_WIDTH - 1, PATCH_BOTTOM = PATCH_Y + PATCH_HEIGHT - 1,
};
_Static_assert(PATCH_X % 8 == 0 && PATCH_WIDTH % 8 == 0 && PATCH_HEIGHT % 2 == 0 &&
               PATCH_X >= 0 && PATCH_Y >= 0 && PATCH_X + PATCH_WIDTH <= DISPLAY_WIDTH &&
               PATCH_Y + PATCH_HEIGHT <= DISPLAY_HEIGHT, "Invalid partial window");

typedef struct {
    uint8_t upper, lower;  // Fill bytes when bitmap is NULL.
    const uint8_t *bitmap;
} ram_plane_t;

extern const uint8_t printed_notice_bin[];
extern const uint32_t printed_notice_bin_length;
_Static_assert(DISPLAY_WIDTH == 800 && DISPLAY_HEIGHT == 480, "Regenerate notice for new geometry");

// Copied from the pinned upstream partial path. Its 60-byte VCOM table has
// 42 explicit bytes and an 18-byte zero tail. Pixel tables are 42 bytes each.
static const uint8_t lut_vcom_p[60] = {
    0x01, 0x19, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
};

static const uint8_t lut_ww_p[42] = {
    0x01, 0x19, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
};

static const uint8_t lut_bw_p[42] = {
    0x01, 0x99, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
};

static const uint8_t lut_wb_p[42] = {
    0x01, 0x59, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
};

static const uint8_t lut_bb_p[42] = {
    0x01, 0x19, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
};

static bool send_params(const char *stage, uint8_t command, const uint8_t *data, size_t length)
{
    if (!wait_ready()) {
        ESP_LOGE(TAG, "%s stopped before %02X", stage, command);
        return false;
    }
    spi_send_command(command);
    for (size_t j = 0; j < length; ++j)
        spi_send_data(data + j, 1);
    ESP_LOGI(TAG, "%s TX %02X len=%zu BUSY_N=%d", stage, command, length, gpio_get_level(PIN_BUSY));
    return true;
}

static bool load_partial_luts(void)
{
    // Moulin download_partial_lut(): VCOM, master PWR, timing and five LUTs.
    static const uint8_t vcom = 0x02, power[] = {0x03, 0x00, 0x3F, 0x3F, 0xA0};
    static const uint8_t zero3[3] = {0}, rates[6] = {0x3C, 0x3C, 0x3C, 0x3C, 0x3C, 0x3C};
    return send_params("INIT", 0x82, &vcom, 1) &&
           send_params("INIT", 0x01, power, sizeof(power)) &&
           send_params("INIT", 0x2A, zero3, sizeof(zero3)) &&
           send_params("INIT", 0x31, zero3, 1) &&
           send_params("INIT", 0x32, rates, sizeof(rates)) &&
           send_params("LUT", 0x20, lut_vcom_p, sizeof(lut_vcom_p)) &&
           send_params("LUT", 0x21, lut_ww_p, sizeof(lut_ww_p)) &&
           send_params("LUT", 0x22, lut_bw_p, sizeof(lut_bw_p)) &&
           send_params("LUT", 0x23, lut_wb_p, sizeof(lut_wb_p)) &&
           send_params("LUT", 0x24, lut_bb_p, sizeof(lut_bb_p));
}

static bool init_registers(void)
{
    static const struct {
        uint8_t command, length;
        uint8_t data[6];
    } init[] = {
        {0x4D, 1, {0x55}}, {0xA6, 1, {0x38}}, {0xB4, 1, {0x5D}},
        {0xB6, 1, {0x80}}, {0xB7, 1, {0x00}}, {0xF7, 1, {0x02}},
        // One IC: no slave-only AE/A0, no cascade clock, 800-wide capacity.
        {0xE0, 1, {0x00}}, {0x00, 2, {MOULIN_REGISTER_PARTIAL ? 0xFF : 0xDF, 0x0D}},
        {0x06, 6, {0x57, 0x24, 0x28, 0x32, 0x08, 0x48}},
#if !MOULIN_REGISTER_PARTIAL
        {0x30, 1, {0x3C}},  // Partial init uses 31/32 instead.
#endif
        {0x50, 1, {0x47}}, {0x60, 1, {0x31}},
        {0x61, 4, {DISPLAY_WIDTH >> 8, DISPLAY_WIDTH & 255,
                   DISPLAY_HEIGHT >> 8, DISPLAY_HEIGHT & 255}},
        {0x62, 4, {0, 0, 0, 0}}, {0xE8, 1, {0x01}},
    };
    for (size_t i = 0; i < sizeof(init) / sizeof(init[0]); ++i) {
        if (!send_params("INIT", init[i].command, init[i].data, init[i].length))
            return false;
    }
    return !MOULIN_REGISTER_PARTIAL || load_partial_luts();
}

static bool write_plane(uint8_t cmd, ram_plane_t plane)
{
    _Static_assert(DISPLAY_WIDTH % 8 == 0 && DISPLAY_HEIGHT % 2 == 0, "Split geometry");
    const size_t half = MOULIN_REGISTER_PARTIAL ? PATCH_WIDTH / 8u * (PATCH_HEIGHT / 2u) :
                                                  DISPLAY_WIDTH / 8u * (DISPLAY_HEIGHT / 2u);
    if (plane.bitmap && printed_notice_bin_length != 2u * half) {
        ESP_LOGE(TAG, "Notice bitmap size differs from RAM window");
        return false;
    }
    if (MOULIN_REGISTER_PARTIAL) {
        // Upstream reselects the same inclusive window before EACH RAM plane.
        static const uint8_t window[] = {
            PATCH_X >> 8, PATCH_X & 255, PATCH_RIGHT >> 8, PATCH_RIGHT & 255,
            PATCH_Y >> 8, PATCH_Y & 255, PATCH_BOTTOM >> 8, PATCH_BOTTOM & 255, 0
        };
        if (!send_params("WINDOW", 0x91, NULL, 0) ||
            !send_params("WINDOW", 0x90, window, sizeof(window)))
            return false;
    }
    if (!wait_ready()) {
        ESP_LOGE(TAG, "RAM stopped before %02X", cmd);
        return false;
    }
    const int64_t start = esp_timer_get_time();
    spi_send_command(cmd);
    if (plane.bitmap) {
        spi_send_data(plane.bitmap, half * 2u);
    } else {
        spi_send_fill_data(plane.upper, half);
        spi_send_fill_data(plane.lower, half);
    }
    ESP_LOGI(TAG, "RAM TX %02X bytes=%zu %s time=%lld us BUSY_N=%d",
             cmd, half * 2u, plane.bitmap ? "bitmap" : "fill", (long long)(esp_timer_get_time() - start),
             gpio_get_level(PIN_BUSY));
    return true;
}

static bool busy_phase(const char *name, uint8_t cmd, uint32_t limit_ms, uint32_t min_ms)
{
    if (!wait_ready()) {
        ESP_LOGE(TAG, "%s stopped before TX %02X", name, cmd);
        return false;
    }
    ESP_LOGI(TAG, "%s TX %02X", name, cmd);
    spi_send_command(cmd);
    const int64_t start = esp_timer_get_time();
    if (!wait_busy_level(0, 250, name)) {
        ESP_LOGE(TAG, "%s %02X: BUSY low not observed in 250 ms", name, cmd);
        return false;
    }
    const int64_t asserted = esp_timer_get_time();
    const uint32_t assert_ms = (uint32_t)((asserted - start) / 1000);
    if (assert_ms >= limit_ms || !wait_busy_level(1, limit_ms - assert_ms, name)) {
        ESP_LOGE(TAG, "%s %02X: BUSY did not release; observed low for %lld ms", name, cmd,
                 (long long)((esp_timer_get_time() - asserted) / 1000));
        return false;
    }
    const int64_t end = esp_timer_get_time();
    const uint32_t elapsed_ms = (uint32_t)((end - start) / 1000);
    ESP_LOGI(TAG, "%s %02X: BUSY low after %lu ms, released after %lu ms (low %lld us)",
             name, cmd, (unsigned long)assert_ms, (unsigned long)elapsed_ms,
             (long long)(end - asserted));
    if (elapsed_ms < min_ms)
        vTaskDelay(pdMS_TO_TICKS(min_ms - elapsed_ms) + 1);
    return true;
}

static bool refresh_frame(ram_plane_t old_plane, ram_plane_t new_plane)
{
    setup_pins();
    vTaskDelay(pdMS_TO_TICKS(100) + 1);
    reset_panel();
    const bool connected = check_baseline();
    ESP_ERROR_CHECK(gpio_set_pull_mode(PIN_SDA, GPIO_FLOATING));
    if (!connected) {
        ESP_LOGE(TAG, "Moulin stopped before initialization: idle status check failed");
        return false;
    }
    drive(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(100) + 1);
    drive(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(100) + 1);
    ESP_LOGI(TAG, "Moulin RESET 100/100 ms BUSY_N=%d", gpio_get_level(PIN_BUSY));
    initialise_spi();
    static const uint8_t key = 0xA5;
    if (init_registers() && write_plane(CMD_DTM1, old_plane) &&
        write_plane(CMD_DTM2, new_plane) &&
        busy_phase("PON", CMD_PON, PON_TIMEOUT_MS, 200) &&
        busy_phase("DRF", CMD_DRF, REFRESH_TIMEOUT_MS, 0) &&
        busy_phase("POF", CMD_POF, POF_TIMEOUT_MS, 60) &&
        write_command_data(0x07, &key, 1)) {
        vTaskDelay(pdMS_TO_TICKS(60) + 1);
        shutdown_spi();
        ESP_LOGI(TAG, "Moulin DONE: PON/DRF/POF BUSY cycles observed, sleep 07/A5 sent");
        return true;
    }
    shutdown_spi();
    setup_pins();
    reset_panel();
    const bool idle = check_baseline();
    ESP_ERROR_CHECK(gpio_set_pull_mode(PIN_SDA, GPIO_FLOATING));
    ESP_LOGW(TAG, "Moulin stopped; reset idle=%d", idle);
    return false;
}

void app_main(void)
{
    const ram_plane_t white = {.upper = MOULIN_WHITE, .lower = MOULIN_WHITE};
    const ram_plane_t black = {.upper = MOULIN_BLACK, .lower = MOULIN_BLACK};
    const ram_plane_t black_top = {.upper = MOULIN_BLACK, .lower = MOULIN_WHITE};
    if (MOULIN_REGISTER_PARTIAL && MOULIN_FULL_WINDOW) {
        ESP_LOGI(TAG, "Moulin full-screen 1/2 WHITE (%dx%d)", DISPLAY_WIDTH, DISPLAY_HEIGHT);
        if (!refresh_frame(black, white))
            return;
        vTaskDelay(pdMS_TO_TICKS(WHITE_HOLD_MS));
        ESP_LOGI(TAG, "Moulin full-screen 2/2 NOTICE (%dx%d)", DISPLAY_WIDTH, DISPLAY_HEIGHT);
        refresh_frame(white, (ram_plane_t){.bitmap = printed_notice_bin});
    } else if (MOULIN_REGISTER_PARTIAL) {
        ESP_LOGI(TAG, "Moulin register LUT center window (%dx%d at %d,%d)",
                 PATCH_WIDTH, PATCH_HEIGHT, PATCH_X, PATCH_Y);
        refresh_frame((ram_plane_t){.upper = MOULIN_WHITE, .lower = MOULIN_BLACK}, black_top);
    } else {
        ESP_LOGI(TAG, "Moulin JD79686AB OTP full refresh (800x480, single CS)");
        refresh_frame(white, black_top);
    }
}
