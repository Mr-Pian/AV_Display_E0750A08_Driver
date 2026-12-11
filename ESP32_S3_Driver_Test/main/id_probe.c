// E0750A08 JD79686A candidate probe using the vendor's four BW example LUTs.
#include "probe_bus.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Waveform test selection. Set to 1 to run, 0 to skip.
// WW is disabled by default because it currently holds BUSY_N low at DRF.
#define TEST_WW 0
#define TEST_WB 0
#define TEST_BW 0
#define TEST_BB 1

static const uint8_t PWR_DATA[] = {0x03, 0x00, 0x3F, 0x3F, 0x28};
static const uint8_t TRES_DATA[] = {0x03, 0x20, 0x01, 0xE0};

// JD79686A User Guide v1.2, p.12: B/W example waveform for R1.2 film.
// Each register has 42 bytes (seven six-byte groups); omitted tail bytes are 0.
static const uint8_t LUTC_BW_R12[42] = {
    0x00, 0x19, 0x01, 0x19, 0x01, 0x01,
    0x00, 0x14, 0x01, 0x14, 0x01, 0x02,
    0x00, 0x19, 0x01, 0x19, 0x01, 0x01,
};
static const uint8_t LUTWW_BW_R12[42] = {
    0x40, 0x19, 0x01, 0x19, 0x01, 0x01,
    0x84, 0x14, 0x01, 0x14, 0x01, 0x02,
    0x80, 0x19, 0x01, 0x19, 0x01, 0x01,
};
static const uint8_t LUTBW_BW_R12[42] = {
    0x40, 0x19, 0x01, 0x19, 0x01, 0x01,
    0x84, 0x14, 0x01, 0x14, 0x01, 0x02,
    0x80, 0x19, 0x01, 0x19, 0x01, 0x01,
};
static const uint8_t LUTWB_BW_R12[42] = {
    0x08, 0x19, 0x01, 0x19, 0x01, 0x01,
    0x84, 0x14, 0x01, 0x14, 0x01, 0x02,
    0x04, 0x19, 0x01, 0x19, 0x01, 0x01,
};
static const uint8_t LUTBB_BW_R12[42] = {
    0x08, 0x19, 0x01, 0x19, 0x01, 0x01,
    0x84, 0x14, 0x01, 0x14, 0x01, 0x02,
    0x04, 0x19, 0x01, 0x19, 0x01, 0x01,
};

static const char *const TAG = "e0750_s3";

static bool write_fill_frame(uint8_t command, uint8_t value, size_t length)
{
    if (!wait_ready())
        return false;
    const int64_t start_us = esp_timer_get_time();
    spi_send_command(command);
    spi_send_fill_data(value, length);
    spi_send_command(CMD_DSP);
    const int64_t elapsed_us = esp_timer_get_time() - start_us;
    const uint64_t effective_kbit_s = elapsed_us > 0
        ? ((uint64_t)length * UINT64_C(8000)) / (uint64_t)elapsed_us : 0u;
    ESP_LOGI(TAG, "DTM %02X: sent %zu bytes", (unsigned)command, length);
    ESP_LOGI(TAG, "DTM %02X transfer time=%lld us effective=%llu kbit/s",
             (unsigned)command, (long long)elapsed_us,
             (unsigned long long)effective_kbit_s);
    return true;
}

static bool run_busy_command(uint8_t command, uint32_t timeout_ms, const char *name)
{
    if (!wait_ready())
        return false;
    const int64_t start_us = esp_timer_get_time();
    ESP_LOGI(TAG, "%s: issue 0x%02X; waiting for BUSY_N low (timeout=%lu ms)",
             name, command, (unsigned long)timeout_ms);
    spi_send_command(command);
    const bool busy_low = wait_busy_level(0, timeout_ms, name);
    const int64_t low_seen_us = busy_low ? esp_timer_get_time() : 0;
    if (busy_low)
        ESP_LOGI(TAG, "%s: BUSY_N asserted; waiting for completion", name);
    else
        ESP_LOGW(TAG, "%s: BUSY_N never went low", name);
    const bool busy_high = busy_low && wait_busy_level(1, timeout_ms, name);
    const int64_t end_us = esp_timer_get_time();
    ESP_LOGI(TAG, "%s result: BUSY_N low_seen=%d high_seen=%d level=%d total=%lld ms low_width=%lld ms",
             name, (int)busy_low, (int)busy_high, gpio_get_level(PIN_BUSY),
             (long long)((end_us - start_us) / 1000),
             (long long)(busy_high ? (end_us - low_seen_us) / 1000 : 0));
    return busy_low && busy_high;
}

static bool initialise_jd79686_otp(void)
{
    static const uint8_t dummy = 0x00;
    static const uint8_t tdy_key[] = {0x60, 0xA5};
    static const uint8_t tdy_osc[] = {0x93, 0x18};
    static const uint8_t tdy_vcom[] = {0x73, 0x05};
    static const uint8_t tdy_vgl[] = {0x92, 0x08};
    static const uint8_t tdy_gate[] = {0xA8, 0x3A};
    static const uint8_t tdy_discharge[] = {0x88, 0x06};
    // RES[1:0]=11 selects the 800x600 capacity bucket; R61 sets 800x480.
    // 0xBF selects only the 720x540 bucket and conflicts with this panel width.
    static const uint8_t psr = 0xFF;  // B/W mode, register LUT, 800x600 bucket.
    static const uint8_t cdi = 0x57;
    static const uint8_t osc = 0x3C;
    static const uint8_t tcon = 0x04;
    static const uint8_t vcom = 0x2C;
    static const uint8_t power_saving = 0x40;
    static const uint8_t group = 0x0F;

    if (!write_command_data(CMD_DUMMY, &dummy, 1u) ||
        !write_command_data(CMD_TDY, tdy_key, sizeof(tdy_key)) ||
        !write_command_data(CMD_TDY, tdy_osc, sizeof(tdy_osc)) ||
        !write_command_data(CMD_TDY, tdy_vcom, sizeof(tdy_vcom)) ||
        !write_command_data(CMD_TDY, tdy_vgl, sizeof(tdy_vgl)) ||
        !write_command_data(CMD_TDY, tdy_gate, sizeof(tdy_gate)) ||
        !write_command_data(CMD_TDY, tdy_discharge, sizeof(tdy_discharge)) ||
        !write_command_data(CMD_PSR, &psr, 1u) ||
        !write_command_data(CMD_TRES, TRES_DATA, sizeof(TRES_DATA)) ||
        !write_command_data(CMD_CDI, &cdi, 1u) ||
        !write_command_data(CMD_OSC, &osc, 1u) ||
        !write_command_data(CMD_VCOM, &vcom, 1u) ||
        !write_command_data(CMD_POWER_SAVING, &power_saving, 1u) ||
        !write_command_data(CMD_TCON, &tcon, 1u) ||
        !write_command_data(CMD_GROUP, &group, 1u)) {
        ESP_LOGE(TAG, "JD79686A OTP/default initialization stopped");
        return false;
    }
    return true;
}

static bool load_vendor_bw_waveforms(void)
{
    if (!write_command_data(CMD_LUTC, LUTC_BW_R12, sizeof(LUTC_BW_R12)) ||
        !write_command_data(CMD_LUTWW, LUTWW_BW_R12, sizeof(LUTWW_BW_R12)) ||
        !write_command_data(CMD_LUTBW, LUTBW_BW_R12, sizeof(LUTBW_BW_R12)) ||
        !write_command_data(CMD_LUTWB, LUTWB_BW_R12, sizeof(LUTWB_BW_R12)) ||
        !write_command_data(CMD_LUTBB, LUTBB_BW_R12, sizeof(LUTBB_BW_R12))) {
        ESP_LOGE(TAG, "Failed while loading JD79686A vendor B/W example LUTs");
        return false;
    }
    ESP_LOGI(TAG, "Loaded vendor R1.2 B/W LUTs: WW, BW, WB, BB (42 bytes each)");
    return true;
}

typedef struct {
    const char *name;
    uint8_t old_frame;
    uint8_t new_frame;
} waveform_test_t;

static bool prepare_waveform_trial(void)
{
    reset_panel();
    ESP_LOGI(TAG, "Trial reset complete; BUSY_N=%d", gpio_get_level(PIN_BUSY));

    if (!check_baseline())
        return false;

    ESP_ERROR_CHECK(gpio_set_pull_mode(PIN_SDA, GPIO_FLOATING));
    initialise_spi();

    if (!initialise_jd79686_otp() || !load_vendor_bw_waveforms())
        return false;

    ESP_LOGI(TAG, "PWR(01) data=%02X %02X %02X %02X %02X",
             PWR_DATA[0], PWR_DATA[1], PWR_DATA[2], PWR_DATA[3], PWR_DATA[4]);
    return write_command_data(CMD_PWR, PWR_DATA, sizeof(PWR_DATA));
}

static bool run_waveform_trial(const waveform_test_t *test, size_t frame_bytes)
{
    bool trial_ok = false;

    ESP_LOGW(TAG, "Waveform test: %s", test->name);

    if (!prepare_waveform_trial()) {
        ESP_LOGE(TAG, "%s: initialization failed", test->name);
        goto cleanup;
    }

    if (!write_fill_frame(CMD_DTM1, test->old_frame, frame_bytes) ||
        !write_fill_frame(CMD_DTM2, test->new_frame, frame_bytes)) {
        ESP_LOGE(TAG, "%s: frame transfer failed", test->name);
        goto cleanup;
    }

    if (!run_busy_command(CMD_PON, PON_TIMEOUT_MS, "PON")) {
        ESP_LOGE(TAG, "%s: PON failed", test->name);
        goto cleanup;
    }

    if (!run_busy_command(CMD_DRF, REFRESH_TIMEOUT_MS, "DRF")) {
        ESP_LOGE(TAG, "%s: DRF timed out/failed", test->name);
        goto cleanup;
    }

    if (!run_busy_command(CMD_POF, POF_TIMEOUT_MS, "POF")) {
        ESP_LOGE(TAG, "%s: POF failed", test->name);
        goto cleanup;
    }

    ESP_LOGI(TAG, "%s: completed", test->name);
    trial_ok = true;

cleanup:
    shutdown_spi();
    return trial_ok;
}

static bool run_waveform_tests(void)
{
    const size_t frame_bytes =
        ((size_t)DISPLAY_WIDTH * (size_t)DISPLAY_HEIGHT) / 8u;

    // Preprocessor guards remove disabled cases from the image entirely.
    static const waveform_test_t tests[] = {
#if TEST_WW
        {"WW white->white", 0xFF, 0xFF},
#endif
#if TEST_WB
        {"WB white->black", 0xFF, 0x00},
#endif
#if TEST_BW
        {"BW black->white", 0x00, 0xFF},
#endif
#if TEST_BB
        {"BB black->black", 0x00, 0x00},
#endif
        {NULL, 0x00, 0x00},
    };

    bool all_tests_ok = true;
    unsigned test_count = 0;
    unsigned test_index = 0;

    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (tests[i].name == NULL)
            break;
        ++test_count;
    }

    ESP_LOGW(TAG, "COMPILED waveform selection: WW=%d WB=%d BW=%d BB=%d; count=%u",
             TEST_WW, TEST_WB, TEST_BW, TEST_BB, test_count);

    for (size_t i = 0; i < test_count; ++i) {
        ++test_index;
        ESP_LOGW(TAG, "Running waveform %u/%u: %s",
                 test_index, test_count, tests[i].name);

        if (!run_waveform_trial(&tests[i], frame_bytes)) {
            all_tests_ok = false;
            ESP_LOGW(TAG, "%s failed; next trial will reset before initialization",
                     tests[i].name);
            vTaskDelay(pdMS_TO_TICKS(100) + 1);
        }
    }

    return all_tests_ok;
}

void app_main(void)
{
    setup_pins();
    ESP_LOGI(TAG, "JD79686A waveform test: CLK%d SDA%d CS%d DC%d RST%d BUSY%d",
             PIN_CLK, PIN_SDA, PIN_CS, PIN_DC, PIN_RST, PIN_BUSY);
    vTaskDelay(pdMS_TO_TICKS(100) + 1);
    reset_panel();
    ESP_LOGI(TAG, "BUSY_N after reset=%d", gpio_get_level(PIN_BUSY));
    const bool refresh_ok = run_waveform_tests();
    ESP_LOGI(TAG, "Enabled vendor waveform tests complete: %s",
             refresh_ok ? "all enabled refreshes and power-offs finished"
                        : "one or more enabled tests timed out/failed");
    reset_panel();
    ESP_ERROR_CHECK(gpio_set_pull_mode(PIN_SDA, GPIO_FLOATING));
    ESP_LOGI(TAG, "Probe ended after hardware reset; CS high, CLK low, SDA input.");
}
