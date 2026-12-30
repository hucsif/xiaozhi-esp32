#include "wifi_board.h"
#include "application.h"
#include "button.h"
#include "display/lcd_display.h"
#include "config.h"
#include "bot.h"
#include <driver/spi_master.h>
#include <freertos/task.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>

AudioCodec* deskbot_codec();

bool bot_listening() {
    return Application::GetInstance().GetDeviceState() == kDeviceStateListening;
}

static void output(gpio_num_t pin, int value) {
    ESP_ERROR_CHECK(gpio_set_level(pin, value));
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << pin;
    cfg.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&cfg));
}

static Display* init_lcd() {
    output(DISPLAY_BL_PIN, 0);
    output(DISPLAY_RST_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    output(DISPLAY_RST_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(200));
    spi_bus_config_t spi = {};
    spi.mosi_io_num = DISPLAY_MOSI_PIN;
    spi.sclk_io_num = DISPLAY_CLK_PIN;
    spi.miso_io_num = spi.quadwp_io_num = spi.quadhd_io_num = -1;
    spi.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * 2;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &spi, SPI_DMA_CH_AUTO));
    esp_lcd_panel_io_spi_config_t cfg = {};
    cfg.cs_gpio_num = DISPLAY_CS_PIN;
    cfg.dc_gpio_num = DISPLAY_DC_PIN;
    cfg.spi_mode = 3;
    cfg.pclk_hz = DISPLAY_SPI_HZ;
    cfg.trans_queue_depth = 10;
    cfg.lcd_cmd_bits = cfg.lcd_param_bits = 8;
    esp_lcd_panel_io_handle_t io = nullptr;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &cfg, &io));
    // Use only the shared DCS rectangle writer (2A/2B/2C), never ST7789 init.
    esp_lcd_panel_dev_config_t dev = {};
    dev.reset_gpio_num = GPIO_NUM_NC;
    dev.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    dev.bits_per_pixel = 16;
    esp_lcd_panel_handle_t panel = nullptr;
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &dev, &panel));
    struct Command { uint8_t cmd, wait_ms, len, bytes[32]; };
    static constexpr Command init[] = {
#include "jd9853.inc"
    };
    for (const auto& c : init) {
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(io, c.cmd, c.len ? c.bytes : nullptr, c.len));
        if (c.wait_ms) vTaskDelay(pdMS_TO_TICKS(c.wait_ms));
    }
    auto lcd = new SpiLcdDisplay(io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT, 0, 0, false, false, false);
    output(DISPLAY_BL_PIN, 1);
    return lcd;
}

class DeskbotV2 final : public WifiBoard {
    Button boot_{GPIO_NUM_0};
    Display* lcd_ = nullptr;
public:
    DeskbotV2() {
        output(GPIO_NUM_48, 0);
        output(GPIO_NUM_8, 0);
        output(GPIO_NUM_7, 1);
        output(GPIO_NUM_14, 0);
        motor_init();
        lcd_ = init_lcd();
        follow_start();
        sensors_start();
        boot_.OnClick([] { Application::GetInstance().ToggleChatState(); });
        boot_.OnLongPress([this] {
            Application::GetInstance().Schedule([this] { EnterWifiConfigMode(); });
        });
    }
    AudioCodec* GetAudioCodec() override { return deskbot_codec(); }
    Display* GetDisplay() override { return lcd_; }
    void OnLocalWake() override { follow_wake(); }
    void OnLocalVoice(bool voice) override { follow_voice(voice); }
};

DECLARE_BOARD(DeskbotV2)
