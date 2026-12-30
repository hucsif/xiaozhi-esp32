#include "audio_codec.h"
#include "bot.h"
#include "config.h"
#include <algorithm>
#include <driver/i2c_master.h>
#include <esp_codec_dev.h>
#include <esp_codec_dev_defaults.h>
#include <esp_log.h>

// Codec lifetime is the board lifetime. Keep both clocks running while PA is muted.
class DeskbotCodec final : public AudioCodec {
    i2c_master_bus_handle_t bus_ = nullptr;
    const audio_codec_if_t *adc_ = nullptr, *dac_ = nullptr;
    int16_t capture_[2 * BLOCK], playback_[2 * BLOCK];

    const audio_codec_ctrl_if_t* control(uint8_t address) {
        ESP_ERROR_CHECK(i2c_master_probe(bus_, address >> 1, 100));
        audio_codec_i2c_cfg_t c = {};
        c.port = I2C_NUM_0;
        c.addr = address;
        c.bus_handle = bus_;
        auto ctrl = audio_codec_new_i2c_ctrl(&c);
        ESP_ERROR_CHECK(ctrl ? ESP_OK : ESP_FAIL);
        return ctrl;
    }

    void ApplyVolume() {
        int level = std::clamp(output_volume_, 0, 100);
        ESP_ERROR_CHECK(dac_->set_vol(dac_, level ? -60.0f + 0.54f * level : -96.0f));
        ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_8, output_enabled_ && level > 0));
    }

    int Read(int16_t* dest, int samples) override {
        for (int offset = 0; offset < samples;) {
            int n = std::min<int>(BLOCK, samples - offset);
            size_t got = 0, bytes = n * 2 * sizeof(int16_t);
            if (i2s_channel_read(rx_handle_, capture_, bytes, &got, 150) != ESP_OK || got != bytes)
                return 0;
            for (int i = 0; i < n; ++i) {
#ifdef CONFIG_BOT_SWAP
                std::swap(capture_[2*i], capture_[2*i+1]);
#endif
                dest[offset+i] = capture_[2*i];
            }
            follow_feed(capture_, n);
            offset += n;
        }
        return samples;
    }

    int Write(const int16_t* data, int samples) override {
        for (int offset = 0; offset < samples;) {
            int n = std::min<int>(BLOCK, samples - offset);
            for (int i = 0; i < n; ++i)
                playback_[2*i] = playback_[2*i+1] = data[offset+i];
            follow_playback();
            size_t sent = 0, bytes = n * 2 * sizeof(int16_t);
            if (i2s_channel_write(tx_handle_, playback_, bytes, &sent, 150) != ESP_OK || sent != bytes)
                return offset;
            offset += n;
        }
        return samples;
    }

public:
    DeskbotCodec() {
        duplex_ = true;
        input_sample_rate_ = output_sample_rate_ = RATE;
        output_volume_ = 35;
        input_gain_ = CONFIG_BOT_GAIN;
        i2c_master_bus_config_t bus = {};
        bus.i2c_port = I2C_NUM_0;
        bus.sda_io_num = AUDIO_SDA;
        bus.scl_io_num = AUDIO_SCL;
        bus.clk_source = I2C_CLK_SRC_DEFAULT;
        bus.glitch_ignore_cnt = 7;
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus, &bus_));
        i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
        ch.auto_clear_after_cb = true;
        ch.dma_frame_num = BLOCK;
        ESP_ERROR_CHECK(i2s_new_channel(&ch, &tx_handle_, &rx_handle_));
        i2s_std_config_t fmt = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(RATE),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
            .gpio_cfg = {.mclk=AUDIO_MCLK, .bclk=AUDIO_BCLK, .ws=AUDIO_WS,
                         .dout=AUDIO_DOUT, .din=AUDIO_DIN},
        };
        ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &fmt));
        ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle_, &fmt));
        ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
        ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
        es7210_codec_cfg_t a = {};
        a.ctrl_if = control(0x80);
        a.mic_selected = ES7210_SEL_MIC1 | ES7210_SEL_MIC2;
        a.mclk_div = 256;
        adc_ = es7210_codec_new(&a);
        es8311_codec_cfg_t d = {};
        d.ctrl_if = control(0x30);
        d.gpio_if = audio_codec_new_gpio();
        d.pa_pin = GPIO_NUM_NC;
        d.codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC;
        d.use_mclk = true;
        dac_ = es8311_codec_new(&d);
        ESP_ERROR_CHECK(adc_ && dac_ ? ESP_OK : ESP_FAIL);
        esp_codec_dev_sample_info_t fs = {};
        fs.bits_per_sample = 16;
        fs.channel = 2;
        fs.sample_rate = RATE;
        fs.mclk_multiple = 256;
        ESP_ERROR_CHECK(adc_->set_fs(adc_, &fs));
        ESP_ERROR_CHECK(dac_->set_fs(dac_, &fs));
        ESP_ERROR_CHECK(adc_->enable(adc_, true));
        ESP_ERROR_CHECK(dac_->enable(dac_, true));
        ESP_ERROR_CHECK(adc_->set_mic_gain(adc_, input_gain_));
        ApplyVolume();
    }
    void EnableOutput(bool enable) override {
        AudioCodec::EnableOutput(enable);
        ApplyVolume();
    }
    void SetOutputVolume(int volume) override {
        AudioCodec::SetOutputVolume(std::clamp(volume, 0, 100));
        ApplyVolume();
    }
    void SetInputGain(float gain) override {
        AudioCodec::SetInputGain(std::clamp(gain, 0.0f, 36.0f));
        ESP_ERROR_CHECK(adc_->set_mic_gain(adc_, input_gain_));
    }
};

AudioCodec* deskbot_codec() {
    static DeskbotCodec codec;
    return &codec;
}
