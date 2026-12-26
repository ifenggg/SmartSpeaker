#include "smart_speaker_audio_codec.h"

#include <driver/i2s_std.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/task.h>

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "config.h"
#include "settings.h"

extern const uint8_t speaker_ok_start[] asm("_binary_speaker_ok_pcm_start");
extern const uint8_t speaker_ok_end[] asm("_binary_speaker_ok_pcm_end");

void SmartSpeakerAudioCodec::SetSharedGain(int q15) {
    shared_gain_.store(q15);
    gain_at_ms_.store(static_cast<uint32_t>(esp_timer_get_time() / 1000));
}

static const char* TAG = "S3Audio";

SmartSpeakerAudioCodec::SmartSpeakerAudioCodec(int input_sample_rate, int output_sample_rate,
                                               gpio_num_t mic_ws, gpio_num_t mic_bclk,
                                               gpio_num_t mic_din, gpio_num_t spk_bclk,
                                               gpio_num_t spk_ws, gpio_num_t spk_dout)
    : mic_ws_(mic_ws),
      mic_bclk_(mic_bclk),
      mic_din_(mic_din),
      spk_bclk_(spk_bclk),
      spk_ws_(spk_ws),
      spk_dout_(spk_dout) {
    /*
     * These two members live in AudioCodec, not in this derived class.
     * A previous version declared same-named fields here, hiding the base
     * members; AudioService then saw output_sample_rate()==0 while the local
     * log printed 24000.  Assign the base members directly.
     */
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;

    duplex_ = false;
    input_reference_ = false;
    input_channels_ = 1;
    output_channels_ = 1;

    CreateTxChannel();
    CreateRxChannel();

    ESP_LOGI(TAG,
             "[S3音频] PCM5102 I2S 输出初始化成功：BCLK=GPIO%d LRCK=GPIO%d DATA=GPIO%d，"
             "%d Hz / 16-bit / 双声道",
             static_cast<int>(spk_bclk_), static_cast<int>(spk_ws_), static_cast<int>(spk_dout_),
             output_sample_rate_);
    ESP_LOGI(TAG,
             "[S3音频] INMP441 麦克风初始化成功：WS=GPIO%d BCLK=GPIO%d SD=GPIO%d，"
             "%d Hz / 32-bit 采样（INMP441 24-bit 左对齐）/ 单声道左",
             static_cast<int>(mic_ws_), static_cast<int>(mic_bclk_), static_cast<int>(mic_din_),
             input_sample_rate_);
}

SmartSpeakerAudioCodec::~SmartSpeakerAudioCodec() {
    if (rx_handle_ != nullptr) {
        if (input_enabled_) {
            i2s_channel_disable(rx_handle_);
        }
        i2s_del_channel(rx_handle_);
        rx_handle_ = nullptr;
    }
    if (tx_handle_ != nullptr) {
        if (output_enabled_) {
            i2s_channel_disable(tx_handle_);
        }
        i2s_del_channel(tx_handle_);
        tx_handle_ = nullptr;
    }
}

void SmartSpeakerAudioCodec::Start() {
    AudioCodec::Start();
    // The previous square-law output_volume is not calibrated for this curve.
    output_volume_ = std::clamp<int>(Settings("audio").GetInt("s3_trim_vol", 50), 0, 100);
    ESP_LOGI(TAG,
             "[S3音频] 音频编解码器已启动：AI TTS 将经 PCM5102 输出，"
             "当前输出音量=%d",
             output_volume_);
}

void SmartSpeakerAudioCodec::SetOutputVolume(int volume) {
    output_volume_ = std::clamp(volume, 0, 100);
    Settings("audio", true).SetInt("s3_trim_vol", output_volume_);
    ESP_LOGI(TAG, "S3 volume=%d%%", output_volume_);
}

// Called only on the control worker, after cloud playback has been stopped.
void SmartSpeakerAudioCodec::PlayConfirmation() {
    EnableOutput(true);
    int16_t chunk[480];
    for (auto p = speaker_ok_start; p < speaker_ok_end;) {
        size_t bytes = std::min<size_t>(speaker_ok_end - p, sizeof(chunk));
        memcpy(chunk, p, bytes);
        int n = bytes / sizeof(int16_t);
        if (Write(chunk, n) != n)
            return;
        p += bytes;
    }
    // Let the last DMA descriptors finish before Idle triggers RELEASE.
    vTaskDelay(pdMS_TO_TICKS(80));
}

void SmartSpeakerAudioCodec::CreateTxChannel() {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(XIAOZHI_I2S_PORT(0), I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM;
    chan_cfg.auto_clear_after_cb = true;
    chan_cfg.auto_clear_before_cb = false;
    chan_cfg.intr_priority = 0;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, nullptr));

    i2s_std_config_t tx_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(static_cast<uint32_t>(output_sample_rate_)),
        /*
         * The PCM5102 path was validated with the S3_test firmware using MSB
         * (left-justified) I2S slots.  Keep the TX format aligned with that
         * path; RX uses the INMP441 configuration below.
         */
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg =
            {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = spk_bclk_,
                .ws = spk_ws_,
                .dout = spk_dout_,
                .din = I2S_GPIO_UNUSED,
                .invert_flags =
                    {
                        .mclk_inv = false,
                        .bclk_inv = false,
                        .ws_inv = false,
                    },
            },
    };
    tx_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &tx_cfg));
}

void SmartSpeakerAudioCodec::CreateRxChannel() {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(XIAOZHI_I2S_PORT(1), I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM;
    chan_cfg.auto_clear_after_cb = false;
    chan_cfg.auto_clear_before_cb = false;
    chan_cfg.intr_priority = 0;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &rx_handle_));

    /*
     * On ESP32-S3, a 24-bit RX data width makes the I2S driver deliver packed
     * 3-byte samples.  The read path below treats each sample as int32_t, so
     * configure a 32-bit data width (and keep the 32-bit slot) to get 4-byte
     * words.  The INMP441's 24-bit payload remains left-aligned in the upper
     * bits, and the existing >>16 conversion stays valid.
     */
    i2s_std_config_t rx_cfg = {
        .clk_cfg =
            {
                .sample_rate_hz = static_cast<uint32_t>(input_sample_rate_),
                .clk_src = I2S_CLK_SRC_DEFAULT,
#if SOC_I2S_HW_VERSION_2
                .ext_clk_freq_hz = 0,
#endif
                /* 384 keeps the 16 kHz MCLK/BCLK divider integral. */
                .mclk_multiple = I2S_MCLK_MULTIPLE_384,
                .bclk_div = 8,
            },
        .slot_cfg =
            {
                .data_bit_width = I2S_DATA_BIT_WIDTH_32BIT,
                .slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT,
                .slot_mode = I2S_SLOT_MODE_MONO,
                .slot_mask = I2S_STD_SLOT_LEFT,
                .ws_width = 32,
                .ws_pol = false,
                .bit_shift = true,
#if SOC_I2S_HW_VERSION_2
                .left_align = true,
                .big_endian = false,
                .bit_order_lsb = false,
#endif
            },
        .gpio_cfg =
            {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = mic_bclk_,
                .ws = mic_ws_,
                .dout = I2S_GPIO_UNUSED,
                .din = mic_din_,
                .invert_flags =
                    {
                        .mclk_inv = false,
                        .bclk_inv = false,
                        .ws_inv = false,
                    },
            },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle_, &rx_cfg));
}

void SmartSpeakerAudioCodec::SetTransportAllowed(bool allowed) {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    transport_allowed_.store(allowed);

    if (allowed) {
        if (!output_enabled_) {
            ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
            AudioCodec::EnableOutput(true);
            ESP_LOGI(TAG, "[S3音频] I2S 输出已开启，等待 AI 语音 PCM 数据");
        }
    } else {
        if (output_enabled_) {
            ESP_ERROR_CHECK(i2s_channel_disable(tx_handle_));
            AudioCodec::EnableOutput(false);
            ESP_LOGI(TAG, "[S3音频] I2S 输出已停止（BCLK/LRCK 关闭）");
        }
    }
}

int SmartSpeakerAudioCodec::Write(const int16_t* data, int samples) {
    if (data == nullptr || samples <= 0) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!transport_allowed_.load() || !output_enabled_ || tx_handle_ == nullptr) {
        const int64_t now = esp_timer_get_time() / 1000;
        if (now - last_blocked_log_ms_ > 5000) {
            last_blocked_log_ms_ = now;
            ESP_LOGW(TAG,
                     "[S3音频] 尚未获得 WROOM 音频授权，丢弃 AI 语音 PCM；"
                     "请按 GPIO1 请求切换或在菜单中开启自动请求");
        }
        return 0;
    }

    constexpr int kBytesPerInputSample = 2 * sizeof(int16_t);  // L + R
    tx_buffer_.resize(static_cast<size_t>(samples) * 2);

    // WROOM owns the complete gain, including remote volume and sleep fade.
    // Fail silent if the UART stops updating, even during active TTS.
    const uint32_t age = static_cast<uint32_t>(esp_timer_get_time() / 1000) - gain_at_ms_.load();
    const int64_t volume_factor = age < 1500 ? shared_gain_.load() : 0;

    for (int i = 0; i < samples; ++i) {
        int64_t value = (static_cast<int64_t>(data[i]) * volume_factor + 16384) >> 15;
        if (value > INT16_MAX) {
            value = INT16_MAX;
        } else if (value < INT16_MIN) {
            value = INT16_MIN;
        }
        const int16_t sample = static_cast<int16_t>(value);
        tx_buffer_[2 * i] = sample;
        tx_buffer_[2 * i + 1] = sample;
    }

    size_t written = 0;
    esp_err_t err = i2s_channel_write(tx_handle_, tx_buffer_.data(),
                                      tx_buffer_.size() * sizeof(int16_t), &written, 200);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "[S3音频] I2S 写入失败: %s", esp_err_to_name(err));
        return 0;
    }
    return static_cast<int>(written / kBytesPerInputSample);
}

int SmartSpeakerAudioCodec::Read(int16_t* dest, int samples) {
    if (dest == nullptr || samples <= 0 || rx_handle_ == nullptr) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(rx_mutex_);
    if (!input_enabled_) {
        return 0;
    }

    rx_buffer_.resize(static_cast<size_t>(samples));
    size_t bytes_read = 0;
    esp_err_t err = i2s_channel_read(rx_handle_, rx_buffer_.data(),
                                     rx_buffer_.size() * sizeof(int32_t), &bytes_read, 200);
    if (err != ESP_OK) {
        return 0;
    }

    const int count = static_cast<int>(bytes_read / sizeof(int32_t));
    for (int i = 0; i < count; ++i) {
        /*
         * INMP441 outputs 24-bit two's-complement data, MSB first, left
         * aligned in the 32-bit slot.  With the 32-bit RX data width above,
         * raw = sample24 << 8, so >>16 gives the correct signed 16-bit PCM.
         * Do not use the NoAudioCodec default >>12 here: that keeps a 20-bit
         * value and adds about 24 dB of gain, which makes normal speech clip
         * before AFE.
         */
        int32_t value = rx_buffer_[i] >> AUDIO_I2S_MIC_RAW_SHIFT;
        if (input_gain_ > 0.0f && input_gain_ != 1.0f) {
            value = static_cast<int32_t>(value * input_gain_);
        }
        if (value > INT16_MAX) {
            value = INT16_MAX;
        } else if (value < INT16_MIN) {
            value = INT16_MIN;
        }
        dest[i] = static_cast<int16_t>(value);

#if CONFIG_SMART_SPEAKER_AUDIO_DEBUG_METRICS
        const int32_t magnitude = value < 0 ? -value : value;
        debug_sum_ += value;
        debug_sum_sq_ += static_cast<int64_t>(value) * value;
        if (magnitude > debug_peak_) {
            debug_peak_ = magnitude;
        }
        debug_count_++;
        if (debug_count_ >= static_cast<uint32_t>(input_sample_rate_)) {
            const double mean = static_cast<double>(debug_sum_) / debug_count_;
            const double mean_sq = static_cast<double>(debug_sum_sq_) / debug_count_;
            double variance = mean_sq - mean * mean;
            if (variance < 0.0) {
                variance = 0.0;
            }
            const double rms = std::sqrt(variance);
            const double dbfs = rms > 0.5 ? 20.0 * std::log10(rms / 32768.0) : -120.0;
            ESP_LOGI(TAG, "[S3音频] 麦克风统计：RMS=%.0f 峰值=%" PRId32 " dBFS=%.1f", rms,
                     debug_peak_, dbfs);
            debug_sum_ = 0;
            debug_sum_sq_ = 0;
            debug_peak_ = 0;
            debug_count_ = 0;
        }
#endif
    }
    return count;
}

void SmartSpeakerAudioCodec::EnableInput(bool enable) {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    if (enable == input_enabled_) {
        return;
    }
    if (enable) {
        ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
    } else {
        ESP_ERROR_CHECK(i2s_channel_disable(rx_handle_));
    }
    AudioCodec::EnableInput(enable);
}

void SmartSpeakerAudioCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (enable) {
        if (!transport_allowed_.load()) {
            const int64_t now = esp_timer_get_time() / 1000;
            if (now - last_blocked_log_ms_ > 5000) {
                last_blocked_log_ms_ = now;
                ESP_LOGW(TAG,
                         "[S3音频] AI 请求播放，但 S3 尚未获得 WROOM 音频授权；"
                         "I2S 保持关闭");
            }
            AudioCodec::EnableOutput(false);
            return;
        }
        if (!output_enabled_) {
            ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
            AudioCodec::EnableOutput(true);
        }
    } else {
        if (output_enabled_) {
            ESP_ERROR_CHECK(i2s_channel_disable(tx_handle_));
            AudioCodec::EnableOutput(false);
        }
    }
}
