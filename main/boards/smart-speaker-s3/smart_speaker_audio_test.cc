#include "smart_speaker_audio_test.h"

#include <cstdint>
#include <vector>

#include "application.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "s3_audio_link.h"
#include "sdkconfig.h"
#include "smart_speaker_audio_codec.h"

#if CONFIG_SMART_SPEAKER_AUDIO_TEST
static const char* TAG = "S3AudioTest";
#endif

#if CONFIG_SMART_SPEAKER_AUDIO_TEST

extern const uint8_t s3_test_24k_pcm_start[] asm("_binary_s3_test_24k_pcm_start");
extern const uint8_t s3_test_24k_pcm_end[] asm("_binary_s3_test_24k_pcm_end");

namespace {
constexpr uint32_t kSampleRate = 24000;
constexpr size_t kChunkSamples = 480; /* 20 ms at 24 kHz */
}  // namespace

static void TestTask(void* arg) {
    auto* codec = static_cast<SmartSpeakerAudioCodec*>(arg);
    auto& link = S3AudioLink::GetInstance();

    bool allowed = false;
    for (int attempt = 0; attempt < 3 && !allowed; ++attempt) {
        if (!link.RequestOwnership()) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        for (int i = 0; i < 100; ++i) {
            if (link.IsTransportAllowed()) {
                allowed = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (!allowed) {
            ESP_LOGW(TAG, "[S3音频] 调试测试语音等待 WROOM 授权超时（第 %d 次）", attempt + 1);
        }
    }

    if (!allowed) {
        ESP_LOGE(TAG, "[S3音频] 调试测试语音无法播放：WROOM 未授权或未连接");
        vTaskDelete(nullptr);
        return;
    }

    /* Wait for the AI stack to finish activation/network startup. */
    for (int i = 0; i < 600; ++i) {
        if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
        ESP_LOGW(TAG, "[S3音频] AI 未进入空闲状态，跳过调试测试语音，避免与 TTS 冲突");
        vTaskDelete(nullptr);
        return;
    }

    const size_t total_samples =
        static_cast<size_t>(s3_test_24k_pcm_end - s3_test_24k_pcm_start) / sizeof(int16_t);
    const auto* pcm = reinterpret_cast<const int16_t*>(s3_test_24k_pcm_start);
    std::vector<int16_t> chunk;
    chunk.reserve(kChunkSamples);

    ESP_LOGI(TAG, "[S3音频] 开始播放调试测试语音：%u 采样 / %.2f 秒",
             static_cast<unsigned>(total_samples),
             static_cast<double>(total_samples) / kSampleRate);

    for (size_t offset = 0; offset < total_samples; offset += kChunkSamples) {
        if (!link.IsTransportAllowed()) {
            ESP_LOGW(TAG, "[S3音频] WROOM 已收回音频授权，停止调试测试语音");
            break;
        }
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
            ESP_LOGW(TAG, "[S3音频] AI 开始工作，停止调试测试语音");
            break;
        }

        const size_t count =
            (total_samples - offset) < kChunkSamples ? (total_samples - offset) : kChunkSamples;
        chunk.assign(pcm + offset, pcm + offset + count);
        codec->OutputData(chunk);
    }

    ESP_LOGI(TAG, "[S3音频] 调试测试语音播放结束");
    vTaskDelete(nullptr);
}

#endif  // CONFIG_SMART_SPEAKER_AUDIO_TEST

void StartSmartSpeakerAudioTest(SmartSpeakerAudioCodec* codec) {
#if CONFIG_SMART_SPEAKER_AUDIO_TEST
    if (codec == nullptr) {
        return;
    }
    BaseType_t ok = xTaskCreate(TestTask, "s3_audio_test", 4096, codec, 3, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "[S3音频] 创建调试测试语音任务失败");
    }
#else
    (void)codec;
#endif
}
