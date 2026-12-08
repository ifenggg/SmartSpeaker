/**
 * @file wroom_voice.c
 * @brief WROOM 测试语音播放实现（I2S0 std 模式，44.1 kHz/16-bit/立体声）。
 *
 * 关键点：
 *   - PCM 资源由 tools/wav_to_pcm.py 生成，经 main/CMakeLists.txt 的
 *     EMBED_FILES("assets/wroom_test.pcm") 编进固件；MCU 端不做 TTS/解码；
 *   - 写 I2S 放在独立任务里，主状态机不会被 1.7 s 的播放阻塞；
 *   - 每块 2 KB（512 帧，约 11.6 ms），停止请求最迟在下一块开始时生效；
 *   - 通道使能后 auto_clear 会补 0，因此"先给时钟再开 MUX"不会出杂音。
 */
#include "wroom_voice.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/i2s_std.h"
#include "esp_log.h"

#include "hw_test_config.h"

/* EMBED_FILES 生成的符号（文件名去扩展名：assets/wroom_test.pcm -> wroom_test_pcm） */
extern const uint8_t wroom_test_pcm_start[] asm("_binary_wroom_test_pcm_start");
extern const uint8_t wroom_test_pcm_end[]   asm("_binary_wroom_test_pcm_end");

static const char *TAG = "voice";

static i2s_chan_handle_t s_tx = NULL;
static SemaphoreHandle_t s_lock = NULL;
static TaskHandle_t      s_task = NULL;

static bool   s_channel_enabled = false;
static volatile bool s_playing = false;
static size_t s_offset = 0;

size_t wroom_voice_asset_bytes(void)
{
    return (size_t)(wroom_test_pcm_end - wroom_test_pcm_start);
}

bool wroom_voice_is_playing(void)
{
    return s_playing;
}

/* -------------------------------------------------------------------------
 * 播放任务：只有收到通知才进入写循环，写完一块就检查停止标志
 * ---------------------------------------------------------------------- */
static void voice_task(void *arg)
{
    (void)arg;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        for (;;) {
            xSemaphoreTake(s_lock, portMAX_DELAY);

            if (!s_playing) {
                xSemaphoreGive(s_lock);
                break;
            }

            size_t total = wroom_voice_asset_bytes();
            if (s_offset >= total) {
                s_playing = false;
                xSemaphoreGive(s_lock);
                ESP_LOGI(TAG, "测试语音播放结束（%u 字节）", (unsigned)total);
                break;
            }

            size_t remaining = total - s_offset;
            size_t chunk = remaining < VOICE_CHUNK_BYTES ? remaining : VOICE_CHUNK_BYTES;
            size_t written = 0;

            esp_err_t err = i2s_channel_write(s_tx,
                                              wroom_test_pcm_start + s_offset,
                                              chunk, &written,
                                              pdMS_TO_TICKS(VOICE_WRITE_TIMEOUT_MS));
            s_offset += written;
            xSemaphoreGive(s_lock);

            if (err != ESP_OK) {
                ESP_LOGE(TAG, "I2S 写入失败: %s（已写 %u/%u 字节）",
                         esp_err_to_name(err), (unsigned)s_offset, (unsigned)total);
                s_playing = false;
                s_offset = 0;
                break;
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * 通道控制（调用者不能持有 s_lock）
 * ---------------------------------------------------------------------- */
static bool voice_enable_locked(void)
{
    if (s_channel_enabled) {
        return true;
    }
    esp_err_t err = i2s_channel_enable(s_tx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_channel_enable 失败: %s", esp_err_to_name(err));
        return false;
    }
    s_channel_enabled = true;
    ESP_LOGI(TAG, "I2S0 通道已使能（%d Hz / %d-bit / %d ch），当前输出静音",
             VOICE_SAMPLE_RATE_HZ, VOICE_BITS_PER_SAMPLE, VOICE_CHANNELS);
    return true;
}

void wroom_voice_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock != NULL);

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(VOICE_I2S_PORT, I2S_ROLE_MASTER);
    /* 没有数据时自动补 0：MUX 已使能但还没开始播放时，PCM5102 收到的是静音而不是残留数据 */
    chan_cfg.auto_clear = true;

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(VOICE_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = VOICE_I2S_BCK_GPIO,
            .ws = VOICE_I2S_WS_GPIO,
            .dout = VOICE_I2S_DOUT_GPIO,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_tx, NULL));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &std_cfg));

    BaseType_t ok = xTaskCreate(voice_task, "voice", 4096, NULL, 4, &s_task);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建播放任务失败");
        s_task = NULL;
    }

    ESP_LOGI(TAG, "WROOM I2S 初始化: BCK=%d WS=%d DOUT=%d, 资源 %u 字节 (%u.%03u s)",
             (int)VOICE_I2S_BCK_GPIO, (int)VOICE_I2S_WS_GPIO, (int)VOICE_I2S_DOUT_GPIO,
             (unsigned)wroom_voice_asset_bytes(),
             (unsigned)(wroom_voice_asset_bytes() / (VOICE_SAMPLE_RATE_HZ * VOICE_FRAME_BYTES)),
             (unsigned)(((wroom_voice_asset_bytes() * 1000) / (VOICE_SAMPLE_RATE_HZ * VOICE_FRAME_BYTES)) % 1000));
}

bool wroom_voice_arm(void)
{
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_playing = false;
    s_offset = 0;
    ok = voice_enable_locked();
    xSemaphoreGive(s_lock);
    return ok;
}

bool wroom_voice_play(void)
{
    bool ok = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (wroom_voice_asset_bytes() == 0) {
        ESP_LOGE(TAG, "PCM 资源为空，无法播放");
        xSemaphoreGive(s_lock);
        return false;
    }
    if (voice_enable_locked()) {
        s_offset = 0;
        s_playing = true;
        ok = true;
    }
    xSemaphoreGive(s_lock);

    if (ok && s_task != NULL) {
        xTaskNotifyGive(s_task);
        ESP_LOGI(TAG, "开始播放 WROOM 测试语音（%u 字节）", (unsigned)wroom_voice_asset_bytes());
    }
    return ok;
}

void wroom_voice_stop(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);

    bool was_playing = s_playing;
    s_playing = false;
    s_offset = 0;

    if (s_channel_enabled) {
        esp_err_t err = i2s_channel_disable(s_tx);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "i2s_channel_disable 失败: %s", esp_err_to_name(err));
        }
        s_channel_enabled = false;
        ESP_LOGI(TAG, "I2S0 通道已禁用（停止 %s）", was_playing ? "播放并关闭时钟" : "静音输出");
    }

    xSemaphoreGive(s_lock);
}
