#include "wifi_board.h"

#include "application.h"
#include "button.h"
#include "config.h"
#include "s3_audio_link.h"
#include "smart_speaker_audio_codec.h"
#include "smart_speaker_audio_test.h"
#include "voice_control.h"

#include <algorithm>
#include <string_view>

#include <ssid_manager.h>

#include <esp_log.h>

#define TAG "SmartSpeakerS3"

namespace {
/*
 * Development-only bootstrap WiFi.  It is seeded only when NVS has no saved
 * SSID, so a normal config/flash that preserves NVS is not affected.  Remove
 * these credentials before a production release.
 */
constexpr const char* kDefaultWifiSsid = "Ifen";
constexpr const char* kDefaultWifiPassword = "qpqpqpqp";
}  // namespace

/**
 * Graduation-project dual-MCU speaker, ESP32-S3 side.
 *
 * The S3 has no display, no LED and no battery monitor of its own.  It owns
 * Wi-Fi, the XiaoZhi AI stack, the INMP441 microphone and the PCM5102 I2S
 * output.  The WROOM owns Bluetooth, LCD, LED, battery, power, MUX and the
 * PAM8403.  All S3/WROOM coordination goes through S3AudioLink on UART1.
 */
class SmartSpeakerS3Board : public WifiBoard {
public:
    SmartSpeakerS3Board()
        : codec_(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE, AUDIO_I2S_MIC_GPIO_WS,
                 AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_DIN, AUDIO_I2S_SPK_GPIO_BCLK,
                 AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT),
          boot_button_(BOOT_BUTTON_GPIO, false),
          source_button_(SOURCE_BUTTON_GPIO, false) {
        EnsureDefaultWifi();
        S3AudioLinkConfig link_config;
        link_config.uart_num = S3_LINK_UART;
        link_config.tx_gpio = S3_LINK_TX_GPIO;
        link_config.rx_gpio = S3_LINK_RX_GPIO;
        link_config.baud_rate = S3_LINK_BAUD_RATE;

        if (!S3AudioLink::GetInstance().Initialize(&codec_, link_config)) {
            ESP_LOGE(TAG, "[S3应用] UART1 双主控链路初始化失败，AI 音频不会自动切换");
        }

        InitializeButtons();
        ESP_LOGI(TAG, "[S3应用] 毕设音箱 S3 板初始化完成：AI 主控 + PCM5102 + INMP441");
        ESP_LOGI(TAG, "[S3应用] MUX/功放由 WROOM 唯一控制，S3 不操作 MUX_CON/MUX_OE_N");
        StartSmartSpeakerAudioTest(&codec_);
    }

    AudioCodec* GetAudioCodec() override { return &codec_; }

    void OnAudioOutputRequested() override { S3AudioLink::GetInstance().OnAudioOutputRequested(); }

    void OnAudioOutputIdle() override { S3AudioLink::GetInstance().OnAudioOutputIdle(); }

    std::function<void()> MatchVoiceControl(const std::string& text,
                                            const std::string& raw) override {
        if (raw.find('?') != std::string::npos || raw.find("？") != std::string::npos)
            return {};
        auto command = ParseVoiceControl(text);
        if (!command.name)
            return {};
        if (command.percent >= 0) {
            // A sign or a decimal separator would otherwise disappear during normalization.
            if (raw.find('-') != std::string::npos || raw.find("负") != std::string::npos)
                return {};
            for (size_t i = 1; i + 1 < raw.size(); ++i) {
                if (raw[i] == '.' && raw[i + 1] >= '0' && raw[i + 1] <= '9')
                    return {};
            }
        }
        return [this, command] {
            control_ = command;
            if (xTaskCreate(ControlTask, "speaker_ctrl", 6144, this, 4, nullptr) != pdPASS) {
                ESP_LOGE(TAG, "Cannot start control task");
                Application::GetInstance().FinishVoiceControl();
            }
        };
    }

private:
    VoiceControl control_{};

    static void ControlTask(void* ctx) {
        static_cast<SmartSpeakerS3Board*>(ctx)->RunControl();
        vTaskDelete(nullptr);
    }

    void RunControl() {
        auto& link = S3AudioLink::GetInstance();
        // A short utterance may arrive before the initial OWNER handshake finishes.
        for (int i = 0; i < 100 && link.GetOwner() != S3AudioLink::Owner::S3; ++i)
            vTaskDelay(pdMS_TO_TICKS(20));
        const auto command = control_;
        const std::string_view name(command.name);
        int target = -1;
        if (link.ExecuteControl(command)) {
            const int current = codec_.output_volume();
            if (name == "VOL_SET")
                target = command.percent;
            if (name == "VOL_UP")
                target = std::min(100, current + 10);
            if (name == "VOL_DOWN")
                target = std::max(0, current - 10);
            // Confirm at the old level before muting, or at the new level when unmuting.
            if (target > 0)
                codec_.SetOutputVolume(target);
            if (link.GetOwner() == S3AudioLink::Owner::S3)
                codec_.PlayConfirmation();
        } else {
            ESP_LOGW(TAG, "Control not acknowledged: %s", command.name);
        }
        Application::GetInstance().Schedule([this, target] {
            if (target == 0)
                codec_.SetOutputVolume(0);
            Application::GetInstance().FinishVoiceControl();
        });
    }

    void EnsureDefaultWifi() {
        auto& ssid_manager = SsidManager::GetInstance();
        if (!ssid_manager.GetSsidList().empty()) {
            return;
        }
        ESP_LOGI(TAG, "[S3应用] 未保存 WiFi，写入开发默认 WiFi: %s", kDefaultWifiSsid);
        ssid_manager.AddSsid(kDefaultWifiSsid, kDefaultWifiPassword);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        source_button_.OnClick([]() {
            ESP_LOGI(TAG, "[S3应用] GPIO1 音源按键按下，请求 WROOM 将音频切换到 S3");
            S3AudioLink::GetInstance().RequestOwnership();
        });
    }

    SmartSpeakerAudioCodec codec_;
    Button boot_button_;
    Button source_button_;
};

DECLARE_BOARD(SmartSpeakerS3Board);
