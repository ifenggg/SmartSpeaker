#include "s3_audio_link.h"

#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "wifi_manager.h"
#include "application.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "config.h"
#include "smart_speaker_audio_codec.h"

static const char* TAG = "S3Link";

namespace {
constexpr uint8_t kCommandRequestOwnership = 1;
/*
 * These are slightly longer than the WROOM timeouts (READY 1000 ms,
 * ACTIVE 2000 ms, ACK 1500 ms).  WROOM should fail and send STOP/OWNER first;
 * S3 then never races into Error at the same instant as a valid retry.
 */
constexpr uint32_t kPrepareTimeoutMs = 2500;
constexpr uint32_t kRequestRetryAtMs[] = {450, 1250};
constexpr uint32_t kStartTimeoutMs = 3000;
constexpr uint32_t kOwnerTimeoutMs = 2500;
constexpr uint32_t kReleaseRetryMs = 2000;
constexpr uint32_t kReleaseOwnerWaitMs = 5000;
constexpr uint8_t kReleaseMaxAttempts = 3;
constexpr uint32_t kStatusLogPeriodMs = 30000;
}  // namespace

S3AudioLink& S3AudioLink::GetInstance() {
    static S3AudioLink instance;
    return instance;
}

bool S3AudioLink::Initialize(SmartSpeakerAudioCodec* codec, const S3AudioLinkConfig& config) {
    if (initialized_.load()) {
        return true;
    }
    if (codec == nullptr) {
        ESP_LOGE(TAG, "[S3通信] 音频编解码器为空，无法初始化 UART 链路");
        return false;
    }

    codec_ = codec;
    config_ = config;
    codec_->SetTransportAllowed(false);

    command_queue_ = xQueueCreate(8, sizeof(uint8_t));
    controls_ = xQueueCreate(1, sizeof(ControlRequest));
    results_ = xQueueCreate(1, sizeof(ControlResult));
    if (!command_queue_ || !controls_ || !results_) {
        ESP_LOGE(TAG, "[S3通信] 创建命令队列失败");
        return false;
    }

    uart_config_t uart_cfg = {
        .baud_rate = config_.baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    /*
     * Match the ESP-IDF 6.1.1 UART echo example order:
     * driver_install -> param_config -> set_pin.  The previous
     * set_pin-before-install order left RX working but TX never reached
     * GPIO9 on this board; keep the final pin mux after driver installation.
     */
    esp_err_t err = uart_driver_install(config_.uart_num, 2048, 2048, 0, nullptr, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[S3通信] UART 驱动安装失败: %s", esp_err_to_name(err));
        return false;
    }
    err = uart_param_config(config_.uart_num, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[S3通信] UART 参数配置失败: %s", esp_err_to_name(err));
        return false;
    }
    err = uart_set_pin(config_.uart_num, config_.tx_gpio, config_.rx_gpio, UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[S3通信] UART 引脚配置失败: %s", esp_err_to_name(err));
        return false;
    }
    uart_flush_input(config_.uart_num);

    initialized_.store(true);
    last_status_log_ms_ = NowMs();
    BaseType_t ok = xTaskCreate(TaskEntry, "s3_audio_link", 4096, this, 6, &task_handle_);
    if (ok != pdPASS) {
        initialized_.store(false);
        ESP_LOGE(TAG, "[S3通信] 创建 UART 协议任务失败");
        return false;
    }

    ESP_LOGI(TAG,
             "[S3通信] UART1 初始化成功：TX=GPIO%d -> WROOM GPIO21，"
             "RX=GPIO%d <- WROOM GPIO13，%d 8N1，等待 WROOM",
             static_cast<int>(config_.tx_gpio), static_cast<int>(config_.rx_gpio),
             config_.baud_rate);
    return true;
}

bool S3AudioLink::RequestOwnership() {
    if (cancelling_.load())
        return false;
    if (!initialized_.load()) {
        ESP_LOGW(TAG, "[S3通信] 链路尚未初始化，忽略音频控制权请求");
        return false;
    }

    const State state = state_.load();
    if (state == State::Releasing || state == State::Stopping || release_requested_.load()) {
        ESP_LOGW(TAG, "[S3通信] 正在释放音频控制权，暂不能发起新的请求");
        return false;
    }
    if (state == State::Active && owner_.load() == Owner::S3) {
        ESP_LOGI(TAG, "[S3通信] S3 已是当前音源，无需重复请求");
        return true;
    }
    if (state == State::Requesting || state == State::Preparing || state == State::Ready) {
        ESP_LOGW(TAG, "[S3通信] 正在切换音频控制权（%s），忽略重复请求", StateName(state));
        return false;
    }
    if (state == State::Active) {
        ESP_LOGW(TAG, "[S3通信] S3 已开始输出但尚未收到 OWNER 确认，暂不重复请求");
        return false;
    }

    uint8_t command = kCommandRequestOwnership;
    return_late_grant_.store(false);
    if (xQueueSend(command_queue_, &command, 0) != pdTRUE) {
        ESP_LOGE(TAG, "[S3通信] 命令队列已满，音频控制权请求被丢弃");
        return false;
    }
    warned_no_owner_ = false;
    return true;
}

void S3AudioLink::OnAudioOutputRequested() {
    if (cancelling_.load())
        return;
#if CONFIG_SMART_SPEAKER_AUTO_REQUEST_AUDIO
    return_late_grant_.store(false);
    audio_requested_.store(true);
#endif

    const State state = state_.load();
    if (state == State::Releasing || state == State::Stopping || release_requested_.load()) {
#if CONFIG_SMART_SPEAKER_AUTO_REQUEST_AUDIO
        request_pending_.store(true);
        ESP_LOGI(TAG, "[S3通信] 释放进行中，记录待处理的音频请求");
#else
        if (!warned_no_owner_) {
            ESP_LOGW(TAG, "[S3通信] 音频释放进行中且自动请求未启用，请按 GPIO1 重新请求音频控制权");
            warned_no_owner_ = true;
        }
#endif
        return;
    }

    if (owner_.load() == Owner::S3) {
        return;
    }
    if (state != State::Idle && state != State::Error) {
        /* A request/handshake is already in progress; do not add noise. */
        return;
    }

#if CONFIG_SMART_SPEAKER_AUTO_REQUEST_AUDIO
    /*
     * The default smart-speaker-s3 build enables automatic ownership requests.
     * Release is handled separately from OnAudioOutputIdle().
     */
    RequestOwnership();
#else
    if (!warned_no_owner_) {
        ESP_LOGW(TAG,
                 "[S3通信] AI 语音准备播放，但 S3 尚未获得音频控制权；"
                 "请按 GPIO1 请求切换，否则 AI 语音不会从 PCM5102 输出");
        warned_no_owner_ = true;
    }
#endif
}

void S3AudioLink::OnAudioOutputIdle() {
    // A failed cloud connection may return to Idle before OWNER:S3 arrives.
    if (audio_requested_.exchange(false)) {
        return_late_grant_.store(true);
    }
    request_pending_.store(false);

    if (owner_.load() != Owner::S3) {
        warned_no_owner_ = false;
        return;
    }

    const State state = state_.load();
    if (state == State::Releasing || state == State::Stopping || release_requested_.load()) {
        return;
    }
    if (state != State::Active) {
        ESP_LOGW(TAG, "[S3通信] AI 已空闲，但音频状态=%s，暂不发送 RELEASE", StateName(state));
        return;
    }

    release_requested_.store(true);
    ESP_LOGI(TAG, "[S3通信] AI 已空闲，准备向 WROOM 发送 RELEASE");
}

bool S3AudioLink::IsTransportAllowed() const {
    return codec_ != nullptr && codec_->TransportAllowed();
}

void S3AudioLink::TaskEntry(void* arg) { static_cast<S3AudioLink*>(arg)->Task(); }

void S3AudioLink::Task() {
    uint8_t uart_buffer[128];
    char line[160];
    size_t line_length = 0;
    bool overflow = false;

    for (;;) {
        const int n =
            uart_read_bytes(config_.uart_num, uart_buffer, sizeof(uart_buffer), pdMS_TO_TICKS(20));
        if (n > 0) {
            for (int i = 0; i < n; ++i) {
                const char c = static_cast<char>(uart_buffer[i]);
                if (c == '\r') {
                    continue;
                }
                if (c == '\n') {
                    if (overflow) {
                        ESP_LOGE(TAG, "[S3通信] 收到超过 %d 字节的协议行，已丢弃",
                                 static_cast<int>(sizeof(line) - 1));
                    } else if (line_length > 0) {
                        line[line_length] = '\0';
                        if (strncmp(line, "GAIN:", 5) != 0)
                            ESP_LOGI(TAG, "[S3通信] 收到 <- %s", line);
                        ProcessLine(line);
                    }
                    line_length = 0;
                    overflow = false;
                } else if (line_length < sizeof(line) - 1) {
                    line[line_length++] = c;
                } else {
                    overflow = true;
                }
            }
        }

        uint8_t command = 0;
        while (xQueueReceive(command_queue_, &command, 0) == pdTRUE) {
            if (command == kCommandRequestOwnership) {
                HandleRequestCommand();
            }
        }

        PollControl();
        PollAiReady();
        HandleReleaseRequest();
        CheckTimeout();
        LogPeriodicStatus();
    }
}

void S3AudioLink::HandleRequestCommand() {
    if (cancelling_.load())
        return;
    const State state = state_.load();
    if (state == State::Active && owner_.load() == Owner::S3) {
        ESP_LOGI(TAG, "[S3通信] S3 已是当前音源，忽略重复请求");
        return;
    }
    if (state != State::Idle && state != State::Error) {
        ESP_LOGW(TAG, "[S3通信] 状态=%s，当前不能发起新的控制权请求", StateName(state));
        return;
    }

    request_seq_counter_++;
    snprintf(request_seq_, sizeof(request_seq_), "%u", static_cast<unsigned>(request_seq_counter_));
    state_.store(State::Requesting);
    request_started_ms_ = NowMs();
    request_retries_ = 0;
    deadline_ms_ = request_started_ms_ + kPrepareTimeoutMs;

    if (!SendLine("REQ:S3,%s", request_seq_)) {
        state_.store(State::Error);
        deadline_ms_ = 0;
        ESP_LOGE(TAG, "[S3通信] 请求发送失败，MUX 保持原状");
        return;
    }
    ESP_LOGI(TAG, "[S3通信] 已向 WROOM 请求音频控制权，序号=%s，等待 PREPARE", request_seq_);
}

void S3AudioLink::HandleReleaseRequest() {
    if (!release_requested_.exchange(false)) {
        return;
    }
    if (owner_.load() != Owner::S3) {
        ESP_LOGI(TAG, "[S3通信] AI 已空闲，但当前音源不是 S3，无需 RELEASE");
        return;
    }
    if (state_.load() != State::Active) {
        ESP_LOGW(TAG, "[S3通信] AI 已空闲，但音频状态=%s，忽略 RELEASE", StateName(state_.load()));
        return;
    }
    if (request_seq_[0] == '\0') {
        ESP_LOGE(TAG, "[S3通信] 无法发送 RELEASE：没有可用的 REQ 序号");
        return;
    }

    state_.store(State::Releasing);
    release_attempts_ = 1;
    deadline_ms_ = NowMs() + kReleaseRetryMs;
    if (!SendLine("RELEASE:S3,%s", request_seq_)) {
        ESP_LOGE(TAG, "[S3通信] RELEASE 发送失败，等待重试");
    }
    ESP_LOGI(TAG, "[S3通信] 已发送 RELEASE:S3,%s，等待 WROOM 的 STOP/OWNER 流程", request_seq_);
}

void S3AudioLink::MaybeRequestPendingOwnership() {
    if (!request_pending_.exchange(false)) {
        return;
    }
    if (!audio_requested_.load()) {
        ESP_LOGI(TAG, "[S3通信] 释放完成时 AI 已不再请求音频，丢弃挂起的 REQUEST");
        return;
    }
    ESP_LOGI(TAG, "[S3通信] 释放完成，重新发送挂起的 REQ:S3");
    RequestOwnership();
}

bool S3AudioLink::ExecuteControl(VoiceControl command, int& applied_volume) {
    applied_volume = -1;
    if (!initialized_.load())
        return false;
    if (++control_counter_ == 0)
        ++control_counter_;
    ControlRequest request{command, control_counter_, NowMs()};
    if (xQueueSend(controls_, &request, 0) != pdTRUE)
        return false;
    ControlResult reply{};
    while (NowMs() - request.started < 2600) {
        if (xQueueReceive(results_, &reply, pdMS_TO_TICKS(100)) == pdTRUE &&
            reply.seq == request.seq) {
            applied_volume = reply.applied_volume;
            return reply.ok;
        }
    }
    return false;
}

void S3AudioLink::PollAiReady() {
    if (ai_ready_done_ || !ai_ready_requested_) {
        return;
    }
    const uint32_t now = NowMs();
    if (ai_ready_attempts_ && now - ai_ready_sent_ms_ < 500) {
        return;
    }
    if (ai_ready_attempts_ >= 3) {
        ai_ready_done_ = true;
        ESP_LOGW(TAG, "AI_READY ACK timeout seq=%lu", static_cast<unsigned long>(ai_ready_seq_));
        return;
    }
    auto& wifi = WifiManager::GetInstance();
    if (!wifi.IsConnected() || wifi.IsConfigMode() ||
        Application::GetInstance().GetDeviceState() == kDeviceStateWifiConfiguring) {
        ai_ready_done_ = true;
        ESP_LOGW(TAG, "AI_READY cancelled: disconnected or configuring");
        return;
    }
    if (!ai_ready_attempts_) {
        ai_ready_seq_ = esp_random();
        if (!ai_ready_seq_) {
            ai_ready_seq_ = 1;
        }
    }
    ++ai_ready_attempts_;
    ai_ready_sent_ms_ = now;
    SendLine("EVENT:AI_READY,%lu", static_cast<unsigned long>(ai_ready_seq_));
}

bool S3AudioLink::ProcessAiReadyAck(const char* line) {
    constexpr char prefix[] = "EVENT_ACK:AI_READY,";
    if (strncmp(line, prefix, sizeof(prefix) - 1) != 0) {
        return false;
    }
    char expected[11];
    snprintf(expected, sizeof(expected), "%lu", static_cast<unsigned long>(ai_ready_seq_));
    if (!ai_ready_done_ && ai_ready_attempts_ && strcmp(line + sizeof(prefix) - 1, expected) == 0) {
        ai_ready_done_ = true;
        ESP_LOGI(TAG, "AI_READY ACK seq=%s", expected);
    }
    return true;
}

void S3AudioLink::PollControl() {
    auto& r = pending_control_;
    if (!r.seq && xQueueReceive(controls_, &r, 0) == pdTRUE) {
        const auto& c = r.command;
        if (NowMs() - r.started < 2000 && GetOwner() == Owner::S3 && GetState() == State::Active &&
            (c.percent < 0 ? SendLine("CTRL:%s,%lu", c.name, (unsigned long)r.seq)
                           : SendLine("CTRL:%s,%lu,%d", c.name, (unsigned long)r.seq, c.percent))) {
            return;
        }
    } else if (!r.seq || NowMs() - r.started < 2000) {
        return;
    }
    // Never replay a relative change or track skip after an ambiguous timeout.
    ESP_LOGW(TAG, "CTRL failed or timed out: %s", r.command.name);
    ControlResult result{r.seq, false};
    r = {};
    xQueueOverwrite(results_, &result);
}

bool S3AudioLink::ProcessControlReply(const char* line) {
    const bool ok = strncmp(line, "CTRL_ACK:", 9) == 0;
    if (!ok && strncmp(line, "CTRL_ERR:", 9) != 0)
        return false;
    auto& r = pending_control_;
    if (!r.seq)
        return true;
    int applied_volume = -1;
    if (!MatchesControlReply(line, r.command.name, r.seq, &applied_volume)) {
        ESP_LOGW(TAG, "Ignoring mismatched CTRL reply: %s", line);
        return true;
    }
    ESP_LOGI(TAG, "RX %s", line);
    ControlResult result{r.seq, ok, applied_volume};
    r = {};
    xQueueOverwrite(results_, &result);
    return true;
}

void S3AudioLink::ProcessLine(char* line) {
    size_t length = 0;
    if (!TrimLine(line, &length)) {
        return;
    }
    if (ProcessAiReadyAck(line) || ProcessControlReply(line))
        return;
    if (line[0] == '#') {
        ESP_LOGI(TAG, "[S3通信] 忽略注释行: %s", line);
        return;
    }

    char seq[32];
    if (strncmp(line, "GAIN:", 5) == 0) {
        const char* digits = line + 5;
        if (!*digits || strlen(digits) > 5 || strspn(digits, "0123456789") != strlen(digits))
            return;
        const int gain = atoi(digits);
        if (gain <= 32768)
            codec_->SetSharedGain(gain);
    } else if (strncmp(line, "SLEEP:S3,", 9) == 0) {
        if (!ParseSeqToken(line + 9, seq, sizeof(seq)))
            return;
        cancelling_.store(true);
        codec_->SetTransportAllowed(false);
        audio_requested_.store(false);
        request_pending_.store(false);
        return_late_grant_.store(false);
        xQueueReset(command_queue_);
        HandleStop(seq);
        Application::GetInstance().Schedule([this] {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateSpeaking)
                app.AbortSpeaking(kAbortReasonNone);
            app.GetAudioService().ResetDecoder();
            app.FinishVoiceControl();
            cancelling_.store(false);
        });
    } else if (strncmp(line, "PREPARE:S3,", 11) == 0) {
        if (ParseSeqToken(line + 11, seq, sizeof(seq))) {
            HandlePrepare(seq);
        } else {
            ESP_LOGE(TAG, "[S3通信] PREPARE 序号非法: %s", line);
        }
    } else if (strncmp(line, "START:S3,", 9) == 0) {
        if (ParseSeqToken(line + 9, seq, sizeof(seq))) {
            HandleStart(seq);
        } else {
            ESP_LOGE(TAG, "[S3通信] START 序号非法: %s", line);
        }
    } else if (strncmp(line, "STOP:S3,", 8) == 0) {
        if (ParseSeqToken(line + 8, seq, sizeof(seq))) {
            HandleStop(seq);
        } else {
            ESP_LOGE(TAG, "[S3通信] STOP 序号非法: %s", line);
        }
    } else if (strncmp(line, "OWNER:WROOM,", 12) == 0) {
        if (ParseSeqToken(line + 12, seq, sizeof(seq))) {
            HandleOwnerWroom(seq);
        } else {
            ESP_LOGE(TAG, "[S3通信] OWNER:WROOM 序号非法: %s", line);
        }
    } else if (strncmp(line, "OWNER:S3,", 9) == 0) {
        if (ParseSeqToken(line + 9, seq, sizeof(seq))) {
            HandleOwnerS3(seq);
        } else {
            ESP_LOGE(TAG, "[S3通信] OWNER:S3 序号非法: %s", line);
        }
    } else {
        ESP_LOGW(TAG, "[S3通信] 未知协议行（已忽略）: %s", line);
    }
}

void S3AudioLink::HandlePrepare(const char* seq) {
    if (!SeqMatches(seq)) {
        ESP_LOGW(TAG, "[S3通信] PREPARE 序号不匹配（当前=%s，收到=%s），忽略", request_seq_, seq);
        return;
    }
    const auto state = state_.load();
    if (state != State::Requesting && state != State::Ready) {
        ESP_LOGW(TAG, "[S3通信] 忽略过期 PREPARE，状态=%s", StateName(state));
        return;
    }
    if (state == State::Ready) {
        SendLine("READY:S3,%s", seq);
        return;
    }
    ESP_LOGI(TAG, "[link] PREPARE seq=%s after %lu ms, retries=%u", seq,
             static_cast<unsigned long>(NowMs() - request_started_ms_), unsigned(request_retries_));

    /* Re-handshake must not leave the old TX running. */
    codec_->SetTransportAllowed(false);
    state_.store(State::Preparing);
    if (!SendLine("READY:S3,%s", seq)) {
        state_.store(State::Error);
        deadline_ms_ = 0;
        return;
    }
    state_.store(State::Ready);
    deadline_ms_ = NowMs() + kStartTimeoutMs;
    ESP_LOGI(TAG, "[S3通信] WROOM 要求准备音频，S3 已回复 READY（I2S 时钟仍关闭）");
}

void S3AudioLink::HandleStart(const char* seq) {
    if (!SeqMatches(seq)) {
        ESP_LOGW(TAG, "[S3通信] START 序号不匹配（当前=%s，收到=%s），忽略", request_seq_, seq);
        return;
    }

    const State state = state_.load();
    if (state == State::Active) {
        /* WROOM did not receive our ACTIVE; repeat it without restarting audio. */
        SendLine("ACTIVE:S3,%s", seq);
        return;
    }
    if (state != State::Ready) {
        ESP_LOGW(TAG, "[S3通信] 状态=%s，START 尚未满足 PREPARE/READY 条件，忽略",
                 StateName(state));
        return;
    }

    codec_->SetTransportAllowed(true);
    vTaskDelay(pdMS_TO_TICKS(10));
    state_.store(State::Active);
    deadline_ms_ = NowMs() + kOwnerTimeoutMs;
    if (!SendLine("ACTIVE:S3,%s", seq)) {
        ESP_LOGE(TAG, "[S3通信] ACTIVE 发送失败；WROOM 不会使能 MUX");
    }
    ESP_LOGI(TAG, "[S3通信] WROOM 已允许 S3 接管音频，S3 开始输出，等待 OWNER:S3");
}

void S3AudioLink::HandleStop(const char* seq) {
    codec_->SetTransportAllowed(false);
    release_requested_.store(false);
    release_attempts_ = 0;

    /* Always echo STOP's own sequence; this also covers WROOM retries. */
    if (!SendLine("STOPPED:S3,%s", seq)) {
        ESP_LOGE(TAG, "[S3通信] STOPPED 发送失败");
    }
    state_.store(State::Stopping);
    deadline_ms_ = NowMs() + kReleaseOwnerWaitMs;
    ESP_LOGI(TAG, "[S3通信] 收到 WROOM STOP，S3 已停止音频输出，等待 OWNER:WROOM");
}

void S3AudioLink::HandleOwnerWroom(const char* seq) {
    codec_->SetTransportAllowed(false);

    if (state_.load() == State::Requesting) {
        /*
         * WROOM's boot-time OWNER:WROOM can cross our REQ:S3.  WROOM will
         * abandon that boot handshake when it sees REQ, so acknowledge this
         * OWNER but keep the outstanding request and its timeout alive.
         */
        owner_.store(Owner::Wroom);
        if (!SendLine("ACK_OWNER:WROOM,%s", seq)) {
            ESP_LOGE(TAG, "[S3通信] ACK_OWNER:WROOM 发送失败");
        }
        ESP_LOGI(TAG, "[S3通信] 启动阶段收到 OWNER:WROOM，保持请求中并继续等待 PREPARE");
        return;
    }

    owner_.store(Owner::Wroom);
    state_.store(State::Idle);
    deadline_ms_ = 0;
    release_attempts_ = 0;
    release_requested_.store(false);
    request_seq_[0] = '\0';

    if (!SendLine("ACK_OWNER:WROOM,%s", seq)) {
        ESP_LOGE(TAG, "[S3通信] ACK_OWNER:WROOM 发送失败");
    }
    ESP_LOGI(TAG, "[S3通信] 音频控制权已交回 WROOM");

    MaybeRequestPendingOwnership();
}

void S3AudioLink::HandleOwnerS3(const char* seq) {
    if (!SeqMatches(seq) || (state_.load() != State::Active && state_.load() != State::Releasing)) {
        ESP_LOGW(TAG, "[link] ignoring stale OWNER:S3 seq=%s, state=%s", seq,
                 StateName(state_.load()));
        return;
    }
    owner_.store(Owner::S3);
    if (!SendLine("ACK_OWNER:S3,%s", seq)) {
        ESP_LOGE(TAG, "[S3通信] ACK_OWNER:S3 发送失败");
    }
    ESP_LOGI(TAG, "[S3通信] WROOM 确认 S3 为当前音源");

    if (state_.load() == State::Active) {
        deadline_ms_ = 0;
        if (return_late_grant_.exchange(false) && !audio_requested_.load()) {
            release_requested_.store(true);
        } else if (config_.on_output_ready) {
            config_.on_output_ready();
        }
    }
}

void S3AudioLink::CheckTimeout() {
    if (deadline_ms_ == 0) {
        return;
    }
    const auto now = NowMs();
    if (static_cast<int32_t>(now - deadline_ms_) < 0) {
        // A reset can leave a partial UART line or a busy peer. Never retry
        // after PREPARE, after cancellation, or with a new session number.
        if (state_.load() == State::Requesting && !return_late_grant_.load() &&
            request_retries_ < sizeof(kRequestRetryAtMs) / sizeof(kRequestRetryAtMs[0]) &&
            now - request_started_ms_ >= kRequestRetryAtMs[request_retries_]) {
            ++request_retries_;
            ESP_LOGW(TAG, "[link] retry REQ seq=%s attempt=%u", request_seq_,
                     unsigned(request_retries_ + 1));
            SendLine("REQ:S3,%s", request_seq_);
        }
        return;
    }

    const State state = state_.load();
    deadline_ms_ = 0;
    switch (state) {
        case State::Requesting:
            ESP_LOGE(TAG, "[S3通信] 等待 WROOM PREPARE 超时 seq=%s retries=%u，S3 TX 仍关闭",
                     request_seq_, unsigned(request_retries_));
            owner_.store(Owner::Unknown);
            state_.store(State::Error);
            break;
        case State::Ready:
            ESP_LOGE(TAG, "[S3通信] 等待 WROOM START 超时，S3 保持静音");
            codec_->SetTransportAllowed(false);
            state_.store(State::Error);
            break;
        case State::Active:
            ESP_LOGW(TAG, "[S3通信] 已 ACTIVE 但等待 OWNER 超时，S3 停止输出");
            codec_->SetTransportAllowed(false);
            owner_.store(Owner::Unknown);
            state_.store(State::Error);
            break;
        case State::Releasing:
            if (release_attempts_ < kReleaseMaxAttempts) {
                release_attempts_++;
                deadline_ms_ = NowMs() + kReleaseRetryMs;
                ESP_LOGW(TAG, "[S3通信] 等待 WROOM STOP/OWNER 超时，重发 RELEASE（第 %u/%u 次）",
                         static_cast<unsigned>(release_attempts_),
                         static_cast<unsigned>(kReleaseMaxAttempts));
                if (!SendLine("RELEASE:S3,%s", request_seq_)) {
                    ESP_LOGE(TAG, "[S3通信] RELEASE 重发失败，等待下次重试");
                }
            } else {
                ESP_LOGE(TAG,
                         "[S3通信] RELEASE 重试耗尽，WROOM 未确认归还；S3 停止输出并重新允许请求");
                codec_->SetTransportAllowed(false);
                owner_.store(Owner::Unknown);
                state_.store(State::Error);
                release_attempts_ = 0;
                request_seq_[0] = '\0';
                MaybeRequestPendingOwnership();
            }
            break;
        case State::Stopping:
            ESP_LOGW(TAG, "[S3通信] 收到 STOP 后等待 OWNER:WROOM 超时，按已归还 WROOM 收尾");
            codec_->SetTransportAllowed(false);
            owner_.store(Owner::Wroom);
            state_.store(State::Idle);
            release_attempts_ = 0;
            request_seq_[0] = '\0';
            MaybeRequestPendingOwnership();
            break;
        default:
            break;
    }
}

void S3AudioLink::LogPeriodicStatus() {
    const uint32_t now = NowMs();
    if (now - last_status_log_ms_ < kStatusLogPeriodMs) {
        return;
    }
    last_status_log_ms_ = now;
    ESP_LOGI(TAG, "[S3通信] 周期状态：状态=%s，当前音源=%s，TX授权=%s", StateName(state_.load()),
             OwnerName(owner_.load()), IsTransportAllowed() ? "是" : "否");
}

bool S3AudioLink::SendLine(const char* fmt, ...) {
    char body[160];
    char frame[162];

    va_list ap;
    va_start(ap, fmt);
    const int length = vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    if (length <= 0 || length >= static_cast<int>(sizeof(body))) {
        ESP_LOGE(TAG, "[S3通信] 协议行过长或格式错误 (len=%d)", length);
        return false;
    }

    // WROOM discards invalid RX data through LF. Terminate any partial
    // reset-time line before REQ; an empty line is ignored by the peer.
    const size_t prefix = strncmp(body, "REQ:S3,", 7) == 0 ? 1 : 0;
    frame[0] = '\n';
    memcpy(frame + prefix, body, static_cast<size_t>(length));
    frame[prefix + length] = '\n';
    const size_t frame_length = prefix + static_cast<size_t>(length) + 1;
    const int written = uart_write_bytes(config_.uart_num, frame, frame_length);
    if (written != static_cast<int>(frame_length)) {
        ESP_LOGE(TAG, "[S3通信] UART 写入不完整: %d/%u", written,
                 static_cast<unsigned>(frame_length));
        return false;
    }

    ESP_LOGI(TAG, "[S3通信] 发送 -> %s", body);
    return true;
}

bool S3AudioLink::ParseSeqToken(const char* text, char* out, size_t out_size) const {
    if (text == nullptr || *text == '\0') {
        return false;
    }
    const size_t length = strlen(text);
    if (length == 0 || length >= out_size || length >= 32) {
        return false;
    }
    for (size_t i = 0; i < length; ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (!isalnum(c) && c != '_' && c != '-') {
            return false;
        }
    }
    memcpy(out, text, length + 1);
    return true;
}

bool S3AudioLink::SeqMatches(const char* seq) const {
    return request_seq_[0] != '\0' && strcmp(seq, request_seq_) == 0;
}

bool S3AudioLink::TrimLine(char* line, size_t* out_len) {
    size_t length = strlen(line);
    while (length > 0 && isspace(static_cast<unsigned char>(line[length - 1]))) {
        line[--length] = '\0';
    }
    size_t start = 0;
    while (line[start] != '\0' && isspace(static_cast<unsigned char>(line[start]))) {
        start++;
    }
    if (start > 0) {
        memmove(line, line + start, strlen(line + start) + 1);
    }
    length = strlen(line);
    if (out_len != nullptr) {
        *out_len = length;
    }
    return length > 0;
}

uint32_t S3AudioLink::NowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

const char* S3AudioLink::StateName(State state) {
    switch (state) {
        case State::Idle:
            return "空闲";
        case State::Requesting:
            return "请求中";
        case State::Preparing:
            return "准备中";
        case State::Ready:
            return "已准备";
        case State::Active:
            return "已激活";
        case State::Releasing:
            return "释放中";
        case State::Stopping:
            return "停止中";
        case State::Error:
            return "错误";
        default:
            return "未知";
    }
}

const char* S3AudioLink::OwnerName(Owner owner) {
    switch (owner) {
        case Owner::Wroom:
            return "WROOM";
        case Owner::S3:
            return "S3";
        default:
            return "未知";
    }
}
