#ifndef _S3_AUDIO_LINK_H_
#define _S3_AUDIO_LINK_H_

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "voice_control.h"

class SmartSpeakerAudioCodec;

struct S3AudioLinkConfig {
    uart_port_t uart_num = UART_NUM_1;
    gpio_num_t tx_gpio = GPIO_NUM_9;
    gpio_num_t rx_gpio = GPIO_NUM_10;
    int baud_rate = 115200;
    void (*on_output_ready)() = nullptr;
};

/**
 * S3 side of the dual-MCU audio-ownership protocol.
 *
 * This module is the only owner of UART1 and the only place that changes the
 * I2S TX transport gate.  It never touches MUX_CON/MUX_OE_N or PAM8403: the
 * WROOM remains the only controller of those signals.
 *
 * Actual WROOM implementation (main/audio_source.c + main/s3_link.c):
 *   S3  -> WROOM : REQ:S3,<seq> / RELEASE:S3,<seq>
 *   WROOM -> S3  : PREPARE:S3,<seq> / START:S3,<seq> / STOP:S3,<seq>
 *   S3  -> WROOM : READY:S3,<seq> / ACTIVE:S3,<seq> / STOPPED:S3,<seq>
 *   WROOM -> S3  : OWNER:WROOM,<seq> / OWNER:S3,<seq>
 *   S3  -> WROOM : ACK_OWNER:WROOM,<seq> / ACK_OWNER:S3,<seq>
 *
 * When AI returns to Idle, OnAudioOutputIdle() queues RELEASE:S3 using the
 * last REQ sequence.  WROOM runs its normal STOP -> STOPPED -> OWNER:WROOM
 * path; S3 only observes and ACKs.  Release retries are bounded, and a new
 * OnAudioOutputRequested() during release is remembered for after ownership
 * has returned to WROOM.
 */
class S3AudioLink {
public:
    enum class State : uint8_t {
        Idle = 0,
        Requesting,
        Preparing,
        Ready,
        Active,
        Releasing,
        Stopping,
        Error,
    };

    enum class Owner : uint8_t {
        Unknown = 0,
        Wroom,
        S3,
    };

    static S3AudioLink& GetInstance();

    bool Initialize(SmartSpeakerAudioCodec* codec, const S3AudioLinkConfig& config);

    /** Queue an asynchronous REQ:S3.  Returns false when a switch is busy. */
    bool RequestOwnership();
    // Only the board control worker waits for a reply, never the UART or AI task.
    bool ExecuteControl(VoiceControl command, int& applied_volume);

    /** Hooks called by the board from Application state changes. */
    void NotifyAiReady() { ai_ready_requested_ = true; }
    void OnAudioOutputRequested();
    void OnAudioOutputIdle();

    State GetState() const { return state_.load(); }
    Owner GetOwner() const { return owner_.load(); }
    bool IsTransportAllowed() const;

private:
    S3AudioLink() = default;
    S3AudioLink(const S3AudioLink&) = delete;
    S3AudioLink& operator=(const S3AudioLink&) = delete;

    static void TaskEntry(void* arg);
    void Task();

    void HandleRequestCommand();
    void HandleReleaseRequest();
    void MaybeRequestPendingOwnership();
    void ProcessLine(char* line);
    void PollAiReady();
    bool ProcessAiReadyAck(const char* line);
    void PollControl();
    bool ProcessControlReply(const char* line);
    void HandlePrepare(const char* seq);
    void HandleStart(const char* seq);
    void HandleStop(const char* seq);
    void HandleOwnerWroom(const char* seq);
    void HandleOwnerS3(const char* seq);
    void CheckTimeout();
    void LogPeriodicStatus();

    bool SendLine(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    bool ParseSeqToken(const char* text, char* out, size_t out_size) const;
    bool SeqMatches(const char* seq) const;
    static bool TrimLine(char* line, size_t* out_len);
    static uint32_t NowMs();
    static const char* StateName(State state);
    static const char* OwnerName(Owner owner);

    SmartSpeakerAudioCodec* codec_ = nullptr;
    S3AudioLinkConfig config_;
    QueueHandle_t command_queue_ = nullptr;
    struct ControlRequest {
        VoiceControl command;
        uint32_t seq;
        uint32_t started;
    };
    struct ControlResult {
        uint32_t seq;
        bool ok;
        int applied_volume = -1;
    };
    QueueHandle_t controls_ = nullptr;
    QueueHandle_t results_ = nullptr;
    uint32_t control_counter_ = 0;
    ControlRequest pending_control_{};
    TaskHandle_t task_handle_ = nullptr;
    // Only the one-way startup latch crosses tasks. UART owns the transaction.
    std::atomic<bool> ai_ready_requested_{false};
    bool ai_ready_done_ = false;
    uint8_t ai_ready_attempts_ = 0;
    uint32_t ai_ready_seq_ = 0;
    uint32_t ai_ready_sent_ms_ = 0;

    std::atomic<bool> initialized_{false};

    std::atomic<State> state_{State::Idle};
    std::atomic<Owner> owner_{Owner::Unknown};

    uint32_t request_seq_counter_ = 0;
    uint32_t request_started_ms_ = 0;
    uint8_t request_retries_ = 0;
    char request_seq_[32] = {0};
    uint32_t deadline_ms_ = 0;
    uint32_t last_status_log_ms_ = 0;
    uint8_t release_attempts_ = 0;
    bool warned_no_owner_ = false;
    std::atomic<bool> release_requested_{false};
    std::atomic<bool> request_pending_{false};
    std::atomic<bool> cancelling_{false};
    std::atomic<bool> audio_requested_{false};
    std::atomic<bool> return_late_grant_{false};
};

#endif  // _S3_AUDIO_LINK_H_
