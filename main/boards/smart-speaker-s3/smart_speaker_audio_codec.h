#ifndef _SMART_SPEAKER_AUDIO_CODEC_H_
#define _SMART_SPEAKER_AUDIO_CODEC_H_

#include <driver/gpio.h>

#include <atomic>
#include <mutex>
#include <vector>

#include "audio_codec.h"
#include "sdkconfig.h"

/**
 * AudioCodec for the graduation-project dual-MCU speaker board.
 *
 * TX: PCM5102 through SN74LVC157A, 24 kHz / 16-bit / stereo, MSB I2S slots.
 * RX: INMP441, 16 kHz / 32-bit data width in 32-bit slots / mono left.
 *
 * The UART ownership state machine (S3AudioLink) controls the TX transport
 * gate through SetTransportAllowed().  AudioService remains the owner of the
 * decoded PCM and calls Write()/Read() exactly as it does for any other codec.
 */
class SmartSpeakerAudioCodec : public AudioCodec {
public:
    SmartSpeakerAudioCodec(int input_sample_rate, int output_sample_rate, gpio_num_t mic_ws,
                           gpio_num_t mic_bclk, gpio_num_t mic_din, gpio_num_t spk_bclk,
                           gpio_num_t spk_ws, gpio_num_t spk_dout);
    ~SmartSpeakerAudioCodec() override;

    void Start() override;
    void SetOutputVolume(int volume) override;
    void SetSharedGain(int q15);
    void PlayConfirmation();

    /**
     * Allow or block the physical I2S TX path.
     *
     * START:S3 from WROOM calls this with true (clocks/BCLK are enabled even
     * before the first TTS frame arrives, so ACTIVE is truthful).  STOP or
     * OWNER:WROOM calls it with false and the BCLK/WS outputs are disabled.
     */
    void SetTransportAllowed(bool allowed);
    bool TransportAllowed() const { return transport_allowed_.load(); }

protected:
    int Read(int16_t* dest, int samples) override;
    int Write(const int16_t* data, int samples) override;
    void EnableInput(bool enable) override;
    void EnableOutput(bool enable) override;

private:
    std::atomic<int> shared_gain_{0};
    std::atomic<uint32_t> gain_at_ms_{0};
    void CreateTxChannel();
    void CreateRxChannel();

    gpio_num_t mic_ws_;
    gpio_num_t mic_bclk_;
    gpio_num_t mic_din_;
    gpio_num_t spk_bclk_;
    gpio_num_t spk_ws_;
    gpio_num_t spk_dout_;

    std::mutex tx_mutex_;
    std::mutex rx_mutex_;
    std::atomic<bool> transport_allowed_{false};

    std::vector<int16_t> tx_buffer_;
    std::vector<int32_t> rx_buffer_;
    int64_t last_blocked_log_ms_ = 0;

#if CONFIG_SMART_SPEAKER_AUDIO_DEBUG_METRICS
    int64_t debug_sum_ = 0;
    int64_t debug_sum_sq_ = 0;
    int32_t debug_peak_ = 0;
    uint32_t debug_count_ = 0;
#endif
};

#endif  // _SMART_SPEAKER_AUDIO_CODEC_H_
