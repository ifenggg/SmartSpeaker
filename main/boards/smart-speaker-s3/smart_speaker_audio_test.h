#ifndef _SMART_SPEAKER_AUDIO_TEST_H_
#define _SMART_SPEAKER_AUDIO_TEST_H_

class SmartSpeakerAudioCodec;

/**
 * Optional hardware bring-up player for docs/s3_test.wav.
 *
 * Compiled only when CONFIG_SMART_SPEAKER_AUDIO_TEST is enabled.  It requests
 * audio ownership once, waits for WROOM START/ACTIVE, then writes the 24 kHz
 * mono PCM through the normal SmartSpeakerAudioCodec.  It is not part of the
 * production TTS path and must not run together with an AI response.
 */
void StartSmartSpeakerAudioTest(SmartSpeakerAudioCodec* codec);

#endif  // _SMART_SPEAKER_AUDIO_TEST_H_
