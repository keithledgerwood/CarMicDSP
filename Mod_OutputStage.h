// Mod_OutputStage.h — Module 7: Output level control + test tone
//
// Three controls:
//   vol <0.0-3.0>    Digital gain in F32 domain (works on all outputs)
//   lineout <0-31>   SGTL5000 hardware line-out pin level
//   hp <0.0-1.0>     SGTL5000 headphone jack volume
//   tone on/off      1kHz test tone at -20dBFS for output level calibration

#ifndef MOD_OUTPUTSTAGE_H
#define MOD_OUTPUTSTAGE_H

#include <AudioStream_F32.h>
#include "Framework.h"

class AudioControlSGTL5000;
class RecordTap_F32;

class Mod_OutputStage : public AudioStream_F32 {
public:
    Mod_OutputStage() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    void setSGTL5000(AudioControlSGTL5000* codec) { sgtl = codec; }
    void applyLevels();

    bool    enabled = true;
    float   outputGain = 1.0f;     // Digital gain multiplier
    uint8_t lineOutLevel = 29;     // SGTL5000 lineOutLevel (0-31)
    float   hpVolume = 0.5f;       // SGTL5000 headphone volume
    float   outputPeak = 0.0f;

    // Test tone
    bool    toneEnabled = false;
    void    startTone() { tonePhase = 0.0f; toneEnabled = true; }
    void    stopTone()  { toneEnabled = false; }

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

private:
    audio_block_f32_t* inputQueueArray[1];
    AudioControlSGTL5000* sgtl = nullptr;

    // Tone generator state
    float   tonePhase = 0.0f;
    static constexpr float TONE_FREQ     = 1000.0f;
    static constexpr float TONE_AMP      = 0.1f;    // -20dBFS
    static constexpr float TONE_PHASE_INC = TONE_FREQ / SAMPLE_RATE_F;

    // Comfort noise — prevents head unit AGC runaway during silence
    uint32_t comfortLFSR = 0x12345678;             // xorshift32 state
    static constexpr float COMFORT_NOISE_AMP = 0.00001f;   // ~-55dBFS
};

#endif
