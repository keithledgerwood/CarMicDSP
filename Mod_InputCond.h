// Mod_InputCond.h — Module 1: Input conditioning
//
// Fixed filter chain (always on, no training):
//   4th-order Butterworth HPF at 80Hz  (kills sub-bass rumble)
//   4th-order Butterworth LPF at 9kHz  (kills hiss above voice range)
//   Notch at 129Hz Q=10                (kills electrical artifact)
//   Auto-gain (reduces lineInLevel on clipping)
#ifndef MOD_INPUTCOND_H
#define MOD_INPUTCOND_H

#include <AudioStream_F32.h>
#include "Framework.h"

class AudioControlSGTL5000;
class RecordTap_F32;

class Mod_InputCond : public AudioStream_F32 {
public:
    Mod_InputCond() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool    enabled = true;
    uint8_t lineInLevel = 15;       // Left channel (FET mic)
    uint8_t lineInLevelR = 5;       // Right channel (CarPlay reference for AEC)
    bool    autoGainEnabled = true;
    float   peakLevel = 0.0f;

    void setSGTL5000(AudioControlSGTL5000* codec) { sgtl = codec; }
    void applyLineInLevels();

    // Recording taps
    RecordTap_F32* rawTap    = nullptr;   // Pre-processing (raw from toFloat)
    RecordTap_F32* recordTap = nullptr;   // Post-processing (output of InputCond)
    RecordTap_F32** rawTapPtr()  { return &rawTap; }
    RecordTap_F32** tapPtr()     { return &recordTap; }

    // Biquad (public for design functions)
    struct Biquad {
        float b0, b1, b2, a1, a2;
        float x1, x2, y1, y2;
    };

private:
    audio_block_f32_t* inputQueueArray[1];
    AudioControlSGTL5000* sgtl = nullptr;

    // Filter bank: 2x HPF + 2x LPF + 1x notch = 5 biquads
    Biquad hpf1, hpf2;       // 4th-order Butterworth HPF at 80Hz
    Biquad lpf1, lpf2;       // 4th-order Butterworth LPF at 9kHz
    Biquad notch129;          // Notch at 129Hz Q=10
    bool   filtersInit = false;

    void initFilters();

    static inline float processBiquad(Biquad& bq, float x) {
        float y = bq.b0 * x + bq.b1 * bq.x1 + bq.b2 * bq.x2
                             - bq.a1 * bq.y1 - bq.a2 * bq.y2;
        bq.x2 = bq.x1;  bq.x1 = x;
        bq.y2 = bq.y1;  bq.y1 = y;
        return y;
    }

    // Auto-gain
    uint32_t lastGainChange = 0;
    static const uint32_t GAIN_COOLDOWN = 3000;
};

#endif
