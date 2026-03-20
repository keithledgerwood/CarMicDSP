// Mod_VoiceEQ.h — Module 5: 6-band parametric EQ with voice calibration
//
// Voice-optimized EQ with expanded bands for full vocal presence:
//   1. Low shelf 180Hz  +4dB  (chest warmth/fullness)
//   2. Peaking   400Hz  +2dB  (body/weight — fills out thin voice)
//   3. Peaking  1200Hz  -3dB  (anti-nasal/tinny)
//   4. Peaking  3500Hz  +3dB  (presence/articulation)
//   5. Peaking  6000Hz  +1dB  (air/openness)
//   6. High shelf 8kHz  -4dB  (hiss/noise rolloff)
//
// Calibration uses dedicated measurement biquad bandpass filters
// to measure real per-band energy during 'train eq'.

#ifndef MOD_VOICEEQ_H
#define MOD_VOICEEQ_H

#include <AudioStream_F32.h>
#include "Framework.h"

#define EQ_NUM_BANDS 6

class RecordTap_F32;

class Mod_VoiceEQ : public AudioStream_F32 {
public:
    Mod_VoiceEQ() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool  enabled = true;
    bool  calibrated = false;
    float eqOffsets[EQ_NUM_BANDS];

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    void startVoiceTraining();
    bool isTraining() const { return training; }
    void finishVoiceTraining();

    struct BandDef {
        float freq;
        float baseGainDB;
        float Q;
        int   type;   // 0=lowShelf, 1=peaking, 2=highShelf
    };
    static const BandDef bandDefs[EQ_NUM_BANDS];

    // Biquad filter structure (public for design functions)
    struct Biquad {
        float b0, b1, b2, a1, a2;
        float x1, x2, y1, y2;
    };

private:
    audio_block_f32_t* inputQueueArray[1];

    // EQ processing biquads
    Biquad eqBands[EQ_NUM_BANDS];
    bool biquadInit = false;

    // Training: measurement bandpass filters + accumulators
    bool     training = false;
    Biquad   measureBP[EQ_NUM_BANDS];   // Bandpass filters for per-band energy
    float    trainAccum[EQ_NUM_BANDS];  // Per-band energy accumulators
    uint32_t trainFrames = 0;
    bool     measureInit = false;

    // Target voice spectral energy per band
    static const float targetDB[EQ_NUM_BANDS];

    void computeEQCoeffs();
    void computeMeasurementBP();
    float processBiquad(Biquad& bq, float x);
};

#endif
