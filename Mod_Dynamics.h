// Mod_Dynamics.h — Module 6: Vocal presence processing chain
//
// Internal chain: Saturator → Compressor (parallel) → De-esser → Limiter
//
// 1. Soft saturation — adds warmth via even harmonics (tanh waveshaper)
// 2. Parallel compression — mixes dry + heavily compressed for density
//    without killing transients ("New York compression")
// 3. De-esser — dynamic sibilance control at 5-8kHz, triggered only
//    when sibilance energy exceeds voiced energy ratio
// 4. Limiter — fast brick-wall at -1dBFS

#ifndef MOD_DYNAMICS_H
#define MOD_DYNAMICS_H

#include <AudioStream_F32.h>
#include "Framework.h"

class RecordTap_F32;

class Mod_Dynamics : public AudioStream_F32 {
public:
    Mod_Dynamics() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool  enabled = true;
    float gainReductionDB = 0.0f;

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    // Public for status display
    static constexpr float COMP_THRESH_DB  = -28.0f;
    static constexpr float COMP_RATIO      = 3.0f;
    static constexpr float SAT_DRIVE       = 1.5f;
    static constexpr float SAT_MIX         = 0.08f;
    static constexpr float COMP_ATTACK_S   = 0.015f;
    static constexpr float COMP_RELEASE_S  = 0.200f;
    static constexpr float COMP_KNEE_DB    = 6.0f;
    static constexpr float COMP_MAKEUP_DB  = 6.0f;
    static constexpr float PARALLEL_DRY    = 0.55f;
    static constexpr float PARALLEL_WET    = 0.45f;
    static constexpr float DEESS_FREQ      = 5500.0f;
    static constexpr float DEESS_Q         = 0.7f;
    static constexpr float DEESS_THRESH_DB = -20.0f;
    static constexpr float DEESS_RATIO     = 4.0f;
    static constexpr float DEESS_ATTACK_S  = 0.001f;
    static constexpr float DEESS_RELEASE_S = 0.050f;
    static constexpr float LIM_THRESH_DB   = -1.0f;
    static constexpr float LIM_ATTACK_S    = 0.0005f;
    static constexpr float LIM_RELEASE_S   = 0.050f;

private:
    audio_block_f32_t* inputQueueArray[1];

    // State
    float compEnvLevel   = 0.0f;
    float limEnvLevel    = 0.0f;
    float deessEnvLevel  = 0.0f;

    // Precomputed coefficients
    float compAttackCoeff  = 0.0f;
    float compReleaseCoeff = 0.0f;
    float limAttackCoeff   = 0.0f;
    float limReleaseCoeff  = 0.0f;
    float deessAttackCoeff = 0.0f;
    float deessReleaseCoeff = 0.0f;
    float compThreshLin    = 0.0f;
    float limThreshLin     = 0.0f;
    float deessThreshLin   = 0.0f;
    float makeupLin        = 0.0f;
    bool  coeffsInit       = false;

    // De-esser bandpass biquad
    struct Biquad {
        float b0, b1, b2, a1, a2;
        float x1, x2, y1, y2;
    };
    Biquad deessBP;
    bool biquadInit = false;

    void initCoeffs();
    float computeCompGain(float inputDB);
    float processBiquad(Biquad& bq, float x);
};

#endif
