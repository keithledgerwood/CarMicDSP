// Mod_Dynamics.cpp — Module 6: Vocal presence processing chain
// Chain: Soft Saturation → Parallel Compression → De-esser → Limiter
//
// Hot-path uses fast approximations for dB/linear conversions and tanh.
#include "Mod_Dynamics.h"
#include "RecordTap_F32.h"
#include <math.h>

// ============================================================================
// FAST MATH APPROXIMATIONS — replace per-sample powf/log10f/tanhf
// ============================================================================

// Fast log2 via IEEE 754 float bit manipulation + polynomial refinement
// Max error: ~0.1% across full float range
static inline float fast_log2f(float x) {
    union { float f; uint32_t i; } v;
    v.f = x;
    float y = (float)(int32_t)(v.i - 0x3F800000) * 5.9604645e-8f;  // exponent + rough mantissa
    // Refinement: one iteration of Newton-like correction
    v.i = (v.i & 0x007FFFFF) | 0x3F800000;  // extract mantissa as [1.0, 2.0)
    float m = v.f;
    y += (-0.34484843f * m + 2.02466578f) * m - 0.67487759f - 1.0f;
    return y + 1.0f;
}

// 20 * log10(x) = 20 / log2(10) * log2(x) = 6.0206 * log2(x)
static inline float fast_lin2dB(float x) {
    if (x < 1e-8f) return -80.0f;
    return 6.0205999f * fast_log2f(x);
}

// Fast exp2 via IEEE 754 float bit manipulation + polynomial refinement
static inline float fast_exp2f(float x) {
    if (x < -126.0f) return 0.0f;
    float xi = (int)x;
    float xf = x - xi;
    // Polynomial: 2^xf ≈ 1 + xf*(0.6931472 + xf*(0.2402265 + xf*0.0558011))
    float p = 1.0f + xf * (0.6931472f + xf * (0.2402265f + xf * 0.0558011f));
    union { float f; uint32_t i; } v;
    v.i = (uint32_t)((int32_t)xi + 127) << 23;
    return v.f * p;
}

// powf(10, dB/20) = 2^(dB / 20 * log2(10)) = 2^(dB * 0.16609640)
static inline float fast_dB2lin(float dB) {
    return fast_exp2f(dB * 0.16609640f);
}

// Fast tanh via Padé approximant: x*(27+x²)/(27+9x²)
// Max error: <0.3% for |x| < 3.5, monotonic, odd symmetry, bounded to ±1
static inline float fast_tanhf(float x) {
    if (x > 4.0f)  return 1.0f;
    if (x < -4.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

// ============================================================================
// BIQUAD
// ============================================================================
float Mod_Dynamics::processBiquad(Biquad& bq, float x) {
    float y = bq.b0 * x + bq.b1 * bq.x1 + bq.b2 * bq.x2
                         - bq.a1 * bq.y1 - bq.a2 * bq.y2;
    bq.x2 = bq.x1;
    bq.x1 = x;
    bq.y2 = bq.y1;
    bq.y1 = y;
    return y;
}

// ============================================================================
// INIT
// ============================================================================
void Mod_Dynamics::initCoeffs() {
    const float fs = SAMPLE_RATE_F;
    compAttackCoeff   = 1.0f - expf(-1.0f / (COMP_ATTACK_S   * fs));
    compReleaseCoeff  = 1.0f - expf(-1.0f / (COMP_RELEASE_S  * fs));
    limAttackCoeff    = 1.0f - expf(-1.0f / (LIM_ATTACK_S    * fs));
    limReleaseCoeff   = 1.0f - expf(-1.0f / (LIM_RELEASE_S   * fs));
    deessAttackCoeff  = 1.0f - expf(-1.0f / (DEESS_ATTACK_S  * fs));
    deessReleaseCoeff = 1.0f - expf(-1.0f / (DEESS_RELEASE_S * fs));
    compThreshLin     = powf(10.0f, COMP_THRESH_DB / 20.0f);
    limThreshLin      = powf(10.0f, LIM_THRESH_DB  / 20.0f);
    deessThreshLin    = powf(10.0f, DEESS_THRESH_DB / 20.0f);
    makeupLin         = powf(10.0f, COMP_MAKEUP_DB  / 20.0f);
    compEnvLevel   = 0.0f;
    limEnvLevel    = 0.0f;
    deessEnvLevel  = 0.0f;

    // De-esser bandpass biquad at 6500Hz, Q=1.0
    float w0 = 2.0f * M_PI * DEESS_FREQ / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * DEESS_Q);
    float a0 = 1.0f + alpha;
    deessBP.b0 =  (alpha)       / a0;
    deessBP.b1 =  0.0f;
    deessBP.b2 = -(alpha)       / a0;
    deessBP.a1 = (-2.0f * cosw) / a0;
    deessBP.a2 = (1.0f - alpha) / a0;
    deessBP.x1 = deessBP.x2 = deessBP.y1 = deessBP.y2 = 0.0f;
    biquadInit = true;

    coeffsInit = true;
}

// ============================================================================
// SOFT-KNEE COMPRESSOR GAIN
// ============================================================================
float Mod_Dynamics::computeCompGain(float inputDB) {
    float threshDB = COMP_THRESH_DB;
    float kneeHalf = COMP_KNEE_DB / 2.0f;
    float outputDB;

    if (inputDB < threshDB - kneeHalf) {
        outputDB = inputDB;
    } else if (inputDB > threshDB + kneeHalf) {
        outputDB = threshDB + (inputDB - threshDB) / COMP_RATIO;
    } else {
        float x = inputDB - threshDB + kneeHalf;
        float kneeWidth = COMP_KNEE_DB;
        outputDB = inputDB + (1.0f / COMP_RATIO - 1.0f) * (x * x) / (2.0f * kneeWidth);
    }

    return outputDB - inputDB;
}

// ============================================================================
// UPDATE
// ============================================================================
void Mod_Dynamics::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    if (!enabled) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    if (!coeffsInit) initCoeffs();

    float peakGR = 0.0f;

    for (int i = 0; i < block->length; i++) {
        float x = block->data[i];

        // ============================
        // 1. SOFT SATURATION
        // ============================
        float driven = x * SAT_DRIVE;
        float saturated = fast_tanhf(driven);
        float postSat = x * (1.0f - SAT_MIX) + saturated * SAT_MIX;

        // ============================
        // 2. PARALLEL COMPRESSION
        // ============================
        float dry = postSat;

        float absX = fabsf(postSat);
        float envCoeff = (absX > compEnvLevel) ? compAttackCoeff : compReleaseCoeff;
        compEnvLevel += (absX - compEnvLevel) * envCoeff;

        float envDB = fast_lin2dB(compEnvLevel);
        float grDB = computeCompGain(envDB);
        float grLin = fast_dB2lin(grDB);

        float compressed = postSat * grLin * makeupLin;
        float mixed = dry * PARALLEL_DRY + compressed * PARALLEL_WET;

        if (grDB < peakGR) peakGR = grDB;

        // ============================
        // 3. DE-ESSER
        // ============================
        float sibilance = processBiquad(deessBP, mixed);
        float absSib = fabsf(sibilance);

        float deessCoeff = (absSib > deessEnvLevel) ? deessAttackCoeff : deessReleaseCoeff;
        deessEnvLevel += (absSib - deessEnvLevel) * deessCoeff;

        float deessGain = 1.0f;
        if (deessEnvLevel > deessThreshLin) {
            float overDB = fast_lin2dB(deessEnvLevel / deessThreshLin);
            float reductionDB = overDB * (1.0f - 1.0f / DEESS_RATIO);
            deessGain = fast_dB2lin(-reductionDB);
        }
        float postDeess = mixed - sibilance + sibilance * deessGain;

        // ============================
        // 4. LIMITER
        // ============================
        float absPost = fabsf(postDeess);
        float limCoeff = (absPost > limEnvLevel) ? limAttackCoeff : limReleaseCoeff;
        limEnvLevel += (absPost - limEnvLevel) * limCoeff;

        float limGain = 1.0f;
        if (limEnvLevel > limThreshLin) {
            limGain = limThreshLin / limEnvLevel;
        }
        float output = postDeess * limGain;

        // Hard clip safety net
        if (output > 1.0f)  output = 1.0f;
        if (output < -1.0f) output = -1.0f;

        block->data[i] = output;
    }

    gainReductionDB = peakGR;

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_Dynamics* _self = nullptr;

static void cmdCompStatus(const char* args) {
    (void)args;
    if (!_self) return;
    Serial.printf("[Dynamics] %s  GR: %.1f dB\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->gainReductionDB);
    Serial.println(F("  Chain: Saturator → Parallel Comp → De-esser → Limiter"));
    Serial.printf("  Saturator: drive=%.1f, mix=%.0f%%\r\n",
        1.5f, Mod_Dynamics::SAT_MIX * 100.0f);
    Serial.printf("  Compressor: %.0fdB thresh, %.0f:1, +%.0fdB makeup\r\n",
        Mod_Dynamics::COMP_THRESH_DB, Mod_Dynamics::COMP_RATIO, 6.0f);
    Serial.printf("  Parallel mix: %.0f%% dry / %.0f%% compressed\r\n",
        Mod_Dynamics::PARALLEL_DRY * 100.0f, Mod_Dynamics::PARALLEL_WET * 100.0f);
    Serial.printf("  De-esser: %.0fHz center Q=%.1f, triggers above %.0fdBFS, %.0f:1\r\n",
        Mod_Dynamics::DEESS_FREQ, Mod_Dynamics::DEESS_Q,
        Mod_Dynamics::DEESS_THRESH_DB, Mod_Dynamics::DEESS_RATIO);
    Serial.printf("  Limiter: %.1fdBFS ceiling\r\n", Mod_Dynamics::LIM_THRESH_DB);
    Serial.flush();
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const ModuleCommand compCmds[] = {
    { "comp status", "comp status        Show dynamics chain state", cmdCompStatus },
};

static ModuleInfo compInfo = {
    "Dynamics", "comp", nullptr,
    compCmds, 1,
    nullptr, 0
};

const ModuleInfo& Mod_Dynamics::getModuleInfo() {
    _self = this;
    compInfo.enabledPtr = &enabled;
    return compInfo;
}
