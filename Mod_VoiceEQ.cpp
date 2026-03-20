// Mod_VoiceEQ.cpp — Module 5: 6-band parametric EQ with voice calibration
#include "Mod_VoiceEQ.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <math.h>
#include <string.h>

// ============================================================================
// 6-BAND VOICE EQ — designed for full vocal presence
// ============================================================================
const Mod_VoiceEQ::BandDef Mod_VoiceEQ::bandDefs[EQ_NUM_BANDS] = {
    {  180.0f,  4.0f, 0.7f, 0 },   // Low shelf: chest warmth/fullness
    {  400.0f,  2.0f, 0.7f, 1 },   // Peaking: body/weight (fills thin voice)
    { 1200.0f, -3.0f, 1.5f, 1 },   // Peaking: anti-nasal/tinny (precise Q)
    { 3500.0f,  3.0f, 1.0f, 1 },   // Peaking: presence/articulation
    { 6000.0f,  1.0f, 2.0f, 1 },   // Peaking: air/openness/sparkle
    { 8000.0f, -4.0f, 0.7f, 2 },   // High shelf: hiss/noise rolloff
};

// Target voice spectral energy per band (based on ITU-T P.50)
// These represent the expected average dBFS RMS per band for normal speech
const float Mod_VoiceEQ::targetDB[EQ_NUM_BANDS] = {
    -24.0f,   // 180Hz: chest
    -22.0f,   // 400Hz: body (most voice energy)
    -26.0f,   // 1200Hz: nasal region (should be lower)
    -30.0f,   // 3500Hz: presence
    -38.0f,   // 6000Hz: air
    -44.0f,   // 8000Hz: hiss region
};

// ============================================================================
// BIQUAD COEFFICIENT DESIGN
// ============================================================================
static void designBiquadEQ(Mod_VoiceEQ::Biquad* bq, float freq, float gainDB,
                           float Q, int type, float fs) {
    float A = powf(10.0f, gainDB / 40.0f);
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float b0, b1, b2, a0, a1, a2;

    if (type == 0) {
        // Low shelf
        float sqA = sqrtf(A);
        a0 =        (A+1) + (A-1)*cosw + 2*sqA*alpha;
        b0 =    A*((A+1) - (A-1)*cosw + 2*sqA*alpha);
        b1 =  2*A*((A-1) - (A+1)*cosw);
        b2 =    A*((A+1) - (A-1)*cosw - 2*sqA*alpha);
        a1 =   -2*((A-1) + (A+1)*cosw);
        a2 =        (A+1) + (A-1)*cosw - 2*sqA*alpha;
    } else if (type == 2) {
        // High shelf
        float sqA = sqrtf(A);
        a0 =        (A+1) - (A-1)*cosw + 2*sqA*alpha;
        b0 =    A*((A+1) + (A-1)*cosw + 2*sqA*alpha);
        b1 = -2*A*((A-1) + (A+1)*cosw);
        b2 =    A*((A+1) + (A-1)*cosw - 2*sqA*alpha);
        a1 =    2*((A-1) - (A+1)*cosw);
        a2 =        (A+1) - (A-1)*cosw - 2*sqA*alpha;
    } else {
        // Peaking
        a0 =   1 + alpha/A;
        b0 =   1 + alpha*A;
        b1 =  -2*cosw;
        b2 =   1 - alpha*A;
        a1 =  -2*cosw;
        a2 =   1 - alpha/A;
    }
    float a0_inv = 1.0f / a0;
    bq->b0 = b0 * a0_inv;  bq->b1 = b1 * a0_inv;  bq->b2 = b2 * a0_inv;
    bq->a1 = a1 * a0_inv;  bq->a2 = a2 * a0_inv;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

// Design a bandpass filter centered at freq with given Q for measurement
static void designBandpass(Mod_VoiceEQ::Biquad* bq, float freq, float Q, float fs) {
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float a0 = 1.0f + alpha;
    bq->b0 =  (alpha)       / a0;   // peak gain = 1 (0dB)
    bq->b1 =  0.0f;
    bq->b2 = -(alpha)       / a0;
    bq->a1 = (-2.0f * cosw) / a0;
    bq->a2 = (1.0f - alpha) / a0;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

// ============================================================================
// INIT
// ============================================================================
void Mod_VoiceEQ::computeEQCoeffs() {
    const float fs = SAMPLE_RATE_F;
    for (int i = 0; i < EQ_NUM_BANDS; i++) {
        float gainDB = bandDefs[i].baseGainDB + eqOffsets[i];
        if (gainDB > 12.0f) gainDB = 12.0f;
        if (gainDB < -12.0f) gainDB = -12.0f;
        designBiquadEQ(&eqBands[i], bandDefs[i].freq, gainDB,
                        bandDefs[i].Q, bandDefs[i].type, fs);
    }
    biquadInit = true;
}

void Mod_VoiceEQ::computeMeasurementBP() {
    const float fs = SAMPLE_RATE_F;
    // Measurement bandpass filters: centered at each band's frequency
    // with Q chosen to capture roughly one octave around the center
    for (int i = 0; i < EQ_NUM_BANDS; i++) {
        float measureQ = 1.0f;  // ~1 octave bandwidth
        designBandpass(&measureBP[i], bandDefs[i].freq, measureQ, fs);
    }
    measureInit = true;
}

float Mod_VoiceEQ::processBiquad(Biquad& bq, float x) {
    float y = bq.b0 * x + bq.b1 * bq.x1 + bq.b2 * bq.x2
                         - bq.a1 * bq.y1 - bq.a2 * bq.y2;
    bq.x2 = bq.x1;
    bq.x1 = x;
    bq.y2 = bq.y1;
    bq.y1 = y;
    return y;
}

// ============================================================================
// UPDATE
// ============================================================================
void Mod_VoiceEQ::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    if (!enabled && !training) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    if (!biquadInit) computeEQCoeffs();

    // --- Training: measure per-band energy using bandpass filters ---
    if (training) {
        if (!measureInit) computeMeasurementBP();

        // Only accumulate blocks with meaningful energy (skip silence)
        float blockEnergy = 0.0f;
        for (int i = 0; i < block->length; i++) {
            blockEnergy += block->data[i] * block->data[i];
        }
        float blockRMS = sqrtf(blockEnergy / block->length);

        if (blockRMS > 0.003f) {  // Above ~-50dBFS — real signal, not noise floor
            // Run each sample through each measurement bandpass, accumulate energy
            float bandEnergy[EQ_NUM_BANDS] = {0};
            for (int i = 0; i < block->length; i++) {
                float s = block->data[i];
                for (int b = 0; b < EQ_NUM_BANDS; b++) {
                    float filtered = processBiquad(measureBP[b], s);
                    bandEnergy[b] += filtered * filtered;
                }
            }
            for (int b = 0; b < EQ_NUM_BANDS; b++) {
                trainAccum[b] += bandEnergy[b] / block->length;  // Average power
            }
            trainFrames++;
        }
    }

    // --- Apply EQ ---
    if (enabled) {
        for (int i = 0; i < block->length; i++) {
            float s = block->data[i];
            for (int b = 0; b < EQ_NUM_BANDS; b++) {
                s = processBiquad(eqBands[b], s);
            }
            block->data[i] = s;
        }
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// VOICE CALIBRATION
// ============================================================================
void Mod_VoiceEQ::startVoiceTraining() {
    training = true;
    trainFrames = 0;
    memset(trainAccum, 0, sizeof(trainAccum));
    measureInit = false;  // Reset measurement filters
    Serial.println(F("[VoiceEQ] Speak normally for 5 seconds..."));
    Serial.flush();
}

void Mod_VoiceEQ::finishVoiceTraining() {
    if (trainFrames < 10) {
        Serial.println(F("[VoiceEQ] Not enough voiced frames. Speak louder or longer."));
        training = false;
        return;
    }

    Serial.println(F("[VoiceEQ] Calibration results:"));
    Serial.flush();
    for (int b = 0; b < EQ_NUM_BANDS; b++) {
        float avgPower = trainAccum[b] / trainFrames;
        float measuredDB = (avgPower > 1e-15f) ? 10.0f * log10f(avgPower) : -80.0f;
        float correction = targetDB[b] - measuredDB;
        // Clamp to ±6dB
        if (correction > 6.0f) correction = 6.0f;
        if (correction < -6.0f) correction = -6.0f;
        eqOffsets[b] = correction;

        const char* types[] = { "LowShelf", "Peaking", "HighShelf" };
        Serial.printf("  %s %dHz: measured %.1fdB, target %.1fdB, correction %+.1fdB → total %+.1fdB\r\n",
            types[bandDefs[b].type], (int)bandDefs[b].freq,
            measuredDB, targetDB[b], correction,
            bandDefs[b].baseGainDB + correction);
        Serial.flush();
    }

    calibrated = true;
    training = false;
    computeEQCoeffs();
    ConfigStore::markDirty();
    Serial.println(F("[VoiceEQ] Calibration complete."));
    Serial.flush();
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_VoiceEQ* _self = nullptr;

static void cmdEQStatus(const char* args) {
    (void)args;
    if (!_self) return;
    Serial.printf("[VoiceEQ] %s  Calibrated: %s\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->calibrated ? "YES" : "no");
    const char* types[] = { "LowShelf", "Peaking", "HighShelf" };
    for (int b = 0; b < EQ_NUM_BANDS; b++) {
        float total = Mod_VoiceEQ::bandDefs[b].baseGainDB + _self->eqOffsets[b];
        Serial.printf("  %s %5dHz  %+.1fdB (base %+.1f, cal %+.1f)  Q=%.1f\r\n",
            types[Mod_VoiceEQ::bandDefs[b].type],
            (int)Mod_VoiceEQ::bandDefs[b].freq,
            total, Mod_VoiceEQ::bandDefs[b].baseGainDB,
            _self->eqOffsets[b], Mod_VoiceEQ::bandDefs[b].Q);
    }
    Serial.flush();
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const bool  DEF_CALIBRATED = false;
static const float DEF_OFFSETS[EQ_NUM_BANDS] = {0, 0, 0, 0, 0, 0};

static const ModuleCommand eqCmds[] = {
    { "eq status", "eq status          Show EQ band settings", cmdEQStatus },
};

static ModuleSetting eqSettings[] = {
    { 0, nullptr, sizeof(bool),                 &DEF_CALIBRATED },
    { 0, nullptr, sizeof(float) * EQ_NUM_BANDS, DEF_OFFSETS     },
};

static ModuleInfo eqInfo = {
    "VoiceEQ", "eq", nullptr,
    eqCmds, 1,
    eqSettings, 2
};

const ModuleInfo& Mod_VoiceEQ::getModuleInfo() {
    _self = this;
    eqInfo.enabledPtr = &enabled;
    eqSettings[0].valuePtr = &calibrated;
    eqSettings[1].valuePtr = eqOffsets;
    return eqInfo;
}
