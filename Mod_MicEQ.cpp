// Mod_MicEQ.cpp — Module 5: FET Microphone Frequency Response Correction
#include "Mod_MicEQ.h"
#include "Mod_VoiceEQ.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <math.h>
#include <string.h>

// ============================================================================
// LARGE TRAINING BUFFERS — placed in DMAMEM (RAM2)
// Only used during 'train eq' capture, not in audio ISR.
// ============================================================================
static DMAMEM float _meqFftWindow[MICEQ_FFT_SIZE];
static DMAMEM float _meqFftWork[MICEQ_FFT_SIZE * 2];
static DMAMEM float _meqFftInputBuf[MICEQ_FFT_SIZE];
static DMAMEM float _meqTrainAccum[MICEQ_FFT_BINS];

// ============================================================================
// 10-BAND DEFINITIONS
// ============================================================================
const Mod_MicEQ::BandDef Mod_MicEQ::bandDefs[MICEQ_NUM_BANDS] = {
    {  150.0f, 0.7f, 0 },   // 0: Low shelf — warmth/chest
    {  250.0f, 0.7f, 1 },   // 1: Peaking — chest body
    {  400.0f, 0.7f, 1 },   // 2: Peaking — voice body
    {  650.0f, 1.5f, 1 },   // 3: Peaking — mic resonance cut
    { 1000.0f, 1.0f, 1 },   // 4: Peaking — anti-boxy
    { 1500.0f, 1.0f, 1 },   // 5: Peaking — upper-mid
    { 2500.0f, 1.0f, 1 },   // 6: Peaking — presence
    { 3500.0f, 1.0f, 1 },   // 7: Peaking — articulation
    { 5500.0f, 1.5f, 1 },   // 8: Peaking — sibilance region
    { 8000.0f, 0.7f, 2 },   // 9: High shelf — air/rolloff
};

// ============================================================================
// BROADCAST VOICE TARGET CURVE (normalized at 500Hz = 0dB)
// Derived from EBU R128 voice characteristics + broadcast processing standards
// ============================================================================
const float Mod_MicEQ::targetFreqs[] = {
    80,  100, 125, 160, 200, 250, 315, 400,
    500, 630, 800, 1000, 1250, 1600, 2000, 2500,
    3150, 4000, 5000, 6300, 8000, 10000, 12000
};
const float Mod_MicEQ::targetCurve[] = {
    -12, -6,  -3,  -1,   0,  +1,  +2,  +2,
      0, -1,  -2,  -3,  -4,  -3,  -1,   0,
     +1,   0,  -2,  -5,  -8, -14, -20
};
const int Mod_MicEQ::targetPoints = 23;

// ============================================================================
// BIQUAD COEFFICIENT DESIGN (Audio EQ Cookbook)
// ============================================================================
static void designBiquad(Mod_MicEQ::Biquad* bq, float freq, float gainDB,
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
        a0 = 1 + alpha / A;
        b0 = 1 + alpha * A;
        b1 = -2 * cosw;
        b2 = 1 - alpha * A;
        a1 = -2 * cosw;
        a2 = 1 - alpha / A;
    }

    float a0_inv = 1.0f / a0;
    bq->b0 = b0 * a0_inv;  bq->b1 = b1 * a0_inv;  bq->b2 = b2 * a0_inv;
    bq->a1 = a1 * a0_inv;  bq->a2 = a2 * a0_inv;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

// ============================================================================
// COMPUTE EQ COEFFICIENTS FROM CORRECTIONS
// ============================================================================
void Mod_MicEQ::computeEQCoeffs() {
    const float fs = SAMPLE_RATE_F;
    for (int i = 0; i < MICEQ_NUM_BANDS; i++) {
        float gain = corrections[i];
        if (gain > MAX_CORRECTION_DB)  gain = MAX_CORRECTION_DB;
        if (gain < -MAX_CORRECTION_DB) gain = -MAX_CORRECTION_DB;
        designBiquad(&eqBands[i], bandDefs[i].freq, gain,
                     bandDefs[i].Q, bandDefs[i].type, fs);
    }
    biquadInit = true;
}

float Mod_MicEQ::processBiquad(Biquad& bq, float x) {
    float y = bq.b0 * x + bq.b1 * bq.x1 + bq.b2 * bq.x2
                         - bq.a1 * bq.y1 - bq.a2 * bq.y2;
    bq.x2 = bq.x1;
    bq.x1 = x;
    bq.y2 = bq.y1;
    bq.y1 = y;
    return y;
}

// ============================================================================
// TRAINING — START
// ============================================================================
void Mod_MicEQ::startTraining() {
    if (!fftInitDone) {
        arm_rfft_fast_init_f32(&fftInst, MICEQ_FFT_SIZE);
        for (int i = 0; i < MICEQ_FFT_SIZE; i++) {
            float hann = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (float)(MICEQ_FFT_SIZE - 1)));
            _meqFftWindow[i] = sqrtf(hann);
        }
        fftInitDone = true;
    }
    memset(_meqTrainAccum, 0, sizeof(_meqTrainAccum));
    fftInputPos = 0;
    trainFrames = 0;
    training = true;
    Serial.println(F("[MicEQ] Speak normally for 5 seconds..."));
    Serial.flush();
}

// ============================================================================
// TRAINING — ANALYZE AND CALIBRATE
// ============================================================================
void Mod_MicEQ::analyzeAndCalibrate() {
    if (trainFrames < 20) {
        Serial.println(F("[MicEQ] Not enough voiced frames. Speak louder or longer."));
        return;
    }

    // Average the accumulated power spectrum
    float avgPower[MICEQ_FFT_BINS];
    for (int k = 0; k < MICEQ_FFT_BINS; k++) {
        avgPower[k] = _meqTrainAccum[k] / (float)trainFrames;
    }

    float binHz = SAMPLE_RATE_F / (float)MICEQ_FFT_SIZE;

    // Convert to dB
    float avgDB[MICEQ_FFT_BINS];
    for (int k = 0; k < MICEQ_FFT_BINS; k++) {
        avgDB[k] = (avgPower[k] > 1e-20f) ? 10.0f * log10f(avgPower[k]) : -80.0f;
    }

    // Normalize at 500Hz (find the bin closest to 500Hz)
    int refBin = (int)(500.0f / binHz + 0.5f);
    if (refBin >= MICEQ_FFT_BINS) refBin = MICEQ_FFT_BINS - 1;
    // Average a few bins around 500Hz for stability
    float refDB = 0.0f;
    int refCount = 0;
    for (int k = refBin - 2; k <= refBin + 2 && k < MICEQ_FFT_BINS; k++) {
        if (k >= 0) { refDB += avgDB[k]; refCount++; }
    }
    refDB /= refCount;

    // Normalize
    for (int k = 0; k < MICEQ_FFT_BINS; k++) {
        avgDB[k] -= refDB;
    }

    // For each EQ band, measure the average dB in a region around the center frequency
    // and compare against the interpolated target
    Serial.println(F("[MicEQ] Calibration results:"));
    Serial.flush();

    for (int b = 0; b < MICEQ_NUM_BANDS; b++) {
        float centerFreq = bandDefs[b].freq;

        // Measure: average dB in ±0.3 octave around center
        float loFreq = centerFreq * 0.8f;
        float hiFreq = centerFreq * 1.2f;
        int loBin = (int)(loFreq / binHz);
        int hiBin = (int)(hiFreq / binHz);
        if (loBin < 1) loBin = 1;
        if (hiBin >= MICEQ_FFT_BINS) hiBin = MICEQ_FFT_BINS - 1;

        float measuredDB = 0.0f;
        int count = 0;
        for (int k = loBin; k <= hiBin; k++) {
            measuredDB += avgDB[k];
            count++;
        }
        measuredDB = (count > 0) ? (measuredDB / count) : -80.0f;

        // Interpolate target at this frequency
        float targetDB = targetCurve[0];  // default
        for (int t = 0; t < targetPoints - 1; t++) {
            if (centerFreq >= targetFreqs[t] && centerFreq <= targetFreqs[t + 1]) {
                float frac = (centerFreq - targetFreqs[t]) /
                             (targetFreqs[t + 1] - targetFreqs[t]);
                targetDB = targetCurve[t] + frac * (targetCurve[t + 1] - targetCurve[t]);
                break;
            }
            if (centerFreq > targetFreqs[targetPoints - 1]) {
                targetDB = targetCurve[targetPoints - 1];
            }
        }

        // Correction = what we need minus what we have
        float correction = targetDB - measuredDB;
        if (correction > MAX_CORRECTION_DB)  correction = MAX_CORRECTION_DB;
        if (correction < -MAX_CORRECTION_DB) correction = -MAX_CORRECTION_DB;
        corrections[b] = correction;

        const char* types[] = { "LShelf", "Peak", "HShelf" };
        Serial.printf("  %s %5.0fHz: measured %+.1f, target %+.1f, correction %+.1fdB\r\n",
            types[bandDefs[b].type], centerFreq, measuredDB, targetDB, correction);
        Serial.flush();
    }
}

// ============================================================================
// TRAINING — FINISH
// ============================================================================
void Mod_MicEQ::finishTraining() {
    if (trainFrames == 0) {
        Serial.println(F("[MicEQ] Training failed — no frames captured."));
        training = false;
        return;
    }

    Serial.printf("[MicEQ] Analyzing %lu voiced frames...\r\n", trainFrames);
    Serial.flush();

    analyzeAndCalibrate();
    computeEQCoeffs();
    calibrated = true;
    training = false;

    Serial.println(F("[MicEQ] Mic correction active."));
    Serial.flush();
    ConfigStore::markDirty();
}

// ============================================================================
// UPDATE
// ============================================================================
void Mod_MicEQ::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    // During training: feed samples to FFT accumulator
    if (training) {
        for (int i = 0; i < block->length; i++) {
            _meqFftInputBuf[fftInputPos++] = block->data[i];
            if (fftInputPos >= MICEQ_FFT_SIZE) {
                // Check frame energy — only accumulate voiced frames
                float energy = 0.0f;
                for (int j = 0; j < MICEQ_FFT_SIZE; j++) {
                    energy += _meqFftInputBuf[j] * _meqFftInputBuf[j];
                }
                float rms = sqrtf(energy / MICEQ_FFT_SIZE);

                if (rms > TRAIN_ENERGY_THRESH) {
                    // Window and FFT
                    for (int j = 0; j < MICEQ_FFT_SIZE; j++) {
                        _meqFftWork[j] = _meqFftInputBuf[j] * _meqFftWindow[j];
                    }
                    arm_rfft_fast_f32(&fftInst, _meqFftWork, _meqFftWork, 0);

                    // Accumulate power spectrum
                    _meqTrainAccum[0] += _meqFftWork[0] * _meqFftWork[0];
                    for (int k = 1; k < MICEQ_FFT_BINS; k++) {
                        float re = _meqFftWork[k * 2];
                        float im = _meqFftWork[k * 2 + 1];
                        _meqTrainAccum[k] += re * re + im * im;
                    }
                    trainFrames++;
                }

                // Shift for 50% overlap
                memmove(_meqFftInputBuf, _meqFftInputBuf + MICEQ_FFT_SIZE / 2,
                        (MICEQ_FFT_SIZE / 2) * sizeof(float));
                fftInputPos = MICEQ_FFT_SIZE / 2;
            }
        }
    }

    // If disabled or not calibrated, passthrough
    if (!enabled || !calibrated) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    if (!biquadInit) computeEQCoeffs();

    // Apply 10-band EQ
    for (int i = 0; i < block->length; i++) {
        float s = block->data[i];
        for (int b = 0; b < MICEQ_NUM_BANDS; b++) {
            s = processBiquad(eqBands[b], s);
        }
        block->data[i] = s;
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_MicEQ* _self = nullptr;

// Combined EQ training state machine
enum EQTrainState { EQ_IDLE, EQ_COUNTDOWN, EQ_MIC_CAPTURE, EQ_VOICE_CAPTURE };
static EQTrainState _eqState = EQ_IDLE;
static uint32_t     _eqTimer = 0;

static void cmdTrainEQ(const char* args) {
    (void)args;
    if (!_self) return;
    if (!_self->voiceEQ) {
        Serial.println(F("[EQ] Error: VoiceEQ not linked."));
        return;
    }
    if (_eqState != EQ_IDLE) {
        Serial.println(F("[EQ] Training already in progress."));
        return;
    }
    Serial.println(F("[EQ] Start speaking continuously. Training begins in 2 seconds..."));
    Serial.flush();
    _eqState = EQ_COUNTDOWN;
    _eqTimer = millis();
}

static void cmdMicStatus(const char* args) {
    (void)args;
    if (!_self) return;
    Serial.printf("[MicEQ] %s  Calibrated: %s\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->calibrated ? "YES" : "no (passthrough)");
    if (_self->calibrated) {
        const char* types[] = { "LShelf", "Peak", "HShelf" };
        for (int b = 0; b < MICEQ_NUM_BANDS; b++) {
            Serial.printf("  %s %5.0fHz  Q=%.1f  %+.1fdB\r\n",
                types[Mod_MicEQ::bandDefs[b].type],
                Mod_MicEQ::bandDefs[b].freq,
                Mod_MicEQ::bandDefs[b].Q,
                _self->corrections[b]);
        }
    }
    Serial.flush();
}

// Called from main loop()
void micEQ_poll() {
    if (!_self) return;

    switch (_eqState) {
        case EQ_IDLE:
            break;

        case EQ_COUNTDOWN:
            if (millis() - _eqTimer >= 2000) {
                _self->startTraining();
                _eqTimer = millis();
                _eqState = EQ_MIC_CAPTURE;
            }
            break;

        case EQ_MIC_CAPTURE:
            if (millis() - _eqTimer >= 5000) {
                _self->finishTraining();
                // Immediately start VoiceEQ training
                _self->voiceEQ->startVoiceTraining();
                _eqTimer = millis();
                _eqState = EQ_VOICE_CAPTURE;
            }
            break;

        case EQ_VOICE_CAPTURE:
            if (millis() - _eqTimer >= 5000) {
                _self->voiceEQ->finishVoiceTraining();
                Serial.println(F("[EQ] Training complete."));
                Serial.flush();
                _eqState = EQ_IDLE;
            }
            break;
    }
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const bool  DEF_CALIBRATED = false;
static const float DEF_CORRECTIONS[MICEQ_NUM_BANDS] = {0,0,0,0,0,0,0,0,0,0};

static const ModuleCommand micCmds[] = {
    { "train eq",   "train eq           Calibrate mic + voice EQ (speak for ~12s)", cmdTrainEQ   },
    { "mic status", "mic status         Show mic correction bands",                 cmdMicStatus },
};

static ModuleSetting micSettings[] = {
    { 0, nullptr, sizeof(bool),                     &DEF_CALIBRATED  },
    { 0, nullptr, sizeof(float) * MICEQ_NUM_BANDS,  DEF_CORRECTIONS },
};

static ModuleInfo micInfo = {
    "MicEQ", "mic", nullptr,
    micCmds, 2,
    micSettings, 2
};

const ModuleInfo& Mod_MicEQ::getModuleInfo() {
    _self = this;
    micInfo.enabledPtr = &enabled;
    micSettings[0].valuePtr = &calibrated;
    micSettings[1].valuePtr = corrections;
    return micInfo;
}
