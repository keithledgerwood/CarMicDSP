// Mod_BaselineNR.cpp — Module 2: Training-designed deterministic filter bank
//
// Multi-capture consensus training. Each "train baseline" captures 3 sec of
// noise, stores the averaged power spectrum, then immediately analyzes all
// captures to design filters using only consensus features:
//   HPF + shelf — from averaged spectrum across all captures
//   Notches — only where tonal peaks appear in 50%+ of captures
// Repeat "train baseline" to refine. Pool resets on reboot.
//
// Training uses 1024-point FFT (46.875 Hz/bin at 48kHz) for fine resolution.
// Runtime is pure cascaded biquads — zero FFT overhead in the audio ISR.
#include "Mod_BaselineNR.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <math.h>
#include <string.h>

// ============================================================================
// LARGE TRAINING BUFFERS — placed in DMAMEM (RAM2)
// Single-instance module, so file-scope statics are safe.
// ============================================================================
static DMAMEM float _fftWindow[BASELINE_TRAIN_FFT];
static DMAMEM float _fftWork[BASELINE_TRAIN_FFT * 2];
static DMAMEM float _fftInputBuf[BASELINE_TRAIN_FFT];
static DMAMEM float _captureAccum[BASELINE_TRAIN_BINS];
static DMAMEM float _captureSpectra[BASELINE_MAX_CAPTURES][BASELINE_TRAIN_BINS];

// ============================================================================
// BIQUAD PROCESSING
// ============================================================================
float Mod_BaselineNR::processBiquad(Biquad& bq, float x) {
    float y = bq.b0 * x + bq.b1 * bq.x1 + bq.b2 * bq.x2
                         - bq.a1 * bq.y1 - bq.a2 * bq.y2;
    bq.x2 = bq.x1;
    bq.x1 = x;
    bq.y2 = bq.y1;
    bq.y1 = y;
    return y;
}

// ============================================================================
// BIQUAD COEFFICIENT DESIGN (Audio EQ Cookbook formulas)
// ============================================================================
void Mod_BaselineNR::designHPF(Biquad* bq, float freq, float Q, float fs) {
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float a0 = 1.0f + alpha;
    bq->b0 = ((1.0f + cosw) / 2.0f) / a0;
    bq->b1 = (-(1.0f + cosw))       / a0;
    bq->b2 = ((1.0f + cosw) / 2.0f) / a0;
    bq->a1 = (-2.0f * cosw)         / a0;
    bq->a2 = (1.0f - alpha)         / a0;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

void Mod_BaselineNR::designNotch(Biquad* bq, float freq, float Q, float fs) {
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float a0 = 1.0f + alpha;
    bq->b0 =  1.0f          / a0;
    bq->b1 = (-2.0f * cosw) / a0;
    bq->b2 =  1.0f          / a0;
    bq->a1 = (-2.0f * cosw) / a0;
    bq->a2 = (1.0f - alpha) / a0;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

void Mod_BaselineNR::designLowShelf(Biquad* bq, float freq, float gainDB, float Q, float fs) {
    float A = powf(10.0f, gainDB / 40.0f);
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float sqA = sqrtf(A);
    float a0 =        (A+1) + (A-1)*cosw + 2*sqA*alpha;
    bq->b0 =    A * ((A+1) - (A-1)*cosw + 2*sqA*alpha) / a0;
    bq->b1 =  2*A * ((A-1) - (A+1)*cosw)               / a0;
    bq->b2 =    A * ((A+1) - (A-1)*cosw - 2*sqA*alpha)  / a0;
    bq->a1 =   -2 * ((A-1) + (A+1)*cosw)                / a0;
    bq->a2 =        ((A+1) + (A-1)*cosw - 2*sqA*alpha)  / a0;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

// ============================================================================
// LOAD DEFAULTS (no training — basic HPF only)
// ============================================================================
void Mod_BaselineNR::loadDefaults() {
    profile.hpfCutoff   = DEFAULT_HPF;
    profile.numNotches  = 0;
    profile.shelfFreq   = SHELF_FREQ;
    profile.shelfGainDB = 0.0f;
    memset(profile.notchFreqs, 0, sizeof(profile.notchFreqs));
    computeFiltersFromProfile();
}

// ============================================================================
// COMPUTE BIQUAD COEFFICIENTS FROM PROFILE PARAMETERS
// ============================================================================
void Mod_BaselineNR::computeFiltersFromProfile() {
    const float fs = SAMPLE_RATE_F;

    float hpf = profile.hpfCutoff;
    if (hpf < MIN_HPF) hpf = MIN_HPF;
    if (hpf > MAX_HPF) hpf = MAX_HPF;

    // 4th-order Butterworth HPF = two cascaded 2nd-order sections
    designHPF(&hpf1, hpf, 0.5412f, fs);
    designHPF(&hpf2, hpf, 1.3066f, fs);

    // Notch filters
    for (int i = 0; i < BASELINE_MAX_NOTCHES; i++) {
        if (i < profile.numNotches && profile.notchFreqs[i] > 20.0f) {
            designNotch(&notches[i], profile.notchFreqs[i], NOTCH_Q, fs);
        } else {
            notches[i] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        }
    }

    // Low shelf
    if (fabsf(profile.shelfGainDB) > 0.5f) {
        designLowShelf(&lowShelf, profile.shelfFreq, profile.shelfGainDB, 0.707f, fs);
    } else {
        lowShelf = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    }

    filtersInit = true;
}

// ============================================================================
// CAPTURE — START a 3-second noise capture
// ============================================================================
void Mod_BaselineNR::startCapture() {
    if (numCaptures >= BASELINE_MAX_CAPTURES) {
        Serial.printf("[BaselineNR] Max %d captures reached. Reboot to start fresh.\r\n",
            BASELINE_MAX_CAPTURES);
        return;
    }

    // Init FFT if first time
    if (!fftInitDone) {
        arm_rfft_fast_init_f32(&fftInst, BASELINE_TRAIN_FFT);
        for (int i = 0; i < BASELINE_TRAIN_FFT; i++) {
            float hann = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (float)(BASELINE_TRAIN_FFT - 1)));
            _fftWindow[i] = sqrtf(hann);
        }
        fftInitDone = true;
    }
    memset(_captureAccum, 0, sizeof(_captureAccum));
    fftInputPos = 0;
    captureFrames = 0;
    capturing = true;
    Serial.printf("[BaselineNR] Capture %d/%d — stay quiet for 3 seconds...\r\n",
        numCaptures + 1, BASELINE_MAX_CAPTURES);
    Serial.flush();
}

// ============================================================================
// CAPTURE — STORE completed capture
// ============================================================================
void Mod_BaselineNR::storeCapture() {
    capturing = false;

    if (captureFrames == 0) {
        Serial.println(F("[BaselineNR] Capture failed — no frames."));
        return;
    }

    // Check noise level
    float totalPower = 0.0f;
    for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
        totalPower += _captureAccum[k] / (float)captureFrames;
    }
    float avgDB = (totalPower > 1e-20f) ? 10.0f * log10f(totalPower / BASELINE_TRAIN_BINS) : -80.0f;

    if (avgDB < MIN_TRAIN_FLOOR_DB) {
        Serial.printf("[BaselineNR] WARNING: Noise level very low (%.1f dB). Capture stored anyway.\r\n", avgDB);
    }

    // Store averaged power spectrum
    for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
        _captureSpectra[numCaptures][k] = _captureAccum[k] / (float)captureFrames;
    }
    numCaptures++;

    // Print summary of what this capture found
    float binHz = SAMPLE_RATE_F / (float)BASELINE_TRAIN_FFT;
    Serial.printf("[BaselineNR] Capture %d stored (%u frames, avg %.1f dB).\r\n",
        numCaptures, (unsigned)captureFrames, avgDB);

    // Quick tonal peak scan for this capture
    float capDB[BASELINE_TRAIN_BINS];
    for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
        float p = _captureSpectra[numCaptures - 1][k];
        capDB[k] = (p > 1e-20f) ? 10.0f * log10f(p) : -80.0f;
    }
    int peakCount = 0;
    for (int k = 2; k < BASELINE_TRAIN_BINS - 2; k++) {
        float neighborAvg = (capDB[k-2] + capDB[k-1] + capDB[k+1] + capDB[k+2]) / 4.0f;
        if (capDB[k] - neighborAvg > TONAL_PEAK_DB) {
            Serial.printf("  Peak: %.0f Hz (+%.1f dB)\r\n", k * binHz, capDB[k] - neighborAvg);
            peakCount++;
            k += 3;
        }
    }
    if (peakCount == 0) {
        Serial.println(F("  No tonal peaks in this capture."));
    }

    Serial.printf("[BaselineNR] %d capture(s) stored. Analyzing...\r\n",
        numCaptures);
    Serial.flush();
}

// ============================================================================
// CONSENSUS ANALYSIS — design filters from all stored captures
// ============================================================================
void Mod_BaselineNR::analyzeConsensus() {
    float binHz = SAMPLE_RATE_F / (float)BASELINE_TRAIN_FFT;
    int minAgreement = (int)(numCaptures * CONSENSUS_THRESH + 0.5f);
    if (minAgreement < 1) minAgreement = 1;

    Serial.printf("[BaselineNR] Consensus analysis: %d captures, need %d for agreement.\r\n",
        numCaptures, minAgreement);
    Serial.flush();

    // --- Compute averaged spectrum across all captures ---
    float avgPower[BASELINE_TRAIN_BINS];
    memset(avgPower, 0, sizeof(avgPower));
    for (int c = 0; c < numCaptures; c++) {
        for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
            avgPower[k] += _captureSpectra[c][k];
        }
    }
    float totalPower = 0.0f;
    for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
        avgPower[k] /= (float)numCaptures;
        totalPower += avgPower[k];
    }

    // --- 1. HPF CUTOFF — from averaged spectrum ---
    float cumulative = 0.0f;
    float hpfCutoff = DEFAULT_HPF;
    for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
        cumulative += avgPower[k];
        if (cumulative >= totalPower * 0.90f) {
            hpfCutoff = (k + 1) * binHz;
            break;
        }
    }
    if (hpfCutoff < MIN_HPF) hpfCutoff = MIN_HPF;
    if (hpfCutoff > MAX_HPF) hpfCutoff = MAX_HPF;
    profile.hpfCutoff = hpfCutoff;
    Serial.printf("  HPF cutoff: %.0f Hz (from averaged spectrum)\r\n", hpfCutoff);

    // --- 2. TONAL PEAKS — consensus across captures ---
    struct PeakInfo {
        int bin;
        float prominence;
    };
    static const int MAX_PEAKS_PER = 8;
    PeakInfo capPeaks[BASELINE_MAX_CAPTURES][MAX_PEAKS_PER];
    int capPeakCount[BASELINE_MAX_CAPTURES];

    for (int c = 0; c < numCaptures; c++) {
        capPeakCount[c] = 0;
        float capDB[BASELINE_TRAIN_BINS];
        for (int k = 0; k < BASELINE_TRAIN_BINS; k++) {
            capDB[k] = (_captureSpectra[c][k] > 1e-20f) ? 10.0f * log10f(_captureSpectra[c][k]) : -80.0f;
        }
        // Start scanning above HPF cutoff — at 47Hz/bin, bin 2 = ~94Hz
        int startBin = (int)(hpfCutoff / binHz) + 1;
        if (startBin < 2) startBin = 2;

        for (int k = startBin; k < BASELINE_TRAIN_BINS - 2 && capPeakCount[c] < MAX_PEAKS_PER; k++) {
            float neighborAvg = (capDB[k-2] + capDB[k-1] + capDB[k+1] + capDB[k+2]) / 4.0f;
            float prom = capDB[k] - neighborAvg;
            if (prom > TONAL_PEAK_DB) {
                capPeaks[c][capPeakCount[c]].bin = k;
                capPeaks[c][capPeakCount[c]].prominence = prom;
                capPeakCount[c]++;
                k += 2;  // Skip past peak (tighter at higher resolution)
            }
        }
    }

    // Find consensus peaks
    profile.numNotches = 0;
    bool usedBin[BASELINE_TRAIN_BINS];
    memset(usedBin, 0, sizeof(usedBin));

    for (int c = 0; c < numCaptures; c++) {
        for (int p = 0; p < capPeakCount[c]; p++) {
            int bin = capPeaks[c][p].bin;
            if (usedBin[bin]) continue;

            // Count how many captures have a peak at bin ±1
            int agreementCount = 0;
            float freqSum = 0.0f;
            float maxProm = 0.0f;
            for (int c2 = 0; c2 < numCaptures; c2++) {
                for (int p2 = 0; p2 < capPeakCount[c2]; p2++) {
                    int b2 = capPeaks[c2][p2].bin;
                    if (abs(b2 - bin) <= 1) {
                        agreementCount++;
                        // Use parabolic interpolation for sub-bin precision
                        float peakFreq = b2 * binHz;
                        freqSum += peakFreq;
                        if (capPeaks[c2][p2].prominence > maxProm)
                            maxProm = capPeaks[c2][p2].prominence;
                        break;
                    }
                }
            }

            // Mark this bin (and neighbors) as checked
            for (int b = bin - 1; b <= bin + 1 && b < BASELINE_TRAIN_BINS; b++) {
                if (b >= 0) usedBin[b] = true;
            }

            if (agreementCount >= minAgreement && profile.numNotches < BASELINE_MAX_NOTCHES) {
                float avgFreq = freqSum / agreementCount;
                profile.notchFreqs[profile.numNotches] = avgFreq;
                profile.numNotches++;
                Serial.printf("  Notch %d: %.0f Hz (%.1f dB, %d/%d captures agree)\r\n",
                    profile.numNotches, avgFreq, maxProm, agreementCount, numCaptures);
            }
        }
    }

    if (profile.numNotches == 0) {
        Serial.println(F("  No consensus tonal peaks."));
    }

    // --- 3. SPECTRAL TILT — from averaged spectrum ---
    float lowBandPower = 0.0f;
    int lowCount = 0;
    int loStart = (int)(hpfCutoff / binHz);
    int loEnd = (int)(300.0f / binHz);
    for (int k = loStart; k <= loEnd && k < BASELINE_TRAIN_BINS; k++) {
        lowBandPower += avgPower[k];
        lowCount++;
    }

    float midBandPower = 0.0f;
    int midCount = 0;
    int midStart = (int)(1000.0f / binHz);
    int midEnd = (int)(4000.0f / binHz);
    for (int k = midStart; k <= midEnd && k < BASELINE_TRAIN_BINS; k++) {
        midBandPower += avgPower[k];
        midCount++;
    }

    profile.shelfFreq = SHELF_FREQ;
    profile.shelfGainDB = 0.0f;

    if (lowCount > 0 && midCount > 0) {
        float lowAvgDB = 10.0f * log10f((lowBandPower / lowCount) + 1e-20f);
        float midAvgDB = 10.0f * log10f((midBandPower / midCount) + 1e-20f);
        float tilt = lowAvgDB - midAvgDB;

        if (tilt > MIN_SHELF_TILT_DB) {
            profile.shelfGainDB = -tilt;
            if (profile.shelfGainDB < MAX_SHELF_CUT_DB) profile.shelfGainDB = MAX_SHELF_CUT_DB;
            Serial.printf("  Low shelf: %.1f dB at %.0f Hz (tilt was %.1f dB)\r\n",
                profile.shelfGainDB, profile.shelfFreq, tilt);
        } else {
            Serial.println(F("  No significant spectral tilt."));
        }
    }
}

// ============================================================================
// TRAINING — FINISH (consensus analysis → design filters)
// ============================================================================
void Mod_BaselineNR::finishTraining() {
    if (numCaptures == 0) {
        Serial.println(F("[BaselineNR] No captures to analyze. Run 'train baseline' first."));
        return;
    }

    Serial.printf("[BaselineNR] Analyzing %d capture(s)...\r\n", numCaptures);
    Serial.flush();

    analyzeConsensus();

    // Apply the new filter bank
    computeFiltersFromProfile();
    profileValid = true;

    Serial.println(F("[BaselineNR] Filter bank designed and active."));
    Serial.flush();
    ConfigStore::markDirty();
}

// ============================================================================
// UPDATE — called every 128 samples
// ============================================================================
void Mod_BaselineNR::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    // During capture: feed samples to FFT accumulator AND pass audio through
    if (capturing) {
        for (int i = 0; i < block->length; i++) {
            _fftInputBuf[fftInputPos++] = block->data[i];
            if (fftInputPos >= BASELINE_TRAIN_FFT) {
                // Run FFT on this frame and accumulate power
                for (int j = 0; j < BASELINE_TRAIN_FFT; j++) {
                    _fftWork[j] = _fftInputBuf[j] * _fftWindow[j];
                }
                arm_rfft_fast_f32(&fftInst, _fftWork, _fftWork, 0);

                // Accumulate power spectrum
                _captureAccum[0] += _fftWork[0] * _fftWork[0];  // DC
                for (int k = 1; k < BASELINE_TRAIN_BINS; k++) {
                    float re = _fftWork[k * 2];
                    float im = _fftWork[k * 2 + 1];
                    _captureAccum[k] += re * re + im * im;
                }
                captureFrames++;

                // Shift buffer for 50% overlap
                memmove(_fftInputBuf, _fftInputBuf + BASELINE_TRAIN_HOP,
                        BASELINE_TRAIN_HOP * sizeof(float));
                fftInputPos = BASELINE_TRAIN_HOP;
            }
        }
    }

    // If disabled and not capturing, pure passthrough
    if (!enabled && !capturing) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    // Initialize filters on first run if not yet done
    if (!filtersInit) {
        if (profileValid) {
            computeFiltersFromProfile();
        } else {
            loadDefaults();
        }
    }

    // Apply filter bank
    if (enabled) {
        for (int i = 0; i < block->length; i++) {
            float x = block->data[i];

            // 1. 4th-order Butterworth HPF
            float hp = processBiquad(hpf1, x);
            hp = processBiquad(hpf2, hp);

            // 2. Notch filters
            float notched = hp;
            for (int n = 0; n < profile.numNotches; n++) {
                notched = processBiquad(notches[n], notched);
            }

            // 3. Low shelf
            float out = processBiquad(lowShelf, notched);

            block->data[i] = out;
        }
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_BaselineNR* _self = nullptr;
static uint32_t _captureStart = 0;

static void cmdTrainBaseline(const char* args) {
    (void)args;
    if (!_self) return;
    _self->startCapture();
    _captureStart = millis();
}

static void cmdBaselineStatus(const char* args) {
    (void)args;
    if (!_self) return;
    Serial.printf("[BaselineNR] %s  Profile: %s  Captures: %d\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->profileValid ? "TRAINED" : "defaults",
        _self->numCaptures);
    Serial.flush();
    Serial.printf("  HPF: %.0f Hz (4th-order Butterworth)\r\n", _self->profile.hpfCutoff);
    if (_self->profile.numNotches > 0) {
        for (int i = 0; i < _self->profile.numNotches; i++) {
            Serial.printf("  Notch %d: %.0f Hz (Q=%.0f)\r\n",
                i + 1, _self->profile.notchFreqs[i], 8.0f);
        }
    } else {
        Serial.println(F("  No notch filters."));
    }
    if (fabsf(_self->profile.shelfGainDB) > 0.5f) {
        Serial.printf("  Low shelf: %.1f dB at %.0f Hz\r\n",
            _self->profile.shelfGainDB, _self->profile.shelfFreq);
    } else {
        Serial.println(F("  No shelf correction."));
    }
    Serial.flush();
}

// Called from main loop()
void baselineNR_poll() {
    if (_self && _self->isCapturing() && (millis() - _captureStart >= 3000)) {
        _self->storeCapture();
        _self->finishTraining();
    }
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const Mod_BaselineNR::Profile DEF_PROFILE = {
    80.0f,      // hpfCutoff
    0,          // numNotches
    {0, 0, 0},  // notchFreqs
    300.0f,     // shelfFreq
    0.0f        // shelfGainDB
};
static const bool DEF_VALID = false;

static const ModuleCommand baselineCmds[] = {
    { "train baseline",  "train baseline     Capture 3 sec noise, design filters",   cmdTrainBaseline },
    { "baseline status", "baseline status    Show filter chain & capture count",      cmdBaselineStatus },
};

static ModuleSetting baselineSettings[] = {
    { 0, nullptr, sizeof(bool),                          &DEF_VALID   },
    { 0, nullptr, sizeof(Mod_BaselineNR::Profile),       &DEF_PROFILE },
};

static ModuleInfo baselineInfo = {
    "BaselineNR", "baseline", nullptr,
    baselineCmds, 2,
    baselineSettings, 2
};

const ModuleInfo& Mod_BaselineNR::getModuleInfo() {
    _self = this;
    baselineInfo.enabledPtr = &enabled;
    baselineSettings[0].valuePtr = &profileValid;
    baselineSettings[1].valuePtr = &profile;
    return baselineInfo;
}
