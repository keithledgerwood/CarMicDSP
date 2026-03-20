// Mod_AdaptiveNR.cpp — Adaptive notch filter bank
//
// Captures noise spectra during quiet periods, finds persistent tonal peaks
// via consensus analysis, and deploys smooth-tracking notch filters.
#include "Mod_AdaptiveNR.h"
#include "RecordTap_F32.h"
#include <math.h>
#include <string.h>

// ============================================================================
// LARGE BUFFERS — placed in DMAMEM (RAM2) to free RAM1 for stack
// Single-instance module, so file-scope statics are safe.
// ============================================================================
static DMAMEM float _fftWindow[ADAPT_FFT_SIZE];
static DMAMEM float _fftWork[ADAPT_FFT_SIZE * 2];
static DMAMEM float _fftInputBuf[ADAPT_FFT_SIZE];
static DMAMEM float _captureAccum[ADAPT_FFT_BINS];
static DMAMEM float _spectraHistory[ADAPT_HISTORY][ADAPT_NUM_BINS];

// ============================================================================
// FFT INIT
// ============================================================================
void Mod_AdaptiveNR::initFFT() {
    arm_rfft_fast_init_f32(&fftInst, ADAPT_FFT_SIZE);
    for (int i = 0; i < ADAPT_FFT_SIZE; i++) {
        float hann = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (float)(ADAPT_FFT_SIZE - 1)));
        _fftWindow[i] = sqrtf(hann);
    }
    fftInitDone = true;
}

// ============================================================================
// NOTCH DESIGN (Audio EQ Cookbook)
// ============================================================================
void Mod_AdaptiveNR::designNotch(Biquad* bq, float freq, float Q, float fs) {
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
    // Preserve filter state — don't reset x1/x2/y1/y2
}

// ============================================================================
// PARABOLIC INTERPOLATION — sub-bin frequency precision
//
// Given dB magnitudes at bins [peak-1, peak, peak+1], returns fractional
// bin offset from the center bin. Typical precision: ~10-15 Hz from
// a 47 Hz/bin FFT.
// ============================================================================
float Mod_AdaptiveNR::parabolicInterp(float alpha, float beta, float gamma) {
    float denom = alpha - 2.0f * beta + gamma;
    if (fabsf(denom) < 1e-10f) return 0.0f;
    return 0.5f * (alpha - gamma) / denom;
}

// ============================================================================
// ACCUMULATION — start/stop
// ============================================================================
void Mod_AdaptiveNR::startAccumulation() {
    if (!fftInitDone) initFFT();
    memset(_captureAccum, 0, sizeof(_captureAccum));
    fftInputPos = 0;
    captureFrames = 0;
    vadTriggered = false;
    accumComplete = false;
    accumulating = true;
}

// ============================================================================
// STORE AND ANALYZE — called from poll() when accumulation completes cleanly
// ============================================================================
void Mod_AdaptiveNR::storeAndAnalyze() {
    if (captureFrames == 0) return;

    // Average the accumulated power spectrum and store analysis range
    for (int k = 0; k < ADAPT_NUM_BINS; k++) {
        int bin = k + ADAPT_LO_BIN;
        _spectraHistory[historyWriteIdx][k] = _captureAccum[bin] / (float)captureFrames;
    }

    // Monitor: dump this capture's spectrum peaks
    if (monitorEnabled) {
        float specDB[ADAPT_NUM_BINS];
        for (int k = 0; k < ADAPT_NUM_BINS; k++) {
            specDB[k] = (_spectraHistory[historyWriteIdx][k] > 1e-20f)
                ? 10.0f * log10f(_spectraHistory[historyWriteIdx][k]) : -80.0f;
        }
        Serial.println(F("[AdaptiveNR] Latest capture spectrum (analysis range):"));
        // Dump all bins
        for (int k = 0; k < ADAPT_NUM_BINS; k++) {
            float freq = (k + ADAPT_LO_BIN) * BIN_HZ;
            Serial.printf("  %7.1f Hz: %6.1f dB", freq, specDB[k]);
            // Flag peaks inline
            if (k >= 2 && k < ADAPT_NUM_BINS - 2) {
                float neighborAvg = (specDB[k-2] + specDB[k-1] + specDB[k+1] + specDB[k+2]) / 4.0f;
                float prom = specDB[k] - neighborAvg;
                if (prom > 3.0f) {
                    Serial.printf("  [+%.1f%s]", prom, prom > PEAK_DB ? " PEAK" : "");
                }
            }
            Serial.println();
        }
        Serial.flush();
    }

    historyWriteIdx = (historyWriteIdx + 1) % ADAPT_HISTORY;
    if (historyCount < ADAPT_HISTORY) historyCount++;

    // Run consensus analysis and update notch targets
    findConsensusPeaks();
    detectHarmonics();
    updateNotchTargets();
}

// ============================================================================
// FIND CONSENSUS PEAKS — scan all stored spectra for persistent tonal peaks
// ============================================================================
void Mod_AdaptiveNR::findConsensusPeaks() {
    if (historyCount < 2) return;

    int minAgreement = (int)(historyCount * CONSENSUS_THRESH + 0.5f);
    if (minAgreement < 2) minAgreement = 2;

    // For each spectrum in history, find peaks (store up to 8 per spectrum)
    struct PeakInfo { int bin; float prominence; float interpOffset; };
    static const int MAX_PER = 8;
    PeakInfo capPeaks[ADAPT_HISTORY][MAX_PER];
    int capPeakCount[ADAPT_HISTORY];

    for (int s = 0; s < historyCount; s++) {
        capPeakCount[s] = 0;
        float specDB[ADAPT_NUM_BINS];
        for (int k = 0; k < ADAPT_NUM_BINS; k++) {
            specDB[k] = (_spectraHistory[s][k] > 1e-20f)
                ? 10.0f * log10f(_spectraHistory[s][k]) : -80.0f;
        }

        for (int k = 2; k < ADAPT_NUM_BINS - 2 && capPeakCount[s] < MAX_PER; k++) {
            float neighborAvg = (specDB[k-2] + specDB[k-1] + specDB[k+1] + specDB[k+2]) / 4.0f;
            float prom = specDB[k] - neighborAvg;
            if (prom > PEAK_DB && specDB[k] > specDB[k-1] && specDB[k] > specDB[k+1]) {
                float interp = parabolicInterp(specDB[k-1], specDB[k], specDB[k+1]);
                capPeaks[s][capPeakCount[s]].bin = k;
                capPeaks[s][capPeakCount[s]].prominence = prom;
                capPeaks[s][capPeakCount[s]].interpOffset = interp;
                capPeakCount[s]++;
                k += 2;  // Skip past peak
            }
        }
    }

    // Find consensus: for each unique peak, count agreement across spectra
    struct ConsensusPeak {
        float freq;
        float prominence;
        int   agreementCount;
    };
    ConsensusPeak consensus[16];
    int numConsensus = 0;
    bool checkedBin[ADAPT_NUM_BINS];
    memset(checkedBin, 0, sizeof(checkedBin));

    for (int s = 0; s < historyCount; s++) {
        for (int p = 0; p < capPeakCount[s]; p++) {
            int bin = capPeaks[s][p].bin;
            if (checkedBin[bin]) continue;

            // Count how many spectra have a peak at bin ±1
            int agreement = 0;
            float freqSum = 0.0f;
            float maxProm = 0.0f;

            for (int s2 = 0; s2 < historyCount; s2++) {
                for (int p2 = 0; p2 < capPeakCount[s2]; p2++) {
                    if (abs(capPeaks[s2][p2].bin - bin) <= 1) {
                        agreement++;
                        // Precise frequency from bin + parabolic offset
                        float preciseFreq = (capPeaks[s2][p2].bin + ADAPT_LO_BIN +
                                             capPeaks[s2][p2].interpOffset) * BIN_HZ;
                        freqSum += preciseFreq;
                        if (capPeaks[s2][p2].prominence > maxProm)
                            maxProm = capPeaks[s2][p2].prominence;
                        break;  // One match per spectrum
                    }
                }
            }

            // Mark checked
            for (int b = bin - 1; b <= bin + 1 && b < ADAPT_NUM_BINS; b++) {
                if (b >= 0) checkedBin[b] = true;
            }

            if (numConsensus < 16) {
                consensus[numConsensus].freq = freqSum / agreement;
                consensus[numConsensus].prominence = maxProm;
                consensus[numConsensus].agreementCount = agreement;
                numConsensus++;
            }
        }
    }

    // Sort by agreement * prominence (most reliable first)
    for (int i = 0; i < numConsensus - 1; i++) {
        for (int j = i + 1; j < numConsensus; j++) {
            float scoreI = consensus[i].agreementCount * consensus[i].prominence;
            float scoreJ = consensus[j].agreementCount * consensus[j].prominence;
            if (scoreJ > scoreI) {
                ConsensusPeak tmp = consensus[i];
                consensus[i] = consensus[j];
                consensus[j] = tmp;
            }
        }
    }

    // Update notch targets — top consensus peaks that meet threshold
    numActiveNotches = 0;

    // Monitor: dump per-spectrum peak counts and consensus results
    if (monitorEnabled) {
        Serial.printf("[AdaptiveNR] Consensus: %d history, need %d agreement, found %d candidates\r\n",
            historyCount, minAgreement, numConsensus);
        for (int s = 0; s < historyCount; s++) {
            Serial.printf("  Spectrum %d: %d peaks", s, capPeakCount[s]);
            for (int p = 0; p < capPeakCount[s]; p++) {
                float freq = (capPeaks[s][p].bin + ADAPT_LO_BIN + capPeaks[s][p].interpOffset) * BIN_HZ;
                Serial.printf("  %.0fHz(+%.1f)", freq, capPeaks[s][p].prominence);
            }
            Serial.println();
        }
        if (numConsensus > 0) {
            Serial.println(F("  Consensus peaks:"));
            for (int i = 0; i < numConsensus; i++) {
                bool passes = consensus[i].agreementCount >= minAgreement;
                Serial.printf("    %.0f Hz: +%.1fdB  agree=%d/%d %s\r\n",
                    consensus[i].freq, consensus[i].prominence,
                    consensus[i].agreementCount, historyCount,
                    passes ? "PASS" : "fail");
            }
        } else {
            Serial.println(F("  No consensus candidates found."));
        }
        Serial.flush();
    }

    for (int i = 0; i < numConsensus && numActiveNotches < ADAPT_MAX_NOTCHES; i++) {
        if (consensus[i].agreementCount >= minAgreement) {
            float conf = (float)consensus[i].agreementCount / (float)historyCount;

            // Check if an existing notch is already near this frequency
            bool matched = false;
            for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
                if (notches[n].active && fabsf(notches[n].currentFreq - consensus[i].freq) < BIN_HZ * 2) {
                    // Update existing notch target
                    notches[n].targetFreq = consensus[i].freq;
                    notches[n].confidence = conf;
                    matched = true;
                    numActiveNotches++;
                    break;
                }
            }

            if (!matched) {
                // Find an empty slot
                for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
                    if (!notches[n].active) {
                        notches[n].active = true;
                        notches[n].targetFreq = consensus[i].freq;
                        notches[n].currentFreq = consensus[i].freq;
                        notches[n].confidence = conf;
                        notches[n].gainEnvelope = 0.0f;  // Will fade in
                        notches[n].designedFreq = 0.0f;  // Force redesign
                        memset(&notches[n].bq, 0, sizeof(Biquad));
                        numActiveNotches++;
                        break;
                    }
                }
            }
        }
    }

    // Fade out notches that lost consensus
    for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
        if (!notches[n].active) continue;
        bool stillValid = false;
        for (int i = 0; i < numConsensus; i++) {
            if (consensus[i].agreementCount >= minAgreement &&
                fabsf(notches[n].targetFreq - consensus[i].freq) < BIN_HZ * 2) {
                stillValid = true;
                break;
            }
        }
        if (!stillValid) {
            notches[n].confidence = 0.0f;  // Will fade out via envelope
        }
    }

    // Update public status
    for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
        notchStatus[n].active = notches[n].active;
        notchStatus[n].targetFreq = notches[n].targetFreq;
        notchStatus[n].currentFreq = notches[n].currentFreq;
        notchStatus[n].confidence = notches[n].confidence;
        notchStatus[n].gainEnvelope = notches[n].gainEnvelope;
    }
}

// ============================================================================
// DETECT HARMONICS — group consensus peaks by harmonic relationships
// ============================================================================
void Mod_AdaptiveNR::detectHarmonics() {
    numHarmonicGroups = 0;

    // Collect active notch frequencies
    float freqs[ADAPT_MAX_NOTCHES];
    int nf = 0;
    for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
        if (notches[n].active && notches[n].confidence > 0.0f) {
            freqs[nf++] = notches[n].targetFreq;
        }
    }
    if (nf < 2) return;

    // Sort frequencies
    for (int i = 0; i < nf - 1; i++) {
        for (int j = i + 1; j < nf; j++) {
            if (freqs[j] < freqs[i]) { float t = freqs[i]; freqs[i] = freqs[j]; freqs[j] = t; }
        }
    }

    // Check pairs for harmonic relationships
    bool used[ADAPT_MAX_NOTCHES];
    memset(used, 0, sizeof(used));

    for (int i = 0; i < nf && numHarmonicGroups < 4; i++) {
        if (used[i]) continue;

        // Try this frequency as a fundamental candidate
        float fund = freqs[i];
        int harmonicCount = 1;
        used[i] = true;

        for (int j = i + 1; j < nf; j++) {
            if (used[j]) continue;
            float ratio = freqs[j] / fund;
            float nearest = roundf(ratio);
            if (nearest >= 2.0f && nearest <= 8.0f) {
                float error = fabsf(ratio - nearest) / nearest;
                if (error < HARMONIC_TOL) {
                    harmonicCount++;
                    used[j] = true;
                }
            }
        }

        if (harmonicCount >= 2) {
            harmonicGroups[numHarmonicGroups].fundamental = fund;
            harmonicGroups[numHarmonicGroups].numHarmonics = harmonicCount;
            numHarmonicGroups++;
        }
    }
}

// ============================================================================
// UPDATE NOTCH TARGETS — smooth frequency tracking and redesign
// Called from storeAndAnalyze (in poll context, not ISR)
// ============================================================================
void Mod_AdaptiveNR::updateNotchTargets() {
    for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
        if (!notches[n].active) continue;

        // Smooth frequency tracking toward target
        notches[n].currentFreq += (notches[n].targetFreq - notches[n].currentFreq) * FREQ_SMOOTH;

        // Redesign biquad if frequency drifted enough
        if (fabsf(notches[n].currentFreq - notches[n].designedFreq) > FREQ_REDESIGN_HZ) {
            designNotch(&notches[n].bq, notches[n].currentFreq, NOTCH_Q, SAMPLE_RATE_F);
            notches[n].designedFreq = notches[n].currentFreq;
        }
    }
}

// ============================================================================
// UPDATE — called every 128 samples from ISR
// ============================================================================
void Mod_AdaptiveNR::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    // --- Accumulation for spectral analysis (when active) ---
    if (accumulating) {
        // Check VAD on every block
        if (vadPtr && *vadPtr > VAD_REJECT_THRESH) {
            vadTriggered = true;
        }

        for (int i = 0; i < block->length; i++) {
            _fftInputBuf[fftInputPos++] = block->data[i];
            if (fftInputPos >= ADAPT_FFT_SIZE) {
                // Run FFT and accumulate power
                for (int j = 0; j < ADAPT_FFT_SIZE; j++) {
                    _fftWork[j] = _fftInputBuf[j] * _fftWindow[j];
                }
                arm_rfft_fast_f32(&fftInst, _fftWork, _fftWork, 0);

                _captureAccum[0] += _fftWork[0] * _fftWork[0];
                for (int k = 1; k < ADAPT_FFT_BINS; k++) {
                    float re = _fftWork[k * 2];
                    float im = _fftWork[k * 2 + 1];
                    _captureAccum[k] += re * re + im * im;
                }
                captureFrames++;

                // 50% overlap
                memmove(_fftInputBuf, _fftInputBuf + ADAPT_FFT_HOP,
                        ADAPT_FFT_HOP * sizeof(float));
                fftInputPos = ADAPT_FFT_HOP;

                if (captureFrames >= TARGET_CAPTURE_FRAMES) {
                    accumComplete = true;
                }
            }
        }
    }

    // --- Apply adaptive notch filters ---
    if (!enabled) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    for (int i = 0; i < block->length; i++) {
        float x = block->data[i];
        float out = x;

        for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
            if (!notches[n].active) continue;

            float env = notches[n].gainEnvelope;
            if (env < 0.001f) continue;  // Skip negligible notches

            // Apply notch and blend based on envelope
            float notched = notches[n].bq.b0 * out
                          + notches[n].bq.b1 * notches[n].bq.x1
                          + notches[n].bq.b2 * notches[n].bq.x2
                          - notches[n].bq.a1 * notches[n].bq.y1
                          - notches[n].bq.a2 * notches[n].bq.y2;
            notches[n].bq.x2 = notches[n].bq.x1;
            notches[n].bq.x1 = out;
            notches[n].bq.y2 = notches[n].bq.y1;
            notches[n].bq.y1 = notched;

            // Blend: 0=passthrough, 1=full notch
            out = out + env * (notched - out);

            // Smooth envelope toward target
            float targetEnv = notches[n].confidence > 0.0f ? 1.0f : 0.0f;
            if (targetEnv > env) {
                env += ENV_ATTACK;
                if (env > targetEnv) env = targetEnv;
            } else {
                env -= ENV_RELEASE;
                if (env < 0.0f) env = 0.0f;
            }
            notches[n].gainEnvelope = env;

            // Deactivate fully faded-out notches
            if (env <= 0.0f && notches[n].confidence <= 0.0f) {
                notches[n].active = false;
            }
        }

        block->data[i] = out;
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_AdaptiveNR* _self = nullptr;

static void cmdAdaptiveStatus(const char* args) {
    (void)args;
    if (!_self) return;

    float vad = _self->getVadProb();
    Serial.printf("[AdaptiveNR] %s  History: %d/%d  VAD: %.2f\r\n",
        _self->enabled ? "ON" : "OFF", _self->historyCount, ADAPT_HISTORY, vad);

    int active = 0;
    for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
        if (_self->notchStatus[n].active) {
            active++;
            Serial.printf("  Notch %d: %.1f Hz (tracking %.1f Hz) conf=%.0f%% env=%.2f\r\n",
                n + 1,
                _self->notchStatus[n].targetFreq,
                _self->notchStatus[n].currentFreq,
                _self->notchStatus[n].confidence * 100.0f,
                _self->notchStatus[n].gainEnvelope);
        }
    }
    if (active == 0) {
        Serial.println(F("  No active notches."));
    }

    if (_self->numHarmonicGroups > 0) {
        Serial.println(F("  Harmonic groups:"));
        for (int g = 0; g < _self->numHarmonicGroups; g++) {
            Serial.printf("    Fundamental ~%.0f Hz (%d harmonics)\r\n",
                _self->harmonicGroups[g].fundamental,
                _self->harmonicGroups[g].numHarmonics);
        }
    }

    Serial.flush();
}

static void cmdAdaptiveClear(const char* args) {
    (void)args;
    if (!_self) return;
    _self->clearState();
    Serial.println(F("[AdaptiveNR] History and notches cleared."));
    Serial.flush();
}

static void cmdAdaptiveMonitor(const char* args) {
    (void)args;
    if (!_self) return;
    _self->monitorEnabled = !_self->monitorEnabled;
    Serial.printf("[AdaptiveNR] Monitor %s\r\n", _self->monitorEnabled ? "ON" : "OFF");
    Serial.flush();
}

// ============================================================================
// PUBLIC METHODS FOR POLL/COMMAND ACCESS
// ============================================================================
void Mod_AdaptiveNR::clearState() {
    historyCount = 0;
    historyWriteIdx = 0;
    memset(_spectraHistory, 0, sizeof(_spectraHistory));
    for (int n = 0; n < ADAPT_MAX_NOTCHES; n++) {
        notches[n].active = false;
        notches[n].confidence = 0.0f;
        notches[n].gainEnvelope = 0.0f;
    }
    numActiveNotches = 0;
    numHarmonicGroups = 0;
}

void Mod_AdaptiveNR::poll() {
    uint32_t now = millis();

    // Handle completed accumulation
    if (accumComplete) {
        accumulating = false;
        accumComplete = false;

        if (vadTriggered) {
            // Speech detected during capture — discard
            if (monitorEnabled) {
                Serial.printf("[AdaptiveNR] Capture DISCARDED (VAD triggered during capture, %u frames)\r\n",
                    (unsigned)captureFrames);
                Serial.flush();
            }
            nextSampleMs = now + RETRY_INTERVAL_MS;
            vadTriggered = false;
        } else {
            if (monitorEnabled) {
                Serial.printf("[AdaptiveNR] Capture OK (%u frames). Analyzing...\r\n",
                    (unsigned)captureFrames);
                Serial.flush();
            }
            storeAndAnalyze();
            nextSampleMs = now + SAMPLE_INTERVAL_MS;
        }
    }

    // Start new capture when timer expires
    if (!accumulating && enabled && now >= nextSampleMs) {
        float vad = vadPtr ? *vadPtr : 0.0f;
        if (!vadPtr || vad < VAD_START_THRESH) {
            if (monitorEnabled) {
                Serial.printf("[AdaptiveNR] Starting capture (VAD=%.2f)\r\n", vad);
                Serial.flush();
            }
            startAccumulation();
        } else {
            if (monitorEnabled) {
                Serial.printf("[AdaptiveNR] Capture DEFERRED (VAD=%.2f >= %.2f)\r\n",
                    vad, VAD_START_THRESH);
                Serial.flush();
            }
            nextSampleMs = now + RETRY_INTERVAL_MS;
        }
    }
}

// Called from main loop()
void adaptiveNR_poll() {
    if (_self) _self->poll();
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const ModuleCommand adaptCmds[] = {
    { "adaptive status",  "adaptive status    Show tracked notches & harmonics",   cmdAdaptiveStatus  },
    { "adaptive clear",   "adaptive clear     Reset history and notches",          cmdAdaptiveClear   },
    { "adaptive monitor", "adaptive monitor   Toggle capture/analysis logging",    cmdAdaptiveMonitor },
};

static ModuleInfo adaptInfo = {
    "AdaptiveNR", "adaptive", nullptr,
    adaptCmds, 3,
    nullptr, 0   // No EEPROM — purely in RAM
};

const ModuleInfo& Mod_AdaptiveNR::getModuleInfo() {
    _self = this;
    adaptInfo.enabledPtr = &enabled;
    return adaptInfo;
}
