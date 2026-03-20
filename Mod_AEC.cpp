// Mod_AEC.cpp — AEC with delay compensation + calibration
//
// Measured echo path: 175ms delay, -5dB loss, 30ms tail, inverted polarity
// Pre-delay line compensates the bulk delay. Short NLMS catches the tail.
#include "Mod_AEC.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <SD.h>
#include <math.h>
#include <string.h>

// ============================================================================
// LARGE BUFFERS — DMAMEM (RAM2)
// ============================================================================
// Delay line: 9600 samples = 200ms at 48kHz
static DMAMEM float _delayLine[AEC_DELAY_MAX];

// NLMS filter: 15 partitions (was 40)
static DMAMEM float _refHistory[AEC_NUM_PARTS][AEC_FFT_SIZE];
static DMAMEM float _filterW[AEC_NUM_PARTS][AEC_FFT_SIZE];
static DMAMEM float _echoFFT[AEC_FFT_SIZE];
static DMAMEM float _echoTime[AEC_FFT_SIZE];
static DMAMEM float _errFFT[AEC_FFT_SIZE];
static DMAMEM float _fftWork[AEC_FFT_SIZE];

// Calibration buffers
static DMAMEM float _calSrr[AEC_BINS];
static DMAMEM float _calSxr[AEC_FFT_SIZE];
static DMAMEM float _corrFilter[AEC_FFT_SIZE];

// ============================================================================
// INIT
// ============================================================================
void Mod_AEC::initFFT() {
    arm_rfft_fast_init_f32(&fftInst, AEC_FFT_SIZE);
    memset(micOlap, 0, sizeof(micOlap));
    memset(refOlap, 0, sizeof(refOlap));
    memset(_delayLine, 0, sizeof(_delayLine));
    memset(_refHistory, 0, sizeof(_refHistory));
    memset(_filterW, 0, sizeof(_filterW));
    memset(partitionPower, 0, sizeof(partitionPower));
    // Only clear correction filter if no calibration loaded from SD
    if (!calibrated) {
        memset(_corrFilter, 0, sizeof(_corrFilter));
    }
    delayWritePos = 0;
    delayLineFull = false;
    refWriteIdx = 0;
    smoothMicPow = 0.0f;
    smoothErrPow = 0.0f;
    errNoiseFloor = 1e-6f;
    smoothRefPow  = 0.0f;
    memset(smoothRefSpec, 0, sizeof(smoothRefSpec));
    smoothSuppGain = 1.0f;
    peakERLE = 0.0f;
    fftInitDone = true;
    // NOTE: loadCalibration() must be called from setup/loop context,
    // NOT from here — initFFT runs in audio ISR via update().
}

void Mod_AEC::resetFilter() {
    memset(_filterW, 0, sizeof(_filterW));
    memset(partitionPower, 0, sizeof(partitionPower));
    smoothMicPow = 0.0f;
    smoothErrPow = 0.0f;
    echoReturnLoss = 0.0f;
    peakERLE = 0.0f;
    filterConverged = false;
}

// ============================================================================
// CALIBRATION PERSISTENCE — save/load correction filter to SD card
// ============================================================================
static const char* AEC_CAL_FILE = "AEC_CAL.BIN";

void Mod_AEC::saveCalibration() {
    if (SD.exists(AEC_CAL_FILE)) SD.remove(AEC_CAL_FILE);
    File f = SD.open(AEC_CAL_FILE, FILE_WRITE);
    if (!f) {
        Serial.println(F("[AEC-CAL] WARNING: Failed to save calibration to SD."));
        return;
    }
    f.write((const uint8_t*)_corrFilter, sizeof(_corrFilter));
    f.close();
    Serial.printf("[AEC-CAL] Saved correction filter to %s (%d bytes)\r\n",
        AEC_CAL_FILE, (int)sizeof(_corrFilter));
}

void Mod_AEC::loadCalibration() {
    if (!SD.exists(AEC_CAL_FILE)) return;

    File f = SD.open(AEC_CAL_FILE);
    if (!f) return;

    size_t expected = sizeof(_corrFilter);
    if (f.size() != expected) {
        Serial.printf("[AEC-CAL] Calibration file size mismatch (%u vs %u). Ignoring.\r\n",
            (unsigned)f.size(), (unsigned)expected);
        f.close();
        return;
    }

    f.read((uint8_t*)_corrFilter, expected);
    f.close();
    calibrated = true;
    Serial.printf("[AEC-CAL] Loaded correction filter from %s\r\n", AEC_CAL_FILE);
}

// ============================================================================
// START CALIBRATION
// ============================================================================
void Mod_AEC::startCalibration() {
    if (!fftInitDone) initFFT();
    memset(_calSrr, 0, sizeof(_calSrr));
    memset(_calSxr, 0, sizeof(_calSxr));
    calFrameCount = 0;
    calStartMs = millis();
    calibrating = true;
    Serial.println(F("[AEC-CAL] Calibration started. Play noise through CarPlay now."));
    Serial.printf("[AEC-CAL] Pre-delay: %d samples (%.1f ms)\r\n",
        preDelaySamples, preDelaySamples * 1000.0f / SAMPLE_RATE);
    Serial.println(F("[AEC-CAL] Capturing for 10 seconds..."));
    Serial.flush();
}

// ============================================================================
// APPLY CORRECTION FILTER TO REFERENCE FFT
// Magnitude-only spectral shaping. NLMS learns polarity on its own —
// echo polarity can change between sessions (head unit settings, volume).
// ============================================================================
void Mod_AEC::applyCorrection(float* refFFT) {
    if (!calibrated) return;

    // DC and Nyquist
    refFFT[0] *= _corrFilter[0];
    refFFT[1] *= _corrFilter[1];

    // Complex bins: magnitude-only scale
    for (int k = 2; k < AEC_FFT_SIZE; k += 2) {
        float corrMag = _corrFilter[k];  // imag is 0
        refFFT[k]     *= corrMag;
        refFFT[k + 1] *= corrMag;
    }
}

// ============================================================================
// RESIDUAL ECHO SUPPRESSION — per-bin Wiener-like suppression
//
// The reference spectrum in _refHistory has ALREADY been shaped by H(f)
// via applyCorrection(), so it approximates the echo spectral envelope.
// An overestimation factor (RES_OVER_EST) ensures aggressive suppression
// of residual echo that NLMS couldn't cancel (nonlinearities, adaptation lag).
// ============================================================================
void Mod_AEC::applyResidualSuppression(float* fftData, bool refActive) {
    // Update smoothed reference spectrum from corrected delayed ref
    const float* refSpec = _refHistory[refWriteIdx];

    for (int k = 0; k < AEC_BINS; k++) {
        float refMag2;
        if (k == 0) {
            refMag2 = refSpec[0] * refSpec[0];
        } else {
            refMag2 = refSpec[k*2] * refSpec[k*2] + refSpec[k*2+1] * refSpec[k*2+1];
        }
        smoothRefSpec[k] = RES_SPEC_SMOOTH * smoothRefSpec[k]
                         + (1.0f - RES_SPEC_SMOOTH) * refMag2;
    }

    if (!refActive) {
        // Fade gain back to unity — no suppression when ref is silent
        smoothSuppGain += (1.0f - smoothSuppGain) * (1.0f - RES_GAIN_SMOOTH);
        lastSuppGain = smoothSuppGain;
        fftData[0] *= smoothSuppGain;
        fftData[1] *= smoothSuppGain;
        for (int k = 2; k < AEC_FFT_SIZE; k++) {
            fftData[k] *= smoothSuppGain;
        }
        return;
    }

    float suppFloor = powf(10.0f, RES_MAX_SUPP_DB / 20.0f);
    float totalGain = 0.0f;
    int gainCount = 0;

    // DC
    {
        float errMag2 = fftData[0] * fftData[0] + DELTA;
        float echoEst = smoothRefSpec[0] * RES_OVER_EST;
        float gain = 1.0f - echoEst / errMag2;
        if (gain < suppFloor) gain = suppFloor;
        if (gain > 1.0f) gain = 1.0f;
        fftData[0] *= gain;
        totalGain += gain;
        gainCount++;
    }

    // Complex bins
    for (int k = 1; k < AEC_BINS; k++) {
        float errMag2 = fftData[k*2] * fftData[k*2]
                      + fftData[k*2+1] * fftData[k*2+1] + DELTA;

        // Echo estimate = corrected ref power * overestimation
        // Corrected ref already includes H(f) shaping from applyCorrection()
        float echoEst = smoothRefSpec[k] * RES_OVER_EST;

        float gain = 1.0f - echoEst / errMag2;
        if (gain < suppFloor) gain = suppFloor;
        if (gain > 1.0f) gain = 1.0f;

        fftData[k*2]     *= gain;
        fftData[k*2 + 1] *= gain;
        totalGain += gain;
        gainCount++;
    }

    float avgGain = totalGain / gainCount;
    smoothSuppGain = RES_GAIN_SMOOTH * smoothSuppGain + (1.0f - RES_GAIN_SMOOTH) * avgGain;
    lastSuppGain = smoothSuppGain;
}

// ============================================================================
// ANALYZE CALIBRATION
// ============================================================================
void Mod_AEC::analyzeCalibration() {
    calibrating = false;

    if (calFrameCount < 10) {
        Serial.println(F("[AEC-CAL] FAILED — not enough frames with reference active."));
        Serial.printf("[AEC-CAL] Only %d frames captured. Is CarPlay audio playing?\r\n",
            calFrameCount);
        Serial.flush();
        return;
    }

    Serial.printf("[AEC-CAL] Captured %d frames. Computing transfer function...\r\n",
        calFrameCount);
    Serial.flush();

    float binHz = (float)SAMPLE_RATE / (float)AEC_FFT_SIZE;
    float maxMag = powf(10.0f, CAL_MAX_GAIN_DB / 20.0f);

    // Normalize accumulated spectra by frame count
    for (int k = 0; k < AEC_BINS; k++) {
        _calSrr[k] /= (float)calFrameCount;
    }
    for (int k = 0; k < AEC_FFT_SIZE; k++) {
        _calSxr[k] /= (float)calFrameCount;
    }

    // Compute H(f) magnitude-only
    _corrFilter[0] = (_calSrr[0] > DELTA) ?
        fabsf(_calSxr[0] / _calSrr[0]) : 0.0f;
    _corrFilter[1] = 0.0f;

    for (int k = 1; k < AEC_BINS; k++) {
        float srr = _calSrr[k];

        if (srr < DELTA) {
            _corrFilter[k * 2]     = 0.0f;
            _corrFilter[k * 2 + 1] = 0.0f;
            continue;
        }

        float h_re = _calSxr[k * 2]     / srr;
        float h_im = _calSxr[k * 2 + 1] / srr;
        float mag = sqrtf(h_re * h_re + h_im * h_im);
        if (mag > maxMag) mag = maxMag;

        _corrFilter[k * 2]     = mag;   // Magnitude only
        _corrFilter[k * 2 + 1] = 0.0f;  // No phase
    }

    // Normalize to unity peak
    float peakMag = 0.0f;
    for (int k = 1; k < AEC_BINS; k++) {
        if (_corrFilter[k*2] > peakMag) peakMag = _corrFilter[k*2];
    }
    if (peakMag > 1e-10f) {
        float normScale = 1.0f / peakMag;
        _corrFilter[0] *= normScale;
        for (int k = 1; k < AEC_BINS; k++) {
            _corrFilter[k * 2] *= normScale;
        }
        Serial.printf("[AEC-CAL] Normalized: peak was %.1f dB, scaled to 0 dB\r\n",
            20.0f * log10f(peakMag));
    }

    // --- Diagnostic dump ---
    Serial.println(F("[AEC-CAL] Correction filter |H|(dB) (magnitude-only):"));
    Serial.println(F("  Freq(Hz)  Srr(dB)  |Sxr|(dB)  |H|(dB)"));

    for (int k = 1; k < AEC_BINS; k++) {
        float freq = k * binHz;
        float srrDB = (_calSrr[k] > 1e-20f) ? 10.0f * log10f(_calSrr[k]) : -80.0f;

        float sxrMag = sqrtf(_calSxr[k*2]*_calSxr[k*2] + _calSxr[k*2+1]*_calSxr[k*2+1]);
        float sxrDB = (sxrMag > 1e-20f) ? 20.0f * log10f(sxrMag) : -80.0f;

        float hDB = (_corrFilter[k*2] > 1e-10f) ? 20.0f * log10f(_corrFilter[k*2]) : -80.0f;

        if (freq <= 10000.0f || (k % 4 == 0)) {
            Serial.printf("  %7.1f   %6.1f    %6.1f    %6.1f\r\n",
                freq, srrDB, sxrDB, hDB);
        }
    }

    // --- Cross-correlation for residual delay check ---
    float xcorrTime[AEC_FFT_SIZE];
    memcpy(_fftWork, _calSxr, sizeof(_calSxr));
    arm_rfft_fast_f32(&fftInst, _fftWork, xcorrTime, 1);

    float peakVal = 0.0f;
    int peakIdx = 0;
    for (int i = 0; i < AEC_FFT_SIZE; i++) {
        if (fabsf(xcorrTime[i]) > peakVal) {
            peakVal = fabsf(xcorrTime[i]);
            peakIdx = i;
        }
    }
    int residualDelay = peakIdx;
    if (peakIdx > AEC_FFT_SIZE / 2) residualDelay = AEC_FFT_SIZE - peakIdx;
    float residualMs = (float)residualDelay * 1000.0f / (float)SAMPLE_RATE;
    Serial.printf("\r\n[AEC-CAL] Residual delay after pre-delay: %d samples (%.1f ms)\r\n",
        residualDelay, residualMs);
    if (residualDelay > 64) {
        Serial.printf("[AEC-CAL] WARNING: Residual > 64 samples. Consider adjusting pre-delay.\r\n");
        Serial.printf("[AEC-CAL]   Current: %d samples. Try: aec delay %d\r\n",
            preDelaySamples, preDelaySamples + residualDelay);
    } else {
        Serial.println(F("[AEC-CAL] Residual delay is within filter range. Good."));
    }

    Serial.println();
    Serial.println(F("[AEC-CAL] Correction filter active. NLMS weights reset."));
    Serial.flush();

    resetFilter();
    calibrated = true;
    calPendingSave = true;  // Deferred — saved from loop context via poll
}

// ============================================================================
// UPDATE
// ============================================================================
void Mod_AEC::update(void) {
    audio_block_f32_t* micBlock = AudioStream_F32::receiveWritable_f32(0);
    audio_block_f32_t* refBlock = AudioStream_F32::receiveReadOnly_f32(1);

    if (!micBlock) {
        if (refBlock) AudioStream_F32::release(refBlock);
        return;
    }

    if (!enabled || !refBlock) {
        if (refBlock) {
            if (refTap && refTap->isActive())
                refTap->capture(refBlock->data, refBlock->length);
            AudioStream_F32::release(refBlock);
        }
        if (recordTap && recordTap->isActive())
            recordTap->capture(micBlock->data, micBlock->length);
        AudioStream_F32::transmit(micBlock);
        AudioStream_F32::release(micBlock);
        return;
    }

    if (!fftInitDone) initFFT();

    // ================================================================
    // 1. DELAY LINE — store current ref, read delayed ref
    // ================================================================
    // Write current reference block into delay line
    memcpy(&_delayLine[delayWritePos], refBlock->data, AEC_BLOCK * sizeof(float));
    int prevWritePos = delayWritePos;
    delayWritePos += AEC_BLOCK;
    if (delayWritePos >= AEC_DELAY_MAX) {
        delayWritePos = 0;
        delayLineFull = true;
    }

    // Read delayed reference (only if delay line has enough history)
    bool delayReady = delayLineFull || (prevWritePos >= preDelaySamples);
    if (delayReady) {
        int readPos = prevWritePos + AEC_BLOCK - preDelaySamples;
        if (readPos < 0) readPos += AEC_DELAY_MAX;
        // Handle wrap-around
        if (readPos + AEC_BLOCK <= AEC_DELAY_MAX) {
            memcpy(delayedRef, &_delayLine[readPos], AEC_BLOCK * sizeof(float));
        } else {
            int first = AEC_DELAY_MAX - readPos;
            memcpy(delayedRef, &_delayLine[readPos], first * sizeof(float));
            memcpy(delayedRef + first, &_delayLine[0], (AEC_BLOCK - first) * sizeof(float));
        }
    } else {
        memset(delayedRef, 0, sizeof(delayedRef));
    }

    // ================================================================
    // 2. REFERENCE POWER (from current ref, for activity detection)
    // ================================================================
    float blockRefPow = 0.0f;
    for (int i = 0; i < AEC_BLOCK; i++) {
        float r = refBlock->data[i];
        blockRefPow += r * r;
    }
    blockRefPow /= AEC_BLOCK;
    smoothRefPow = REF_SMOOTH * smoothRefPow + (1.0f - REF_SMOOTH) * blockRefPow;
    bool refActive = (smoothRefPow > REF_ACTIVE_THRESH);

    // ================================================================
    // 3. CALIBRATION MODE — uses delayed ref for cross-spectrum
    // ================================================================
    if (calibrating) {
        if (millis() - calStartMs >= CAL_DURATION_MS) {
            analyzeCalibration();
        } else if (refActive && delayReady) {
            // FFT both delayed ref and mic
            // Mic
            memmove(micOlap, micOlap + AEC_BLOCK, AEC_BLOCK * sizeof(float));
            memcpy(micOlap + AEC_BLOCK, micBlock->data, AEC_BLOCK * sizeof(float));
            memcpy(_fftWork, micOlap, AEC_FFT_SIZE * sizeof(float));
            arm_rfft_fast_f32(&fftInst, _fftWork, _echoTime, 0);

            // Delayed ref
            memmove(refOlap, refOlap + AEC_BLOCK, AEC_BLOCK * sizeof(float));
            memcpy(refOlap + AEC_BLOCK, delayedRef, AEC_BLOCK * sizeof(float));
            memcpy(_fftWork, refOlap, AEC_FFT_SIZE * sizeof(float));
            arm_rfft_fast_f32(&fftInst, _fftWork, _echoFFT, 0);  // reuse _echoFFT

            float* R = _echoFFT;
            float* M = _echoTime;

            // Accumulate Srr
            _calSrr[0] += R[0] * R[0];
            for (int k = 1; k < AEC_BINS; k++) {
                _calSrr[k] += R[k*2] * R[k*2] + R[k*2+1] * R[k*2+1];
            }

            // Accumulate Sxr (Mic * conj(Ref))
            _calSxr[0] += M[0] * R[0];
            _calSxr[1] += M[1] * R[1];
            for (int k = 1; k < AEC_BINS; k++) {
                float mr = M[k*2], mi = M[k*2+1];
                float rr = R[k*2], ri = R[k*2+1];
                _calSxr[k*2]     += mr * rr + mi * ri;
                _calSxr[k*2 + 1] += mi * rr - mr * ri;
            }

            calFrameCount++;
        }

        // Passthrough during calibration
        if (refTap && refTap->isActive())
            refTap->capture(refBlock->data, refBlock->length);
        AudioStream_F32::release(refBlock);
        if (recordTap && recordTap->isActive())
            recordTap->capture(micBlock->data, micBlock->length);
        AudioStream_F32::transmit(micBlock);
        AudioStream_F32::release(micBlock);
        return;
    }

    // ================================================================
    // 4. OVERLAP-SAVE BUFFERING (mic + delayed ref)
    // ================================================================
    memmove(micOlap, micOlap + AEC_BLOCK, AEC_BLOCK * sizeof(float));
    memcpy(micOlap + AEC_BLOCK, micBlock->data, AEC_BLOCK * sizeof(float));

    memmove(refOlap, refOlap + AEC_BLOCK, AEC_BLOCK * sizeof(float));
    memcpy(refOlap + AEC_BLOCK, delayedRef, AEC_BLOCK * sizeof(float));

    // ================================================================
    // 5. FFT DELAYED REFERENCE
    // ================================================================
    memcpy(_fftWork, refOlap, AEC_FFT_SIZE * sizeof(float));
    arm_rfft_fast_f32(&fftInst, _fftWork, _refHistory[refWriteIdx], 0);

    // Partition power from uncorrected delayed ref
    float refPow = 0.0f;
    for (int k = 0; k < AEC_FFT_SIZE; k++) {
        refPow += _refHistory[refWriteIdx][k] * _refHistory[refWriteIdx][k];
    }
    refPow /= AEC_FFT_SIZE;
    partitionPower[refWriteIdx] = POWER_SMOOTH * partitionPower[refWriteIdx]
                                + (1.0f - POWER_SMOOTH) * refPow;

    // Apply spectral correction after power estimation
    if (calibrated) {
        applyCorrection(_refHistory[refWriteIdx]);
    }

    // ================================================================
    // 6. COMPUTE ECHO ESTIMATE
    // ================================================================
    memset(_echoFFT, 0, sizeof(_echoFFT));

    for (int p = 0; p < AEC_NUM_PARTS; p++) {
        int refIdx = (refWriteIdx - p + AEC_NUM_PARTS) % AEC_NUM_PARTS;
        const float* W = _filterW[p];
        const float* X = _refHistory[refIdx];

        _echoFFT[0] += W[0] * X[0];
        _echoFFT[1] += W[1] * X[1];

        for (int k = 2; k < AEC_FFT_SIZE; k += 2) {
            _echoFFT[k]     += W[k] * X[k]     - W[k+1] * X[k+1];
            _echoFFT[k + 1] += W[k] * X[k + 1] + W[k+1] * X[k];
        }
    }

    // ================================================================
    // 7. IFFT AND SUBTRACT
    // ================================================================
    arm_rfft_fast_f32(&fftInst, _echoFFT, _echoTime, 1);

    float blockMicPow = 0.0f;
    for (int i = 0; i < AEC_BLOCK; i++) {
        blockMicPow += micBlock->data[i] * micBlock->data[i];
    }
    blockMicPow /= AEC_BLOCK;

    for (int i = 0; i < AEC_BLOCK; i++) {
        micBlock->data[i] -= _echoTime[i + AEC_BLOCK];
    }

    // OUTPUT CLAMP: NLMS must never increase signal power.
    // If subtraction made it louder (wrong weights), scale back to input level.
    float blockErrPow = 0.0f;
    for (int i = 0; i < AEC_BLOCK; i++) {
        blockErrPow += micBlock->data[i] * micBlock->data[i];
    }
    blockErrPow /= AEC_BLOCK;

    if (blockErrPow > blockMicPow * 1.2f && blockMicPow > 1e-10f) {
        float scale = sqrtf(blockMicPow / blockErrPow);
        for (int i = 0; i < AEC_BLOCK; i++) {
            micBlock->data[i] *= scale;
        }
        blockErrPow = blockMicPow;  // Update for ERLE calculation
    }

    // ERLE: only update when reference is active (freeze during silence)
    if (refActive) {
        smoothMicPow = ERLE_SMOOTH * smoothMicPow + (1.0f - ERLE_SMOOTH) * blockMicPow;
        smoothErrPow = ERLE_SMOOTH * smoothErrPow + (1.0f - ERLE_SMOOTH) * blockErrPow;
        if (smoothErrPow > 1e-10f && smoothMicPow > 1e-10f) {
            echoReturnLoss = 10.0f * log10f(smoothMicPow / smoothErrPow);
            if (echoReturnLoss > peakERLE) peakERLE = echoReturnLoss;
            filterConverged = (peakERLE > CONVERGE_ERLE_DB);
        }
    }
    // When ref inactive: echoReturnLoss and filterConverged hold their last values

    // ================================================================
    // 8. ERROR FFT (for NLMS update — uses pre-suppression error)
    // ================================================================
    memset(_fftWork, 0, AEC_BLOCK * sizeof(float));
    memcpy(_fftWork + AEC_BLOCK, micBlock->data, AEC_BLOCK * sizeof(float));
    arm_rfft_fast_f32(&fftInst, _fftWork, _errFFT, 0);

    // ================================================================
    // 9. RESIDUAL ECHO SUPPRESSION
    //    Per-bin spectral suppression driven by reference energy.
    //    Works on a COPY of errFFT — _errFFT stays clean for NLMS update.
    //    IFFT suppressed spectrum back to micBlock for output.
    //    Skipped when suppressionEnabled=false (NLMS output passes through).
    // ================================================================
    if (suppressionEnabled) {
        memcpy(_echoFFT, _errFFT, sizeof(_echoFFT));
        applyResidualSuppression(_echoFFT, refActive);
        arm_rfft_fast_f32(&fftInst, _echoFFT, _echoTime, 1);
        memcpy(micBlock->data, _echoTime + AEC_BLOCK, AEC_BLOCK * sizeof(float));
    }

    // ================================================================
    // 9b. COMFORT GATE
    //     When ref is active and output level is below voice threshold,
    //     hard-gate to zero. Kills musical noise artifacts from
    //     spectral processing without affecting voice pass-through.
    // ================================================================
    if (refActive && suppressionEnabled) {
        float postPow = 0.0f;
        for (int i = 0; i < AEC_BLOCK; i++) {
            postPow += micBlock->data[i] * micBlock->data[i];
        }
        postPow /= AEC_BLOCK;
        float postDB = 10.0f * log10f(postPow + 1e-10f);

        // If output is well below voice level, gate it to zero
        // Voice is typically > -30dB; residual artifacts are -40 to -50dB
        if (postDB < COMFORT_GATE_THRESH_DB) {
            memset(micBlock->data, 0, AEC_BLOCK * sizeof(float));
        }
    }

    // ================================================================
    // 10. DOUBLE-TALK DETECTION
    // ================================================================
    if (refActive) {
        if (blockErrPow < errNoiseFloor) {
            errNoiseFloor += (blockErrPow - errNoiseFloor) * FLOOR_DOWN;
        } else {
            errNoiseFloor += (blockErrPow - errNoiseFloor) * FLOOR_UP;
        }
        if (errNoiseFloor < 1e-10f) errNoiseFloor = 1e-10f;
    }

    float errDB = 10.0f * log10f(blockErrPow + 1e-10f);
    float floorDB = 10.0f * log10f(errNoiseFloor + 1e-10f);
    bool doubleTalk = false;
    if (echoReturnLoss >= DTALK_ENABLE_ERLE) {
        doubleTalk = refActive && ((errDB - floorDB) > DTALK_RATIO_DB);
    }

    float mu;
    if (!refActive) {
        mu = MU_MIN;
    } else if (doubleTalk) {
        mu = MU_DTALK;
    } else if (filterConverged) {
        mu = MU_CONVERGED;
    } else {
        mu = MU_MAX;
    }

    lastMu = mu;
    lastRefPow = smoothRefPow;
    lastErrPow = blockErrPow;
    noiseFloorEst = errNoiseFloor;
    dtalkDetected = doubleTalk;

    // ================================================================
    // 11. NLMS UPDATE
    // ================================================================
    float totalRefPow = DELTA;
    for (int p = 0; p < AEC_NUM_PARTS; p++) {
        totalRefPow += partitionPower[p];
    }
    float stepSize = mu / (totalRefPow * AEC_FFT_SIZE);

    // Safety clamp
    if (stepSize > 1.0f) stepSize = 1.0f;
    if (!(stepSize >= 0.0f)) stepSize = 0.0f;

    for (int p = 0; p < AEC_NUM_PARTS; p++) {
        int refIdx = (refWriteIdx - p + AEC_NUM_PARTS) % AEC_NUM_PARTS;
        float* W = _filterW[p];
        const float* X = _refHistory[refIdx];
        const float* E = _errFFT;

        // Leakage only when uncalibrated
        if (!calibrated) {
            for (int k = 0; k < AEC_FFT_SIZE; k++) {
                W[k] *= WEIGHT_LEAK;
            }
        }

        if (refActive && delayReady) {
            W[0] += stepSize * X[0] * E[0];
            W[1] += stepSize * X[1] * E[1];

            for (int k = 2; k < AEC_FFT_SIZE; k += 2) {
                float xr = X[k], xi = X[k+1];
                float er = E[k], ei = E[k+1];
                W[k]     += stepSize * (xr * er + xi * ei);
                W[k + 1] += stepSize * (xr * ei - xi * er);
            }
        }
    }

    // ================================================================
    // 12. ADVANCE
    // ================================================================
    refWriteIdx = (refWriteIdx + 1) % AEC_NUM_PARTS;

    if (refTap && refTap->isActive())
        refTap->capture(refBlock->data, refBlock->length);
    AudioStream_F32::release(refBlock);
    if (recordTap && recordTap->isActive())
        recordTap->capture(micBlock->data, micBlock->length);
    AudioStream_F32::transmit(micBlock);
    AudioStream_F32::release(micBlock);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_AEC* _self = nullptr;

static void cmdAECStatus(const char* args) {
    (void)args;
    if (!_self) return;
    Serial.printf("[AEC] %s  ERLE: %.1f dB (peak %.1f)  %s  %s\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->echoReturnLoss,
        _self->peakERLE,
        _self->filterConverged ? "CONVERGED" : "adapting",
        _self->calibrated ? "[CALIBRATED]" : "[uncalibrated]");
    Serial.printf("  Pre-delay: %d samples (%.1f ms)\r\n",
        _self->preDelaySamples,
        _self->preDelaySamples * 1000.0f / SAMPLE_RATE);
    Serial.printf("  Tail: %d partitions x %d samples = %dms\r\n",
        AEC_NUM_PARTS, AEC_BLOCK,
        (AEC_NUM_PARTS * AEC_BLOCK * 1000) / SAMPLE_RATE);
    Serial.printf("  Step size: %.4f  Double-talk: %s  Suppression: %s (%.1f dB)\r\n",
        _self->lastMu, _self->dtalkDetected ? "YES" : "no",
        _self->suppressionEnabled ? "ON" : "OFF",
        20.0f * log10f(_self->lastSuppGain + 1e-10f));

    float refDB = 10.0f * log10f(_self->lastRefPow + 1e-10f);
    float errDB = 10.0f * log10f(_self->lastErrPow + 1e-10f);
    float floorDB = 10.0f * log10f(_self->noiseFloorEst + 1e-10f);
    Serial.printf("  Ref power: %.1f dB  Error power: %.1f dB  Noise floor: %.1f dB\r\n",
        refDB, errDB, floorDB);

    Serial.print(F("  Filter energy: ["));
    for (int p = 0; p < AEC_NUM_PARTS; p++) {
        float energy = 0.0f;
        for (int k = 0; k < AEC_FFT_SIZE; k++) {
            energy += _filterW[p][k] * _filterW[p][k];
        }
        if (p > 0) Serial.print(F(", "));
        Serial.printf("%.1f", 10.0f * log10f(energy + 1e-10f));
    }
    Serial.println(F("] dB"));
    Serial.flush();
}

static void cmdAECDelay(const char* args) {
    if (!_self) return;
    if (args[0] == '\0') {
        Serial.printf("[AEC] Pre-delay: %d samples (%.1f ms)\r\n",
            _self->preDelaySamples,
            _self->preDelaySamples * 1000.0f / SAMPLE_RATE);
        Serial.printf("[AEC] Range: 0 to %d samples (0 to %.0f ms)\r\n",
            AEC_DELAY_MAX - AEC_BLOCK,
            (AEC_DELAY_MAX - AEC_BLOCK) * 1000.0f / SAMPLE_RATE);
        return;
    }
    int val = atoi(args);
    if (val < 0 || val > AEC_DELAY_MAX - AEC_BLOCK) {
        Serial.printf("[AEC] Delay out of range. Max: %d samples (%.0f ms)\r\n",
            AEC_DELAY_MAX - AEC_BLOCK,
            (AEC_DELAY_MAX - AEC_BLOCK) * 1000.0f / SAMPLE_RATE);
        return;
    }
    _self->preDelaySamples = val;
    _self->resetFilter();
    ConfigStore::markDirty();
    Serial.printf("[AEC] Pre-delay set to %d samples (%.1f ms). Weights reset.\r\n",
        val, val * 1000.0f / SAMPLE_RATE);
    Serial.flush();
}

static void cmdAECCalibrate(const char* args) {
    if (!_self) return;
    if (strcmp(args, "clear") == 0) {
        _self->calibrated = false;
        memset(_corrFilter, 0, sizeof(_corrFilter));
        _self->resetFilter();
        if (SD.exists(AEC_CAL_FILE)) SD.remove(AEC_CAL_FILE);
        Serial.println(F("[AEC-CAL] Calibration cleared. SD file removed. Weights reset."));
        Serial.flush();
        return;
    }
    if (_self->calibrating) {
        Serial.println(F("[AEC-CAL] Already calibrating..."));
        return;
    }
    _self->startCalibration();
}

static void cmdAECCalShow(const char* args) {
    (void)args;
    if (!_self) return;
    if (!_self->calibrated) {
        Serial.println(F("[AEC-CAL] Not calibrated. Run 'aec calibrate' first."));
        return;
    }
    float binHz = (float)SAMPLE_RATE / (float)AEC_FFT_SIZE;
    Serial.println(F("[AEC-CAL] Correction filter |H|(dB):"));
    for (int k = 1; k < AEC_BINS; k++) {
        float freq = k * binHz;
        float dB = (_corrFilter[k*2] > 1e-10f) ? 20.0f * log10f(_corrFilter[k*2]) : -80.0f;
        Serial.printf("  %7.1f Hz: %+6.1f dB\r\n", freq, dB);
    }
    Serial.flush();
}

// ============================================================================
// SINGLE COMMAND DISPATCHER — Console sends rest of line after "aec" as args
// ============================================================================
static void cmdAEC(const char* args) {
    if (!_self) return;

    if (args[0] == '\0' || strcmp(args, "status") == 0) {
        cmdAECStatus(args);
    } else if (strncmp(args, "delay", 5) == 0) {
        const char* rest = args + 5;
        while (*rest == ' ') rest++;
        cmdAECDelay(rest);
    } else if (strncmp(args, "calibrate", 9) == 0) {
        const char* rest = args + 9;
        while (*rest == ' ') rest++;
        cmdAECCalibrate(rest);
    } else if (strncmp(args, "cal show", 8) == 0) {
        cmdAECCalShow("");
    } else if (strncmp(args, "cal clear", 9) == 0) {
        cmdAECCalibrate("clear");
    } else if (strcmp(args, "suppress") == 0) {
        _self->suppressionEnabled = !_self->suppressionEnabled;
        Serial.printf("[AEC] Residual suppression %s\r\n",
            _self->suppressionEnabled ? "ON" : "OFF");
        ConfigStore::markDirty();
    } else {
        Serial.println(F("[AEC] Commands: status | delay [N] | calibrate | cal show | cal clear | suppress"));
    }
}

// ============================================================================
// POLL — called from loop(), handles deferred SD I/O
// ============================================================================
void aec_poll() {
    if (!_self) return;

    // Deferred save after calibration completes in ISR
    if (_self->calPendingSave) {
        _self->calPendingSave = false;
        _self->saveCalibration();
    }
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const int DEF_PRE_DELAY = AEC_DELAY_DEFAULT;
static const bool DEF_SUPPRESS = true;

static ModuleSetting aecSettings[] = {
    { 0, nullptr, sizeof(int),  &DEF_PRE_DELAY },
    { 0, nullptr, sizeof(bool), &DEF_SUPPRESS  },
};

static const ModuleCommand aecCmds[] = {
    { "aec",  "aec status | delay [N] | calibrate | cal show | cal clear | suppress",  cmdAEC },
};

static ModuleInfo aecInfo = {
    "AEC", "aec", nullptr,
    aecCmds, 1,
    aecSettings, 2
};

const ModuleInfo& Mod_AEC::getModuleInfo() {
    _self = this;
    aecInfo.enabledPtr = &enabled;
    aecSettings[0].valuePtr = &preDelaySamples;
    aecSettings[1].valuePtr = &suppressionEnabled;
    return aecInfo;
}
