// Mod_IdleNR.cpp — Module 3: Continuous spectral subtraction
//
// EEPROM: saves only trainedProfile (512 bytes) + profileSeeded (1 byte).
// On boot, noiseEst is initialized from trainedProfile.
// Live noiseEst adapts during operation but is NOT persisted.

#include "Mod_IdleNR.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <math.h>
#include <string.h>

// ============================================================================
// INIT
// ============================================================================
void Mod_IdleNR::initFFT() {
    arm_rfft_fast_init_f32(&fftInst, FFT_SIZE);
    for (int i = 0; i < FFT_SIZE; i++) {
        float hann = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (float)(FFT_SIZE - 1)));
        windowFunc[i] = sqrtf(hann);
    }
    memset(inputBuffer,   0, sizeof(inputBuffer));
    memset(outputBuffer,  0, sizeof(outputBuffer));
    memset(overlapBuffer, 0, sizeof(overlapBuffer));
    memset(prevSNRpost,   0, sizeof(prevSNRpost));
    for (int k = 0; k < FFT_BINS; k++) prevGain[k] = 1.0f;
    inputPos = 0;
    outputPos = 0;
    hasOverlap = false;
    hasOutput  = false;
    internalSpeech = false;
    prevInternalSpeech = false;

    // If EEPROM loaded a trained profile, seed noiseEst from it
    if (profileSeeded) {
        memcpy(noiseEst, trainedProfile, sizeof(noiseEst));
    }

    initialized = true;
}

// ============================================================================
// PROCESS ONE FFT FRAME
// ============================================================================
void Mod_IdleNR::processFrame() {
    // --- Analysis: window + FFT ---
    for (int i = 0; i < FFT_SIZE; i++) {
        fftWork[i] = inputBuffer[i] * windowFunc[i];
    }
    arm_rfft_fast_f32(&fftInst, fftWork, fftWork, 0);

    // --- Compute power spectrum ---
    float sigPower[FFT_BINS];
    sigPower[0] = fftWork[0] * fftWork[0];
    for (int k = 1; k < FFT_BINS; k++) {
        float re = fftWork[k * 2];
        float im = fftWork[k * 2 + 1];
        sigPower[k] = re * re + im * im;
    }

    // --- Training: accumulate ---
    if (training) {
        for (int k = 0; k < FFT_BINS; k++) {
            trainAccum[k] += sigPower[k];
        }
        trainFrames++;
    }

    // --- Spectral subtraction (only if seeded) ---
    if (profileSeeded) {
        // --- Internal VAD: energy gate ---
        float voiceEnergy = 0.0f;
        int voiceBinCount = 0;
        for (int k = VOICE_BIN_LO; k <= VOICE_BIN_HI; k++) {
            voiceEnergy += sigPower[k];
            voiceBinCount++;
        }
        float frameEnergyDB = (voiceEnergy > 1e-20f)
            ? 10.0f * log10f(voiceEnergy / voiceBinCount) : -80.0f;

        float noiseVoiceEnergy = 0.0f;
        for (int k = VOICE_BIN_LO; k <= VOICE_BIN_HI; k++) {
            noiseVoiceEnergy += noiseEst[k];
        }
        float noiseFloorDB = (noiseVoiceEnergy > 1e-20f)
            ? 10.0f * log10f(noiseVoiceEnergy / voiceBinCount) : -80.0f;

        bool energyAboveFloor = (frameEnergyDB > noiseFloorDB + ENERGY_GATE_DB);

        // --- VAD decision ---
        prevInternalSpeech = internalSpeech;

        if (!energyAboveFloor) {
            internalSpeech = false;
        } else {
            float sppSum = 0.0f;
            int sppCount = 0;
            for (int k = VOICE_BIN_LO; k <= VOICE_BIN_HI; k++) {
                float nEst = noiseEst[k];
                if (nEst < 1e-20f) nEst = 1e-20f;
                float snrPost = sigPower[k] / nEst;
                float prevTerm = prevGain[k] * prevGain[k] * prevSNRpost[k];
                float currTerm = (snrPost > 1.0f) ? (snrPost - 1.0f) : 0.0f;
                float snrPri = ALPHA * prevTerm + (1.0f - ALPHA) * currTerm;
                if (snrPri < 0.0f) snrPri = 0.0f;
                float denom = 1.0f + snrPri;
                if (denom < 1e-10f) denom = 1e-10f;
                float exponent = snrPri * snrPost / denom;
                if (exponent > 20.0f) exponent = 20.0f;
                float spp = 1.0f / (1.0f + denom * expf(-exponent));
                sppSum += spp;
                sppCount++;
            }
            float vadScore = (sppCount > 0) ? (sppSum / sppCount) : 0.0f;
            if (vadScore > VAD_OPEN)  internalSpeech = true;
            if (vadScore < VAD_CLOSE) internalSpeech = false;
        }

        // --- Reset prevGain on silence→speech transition ---
        if (internalSpeech && !prevInternalSpeech) {
            for (int k = 0; k < FFT_BINS; k++) {
                prevGain[k] = 1.0f;
            }
            if (monitorEnabled) {
                Serial.printf("[IdleNR] SPEECH  floor: %.1f dB  energy: %.1f dB\r\n",
                    noiseFloorDB, frameEnergyDB);
            }
        }
        if (!internalSpeech && prevInternalSpeech) {
            if (monitorEnabled) {
                Serial.printf("[IdleNR] silence  floor: %.1f dB  energy: %.1f dB\r\n",
                    noiseFloorDB, frameEnergyDB);
            }
        }

        // --- Select strategy ---
        float overSub = internalSpeech ? OVER_SUB_SPEECH : OVER_SUB_SILENCE;
        float floor   = internalSpeech ? FLOOR_SPEECH    : FLOOR_SILENCE;

        // --- Per-bin noise update + suppression ---
        for (int k = 0; k < FFT_BINS; k++) {
            float nEst = noiseEst[k];
            if (nEst < 1e-20f) nEst = 1e-20f;

            // === NOISE ESTIMATE UPDATE ===
            if (internalSpeech) {
                // Speech — SPP-weighted, DOWNWARD ONLY
                float snrPost = sigPower[k] / nEst;
                float prevTerm = prevGain[k] * prevGain[k] * prevSNRpost[k];
                float currTerm = (snrPost > 1.0f) ? (snrPost - 1.0f) : 0.0f;
                float snrPri = ALPHA * prevTerm + (1.0f - ALPHA) * currTerm;
                if (snrPri < 0.0f) snrPri = 0.0f;
                float denom = 1.0f + snrPri;
                if (denom < 1e-10f) denom = 1e-10f;
                float exponent = snrPri * snrPost / denom;
                if (exponent > 20.0f) exponent = 20.0f;
                float spp = 1.0f / (1.0f + denom * expf(-exponent));

                float noiseUpdate = nEst * (1.0f - (1.0f - spp) * BETA_SPEECH)
                                  + sigPower[k] * (1.0f - spp) * BETA_SPEECH;
                if (noiseUpdate < noiseEst[k]) {
                    noiseEst[k] = noiseUpdate;
                }
                prevSNRpost[k] = snrPost;
            } else {
                // Silence — asymmetric (fast down, very slow up)
                float newEst;
                if (sigPower[k] < nEst) {
                    newEst = nEst * (1.0f - BETA_SILENCE_DOWN) + sigPower[k] * BETA_SILENCE_DOWN;
                } else {
                    newEst = nEst * (1.0f - BETA_SILENCE_UP) + sigPower[k] * BETA_SILENCE_UP;
                }
                noiseEst[k] = newEst;
                prevSNRpost[k] = (nEst > 1e-20f) ? sigPower[k] / nEst : 1.0f;
            }

            // Hard floor — never below trained profile
            if (trainedProfile[k] > 1e-20f && noiseEst[k] < trainedProfile[k]) {
                noiseEst[k] = trainedProfile[k];
            }

            // Hard ceiling — never exceed trained profile + 6dB
            float ceiling = trainedProfile[k] * CEILING_FACTOR;
            if (ceiling > 1e-20f && noiseEst[k] > ceiling) {
                noiseEst[k] = ceiling;
            }

            // === SUPPRESSION GAIN ===
            float noiseRatio = sqrtf(noiseEst[k] / (sigPower[k] + 1e-20f));
            float g = 1.0f - overSub * noiseRatio;
            if (g < floor) g = floor;
            if (g > 1.0f) g = 1.0f;

            float smoothAlpha = (g > prevGain[k]) ? 0.3f : 0.7f;
            g = smoothAlpha * prevGain[k] + (1.0f - smoothAlpha) * g;
            prevGain[k] = g;

            if (k == 0) {
                fftWork[0] *= g;
            } else if (k == FFT_BINS - 1) {
                fftWork[1] *= g;
            } else {
                fftWork[k * 2]     *= g;
                fftWork[k * 2 + 1] *= g;
            }
        }
    }

    // --- IFFT ---
    arm_rfft_fast_f32(&fftInst, fftWork, fftWork, 1);

    for (int i = 0; i < FFT_SIZE; i++) {
        fftWork[i] *= windowFunc[i];
    }

    if (hasOverlap) {
        for (int i = 0; i < FFT_HOP; i++) {
            fftWork[i] += overlapBuffer[i];
        }
    }
    memcpy(overlapBuffer, fftWork + FFT_HOP, FFT_HOP * sizeof(float));
    hasOverlap = true;

    memcpy(outputBuffer, fftWork, FFT_HOP * sizeof(float));
    outputPos = 0;
    hasOutput = true;
}

// ============================================================================
// TRAINING
// ============================================================================
void Mod_IdleNR::startTraining() {
    if (!initialized) initFFT();
    training = true;
    trainFrames = 0;
    memset(trainAccum, 0, sizeof(trainAccum));
    Serial.println(F("[IdleNR] Capturing idle noise... don't speak for 3 seconds."));
    Serial.flush();
}

void Mod_IdleNR::finishTraining() {
    if (trainFrames == 0) {
        Serial.println(F("[IdleNR] Training failed — no frames captured."));
        training = false;
        return;
    }
    for (int k = 0; k < FFT_BINS; k++) {
        noiseEst[k] = trainAccum[k] / (float)trainFrames;
        trainedProfile[k] = noiseEst[k];
    }
    profileSeeded = true;
    training = false;

    Serial.printf("[IdleNR] Noise profile captured (%lu frames). Avg floor: %.1f dB\r\n",
        trainFrames, getNoiseFloorDB());
    Serial.flush();
    ConfigStore::markDirty();
}

// ============================================================================
// UPDATE
// ============================================================================
void Mod_IdleNR::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    if (!enabled && !training) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    if (!initialized) initFFT();

    for (int i = 0; i < block->length; i++) {
        inputBuffer[inputPos++] = block->data[i];

        if (inputPos >= FFT_SIZE) {
            processFrame();
            memmove(inputBuffer, inputBuffer + FFT_HOP, FFT_HOP * sizeof(float));
            inputPos = FFT_HOP;
        }

        if (hasOutput && outputPos < FFT_HOP) {
            block->data[i] = outputBuffer[outputPos++];
        } else {
            block->data[i] = 0.0f;
        }
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_IdleNR* _self = nullptr;
static uint32_t _trainStart = 0;

static void cmdTrainIdle(const char* args) {
    (void)args;
    if (!_self) return;
    _self->startTraining();
    _trainStart = millis();
}

static void cmdIdleStatus(const char* args) {
    (void)args;
    if (!_self) return;
    float floorDB = _self->getNoiseFloorDB();
    Serial.printf("[IdleNR] %s  Profile: %s\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->profileSeeded ? "TRAINED" : "not trained (passthrough)");
    Serial.printf("  Noise floor: %.1f dB  Gate opens above: %.1f dB\r\n",
        floorDB, floorDB + 6.0f);
    Serial.flush();
}

static void cmdIdleMonitor(const char* args) {
    (void)args;
    if (!_self) return;
    _self->monitorEnabled = !_self->monitorEnabled;
    Serial.printf("[IdleNR] Monitor %s\r\n", _self->monitorEnabled ? "ON" : "OFF");
    Serial.flush();
}

void idleNR_poll() {
    if (_self && _self->isTraining() && (millis() - _trainStart >= 3000)) {
        _self->finishTraining();
    }
}

// ============================================================================
// MODULE INFO — only trainedProfile saved to EEPROM (512 bytes)
// noiseEst is volatile — initialized from trainedProfile on boot
// ============================================================================
static const bool  DEF_SEEDED = false;
static const float DEF_TRAINED[FFT_BINS] = {0};

static const ModuleCommand idleCmds[] = {
    { "train idle",    "train idle         Capture idle/driving noise profile", cmdTrainIdle   },
    { "idle status",   "idle status        Show NR state and noise floor",     cmdIdleStatus  },
    { "idle monitor",  "idle monitor       Toggle VAD transition logging",     cmdIdleMonitor },
};

static ModuleSetting idleSettings[] = {
    { 0, nullptr, sizeof(bool),              &DEF_SEEDED  },
    { 0, nullptr, sizeof(float) * FFT_BINS,  DEF_TRAINED  },  // trainedProfile only (512 bytes)
};

static ModuleInfo idleInfo = {
    "IdleNR", "idle", nullptr,
    idleCmds, 3,
    idleSettings, 2
};

const ModuleInfo& Mod_IdleNR::getModuleInfo() {
    _self = this;
    idleInfo.enabledPtr = &enabled;
    idleSettings[0].valuePtr = &profileSeeded;
    idleSettings[1].valuePtr = trainedProfile;
    return idleInfo;
}
