// Mod_RNNoise.cpp — Neural network noise suppression wrapper
#include "Mod_RNNoise.h"
#include "Mod_TestHarness.h"
#include "RecordTap_F32.h"
#include <string.h>
#include "rnnoise.h"

// Static allocation for DenoiseState — placed in RAM2 via DMAMEM
// to avoid heap fragmentation conflicts with MTP_Teensy.
#if !defined(ENABLE_MTP)
static DMAMEM uint8_t rnStateBuf[24576] __attribute__((aligned(4)));
#endif

// ============================================================================
// INIT — use statically allocated buffer, no malloc for DenoiseState
// ============================================================================
void Mod_RNNoise::initRNNoise() {
#if defined(ENABLE_MTP)
    Serial.println(F("[RNNoise] Skipped — MTP mode active."));
    initialized = true;
#else
    int stateSize = rnnoise_get_size();
    if (stateSize > (int)sizeof(rnStateBuf)) {
        Serial.printf("[RNNoise] ERROR: State size %d > buffer %d!\r\n",
            stateSize, (int)sizeof(rnStateBuf));
        initialized = true;
        return;
    }
    rnState = (DenoiseState*)rnStateBuf;
    int ret = rnnoise_init(rnState, NULL);
    if (ret == 0) {
        Serial.printf("[RNNoise] Initialized (v0.1.1, state=%d bytes)\r\n", stateSize);
    } else {
        Serial.println(F("[RNNoise] ERROR: Init failed!"));
        rnState = nullptr;
    }
    memset(inBuf,  0, sizeof(inBuf));
    memset(outBuf, 0, sizeof(outBuf));
    inBufPos  = 0;
    outBufPos = 0;
    hasOutput = false;
    initialized = true;
#endif
}

// File-scope statics for command handlers
static Mod_RNNoise* _self = nullptr;
static Mod_TestHarness* _testHarness = nullptr;

void Mod_RNNoise::setTestHarness(Mod_TestHarness* th) {
    _testHarness = th;
}

// ============================================================================
// UPDATE — buffer 128→480 samples, process, buffer 480→128 output
// ============================================================================
void Mod_RNNoise::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

#if defined(ENABLE_MTP)
    // MTP and RNNoise conflict — passthrough when MTP is enabled
    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
    return;
#endif

    if (!enabled) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    if (!initialized) initRNNoise();
    if (!rnState) {
        // Init failed — passthrough
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    // Save input before RNNoise modifies block (for training capture)
    if (trainCaptureInput && recordTap && recordTap->isActive()) {
        memcpy(trainInputSave, block->data, block->length * sizeof(float));
    }

    for (int i = 0; i < block->length; i++) {
        // Scale from -1.0..+1.0 to int16 range for RNNoise
        inBuf[inBufPos++] = block->data[i] * 32768.0f;

        // When we have a full 480-sample frame, process it
        if (inBufPos >= RNNOISE_FRAME) {
            vadProb = rnnoise_process_frame(rnState, outBuf, inBuf);
            inBufPos  = 0;
            outBufPos = 0;
            hasOutput = true;
        }

        // Output from the last processed frame
        if (hasOutput && outBufPos < RNNOISE_FRAME) {
            // Scale back from int16 range to -1.0..+1.0
            block->data[i] = outBuf[outBufPos++] / 32768.0f;
        } else {
            block->data[i] = 0.0f;  // No output yet (startup latency)
        }
    }

    // Tap capture — training mode or normal
    if (recordTap && recordTap->isActive()) {
        if (trainCaptureInput) {
            // Training: capture saved input, optionally gated by VAD
            static const float SILENCE_F32[128] = {0};
            if (trainBgMode && vadProb > 0.5f) {
                // Voice detected — send silence for this block
                recordTap->capture(SILENCE_F32, block->length);
            } else {
                recordTap->capture(trainInputSave, block->length);
            }
        } else {
            // Normal recording: capture processed output
            recordTap->capture(block->data, block->length);
        }
    }

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================

static void cmdRNNoiseStatus(const char* args) {
    (void)args;
    if (!_self) return;
#if defined(ENABLE_MTP)
    Serial.println(F("[RNNoise] DISABLED — incompatible with MTP. Comment out #define ENABLE_MTP to use."));
#else
    Serial.printf("[RNNoise] %s  VAD: %.2f  Init: %s\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->vadProb,
        _self->initialized ? "yes" : "no");
    Serial.println(F("  Model: built-in v0.1.1 (22 bands, 480-sample frames)"));
    Serial.println(F("  Latency: ~10ms (480 samples at 48kHz)"));
    if (_self->trainCaptureInput) {
        Serial.printf("  Training: %s mode active\r\n",
            _self->trainBgMode ? "bg" : "speech");
    }
#endif
    Serial.flush();
}

static void cmdTrainRNNoise(const char* args) {
    if (!_self || !_testHarness) return;

    if (strcmp(args, "bg") == 0) {
        _testHarness->startTrainRNNoise(true);
    } else if (strcmp(args, "speech") == 0) {
        _testHarness->startTrainRNNoise(false);
    } else if (strcmp(args, "stop") == 0) {
        _testHarness->stopTrainRNNoise();
    } else {
        Serial.println(F("[RNNoise] Usage: train rnnoise bg|speech|stop"));
    }
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const ModuleCommand rnCmds[] = {
    { "rnnoise status", "rnnoise status     Show RNNoise state",              cmdRNNoiseStatus },
    { "train rnnoise",  "train rnnoise bg|speech|stop\r\n"
                        "                       bg: record input, silence during speech\r\n"
                        "                       speech: record input during speech\r\n"
                        "                       Auto-cycles every 5 min (20s after boot)", cmdTrainRNNoise },
};

static ModuleInfo rnInfo = {
    "RNNoise", "rnnoise", nullptr,
    rnCmds, 2,
    nullptr, 0
};

const ModuleInfo& Mod_RNNoise::getModuleInfo() {
    _self = this;
    rnInfo.enabledPtr = &enabled;
    return rnInfo;
}
