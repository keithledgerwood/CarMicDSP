// Mod_VoiceGate.cpp — Smooth envelope gate driven by RNNoise VAD
#include "Mod_VoiceGate.h"
#include "RecordTap_F32.h"
#include <math.h>

// ============================================================================
// UPDATE
// ============================================================================
void Mod_VoiceGate::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    if (!enabled) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    // --- Read VAD probability ---
    float vad = vadPtr ? *vadPtr : 0.0f;
    lastVadProb = vad;

    // --- Gate decision with hysteresis ---
    prevGateOpen = gateOpen;

    if (vad >= VAD_OPEN_THRESH) {
        gateOpen = true;
        holdCounter = HOLD_SAMPLES;
    } else if (vad < VAD_CLOSE_THRESH) {
        if (holdCounter > 0) {
            holdCounter -= block->length;
        } else {
            gateOpen = false;
        }
    } else {
        // Between thresholds — maintain current state, count down hold
        if (gateOpen && holdCounter > 0) {
            holdCounter -= block->length;
            if (holdCounter <= 0) {
                gateOpen = false;
            }
        }
    }

    // --- Monitor: log transitions ---
    if (monitorEnabled) {
        if (gateOpen && !prevGateOpen) {
            Serial.printf("[VoiceGate] OPEN   VAD: %.2f\r\n", vad);
        }
        if (!gateOpen && prevGateOpen) {
            Serial.printf("[VoiceGate] CLOSED VAD: %.2f\r\n", vad);
        }
    }

    // --- Apply smooth gain envelope ---
    for (int i = 0; i < block->length; i++) {
        float target = gateOpen ? 1.0f : GATE_FLOOR;
        float coeff = (target > currentGain) ? ATTACK_COEFF : RELEASE_COEFF;
        currentGain += (target - currentGain) * coeff;

        if (currentGain < GATE_FLOOR) currentGain = GATE_FLOOR;
        if (currentGain > 1.0f)       currentGain = 1.0f;

        block->data[i] *= currentGain;
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_VoiceGate* _self = nullptr;

static void cmdGateStatus(const char* args) {
    (void)args;
    if (!_self) return;
    Serial.printf("[VoiceGate] %s  Gate: %s  VAD: %.2f\r\n",
        _self->enabled ? "ON" : "OFF",
        _self->gateOpen ? "OPEN" : "CLOSED",
        _self->lastVadProb);
    Serial.printf("  Opens at VAD > %.2f  Closes at VAD < %.2f  Hold: 500ms\r\n",
        0.85f, 0.50f);
    Serial.flush();
}

static void cmdGateMonitor(const char* args) {
    (void)args;
    if (!_self) return;
    _self->monitorEnabled = !_self->monitorEnabled;
    Serial.printf("[VoiceGate] Monitor %s\r\n", _self->monitorEnabled ? "ON" : "OFF");
    Serial.flush();
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const ModuleCommand gateCmds[] = {
    { "gate status",  "gate status        Show gate state and VAD level",   cmdGateStatus  },
    { "gate monitor", "gate monitor       Toggle gate transition logging", cmdGateMonitor },
};

static ModuleInfo gateInfo = {
    "VoiceGate", "gate", nullptr,
    gateCmds, 2,
    nullptr, 0
};

const ModuleInfo& Mod_VoiceGate::getModuleInfo() {
    _self = this;
    gateInfo.enabledPtr = &enabled;
    return gateInfo;
}
