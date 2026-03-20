// Mod_InputCond.cpp — Module 1: Input conditioning
//
// Fixed filters: 4th-order HPF 80Hz + 4th-order LPF 9kHz + notch 129Hz
// Auto-gain: reduces lineInLevel when clipping detected
#include "Mod_InputCond.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <Audio.h>
#include <math.h>

// ============================================================================
// BIQUAD DESIGN — Audio EQ Cookbook
// ============================================================================
static void designHPF(Mod_InputCond::Biquad* bq, float freq, float Q, float fs) {
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float a0 = 1.0f + alpha;
    bq->b0 =  (1.0f + cosw) / 2.0f / a0;
    bq->b1 = -(1.0f + cosw)        / a0;
    bq->b2 =  (1.0f + cosw) / 2.0f / a0;
    bq->a1 = (-2.0f * cosw)        / a0;
    bq->a2 = (1.0f - alpha)        / a0;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

static void designLPF(Mod_InputCond::Biquad* bq, float freq, float Q, float fs) {
    float w0 = 2.0f * M_PI * freq / fs;
    float cosw = cosf(w0);
    float sinw = sinf(w0);
    float alpha = sinw / (2.0f * Q);
    float a0 = 1.0f + alpha;
    bq->b0 =  (1.0f - cosw) / 2.0f / a0;
    bq->b1 =  (1.0f - cosw)        / a0;
    bq->b2 =  (1.0f - cosw) / 2.0f / a0;
    bq->a1 = (-2.0f * cosw)        / a0;
    bq->a2 = (1.0f - alpha)        / a0;
    bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

static void designNotch(Mod_InputCond::Biquad* bq, float freq, float Q, float fs) {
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

// ============================================================================
// INIT FILTERS
// ============================================================================
void Mod_InputCond::initFilters() {
    const float fs = SAMPLE_RATE_F;

    // 4th-order Butterworth HPF at 80Hz (two cascaded 2nd-order sections)
    designHPF(&hpf1, 80.0f, 0.5412f, fs);
    designHPF(&hpf2, 80.0f, 1.3066f, fs);

    // 4th-order Butterworth LPF at 9kHz (two cascaded 2nd-order sections)
    designLPF(&lpf1, 9000.0f, 0.5412f, fs);
    designLPF(&lpf2, 9000.0f, 1.3066f, fs);

    // Notch at 129Hz, Q=10
    designNotch(&notch129, 129.0f, 10.0f, fs);

    filtersInit = true;
}

// ============================================================================
// UPDATE
// ============================================================================
void Mod_InputCond::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    // Raw tap — capture unprocessed input from toFloat
    if (rawTap && rawTap->isActive()) rawTap->capture(block->data, block->length);

    if (!enabled) {
        if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);
        AudioStream_F32::transmit(block);
        AudioStream_F32::release(block);
        return;
    }

    if (!filtersInit) initFilters();

    float peak = 0.0f;

    for (int i = 0; i < block->length; i++) {
        float x = block->data[i];

        // HPF 80Hz (4th-order Butterworth)
        x = processBiquad(hpf1, x);
        x = processBiquad(hpf2, x);

        // LPF 9kHz (4th-order Butterworth)
        x = processBiquad(lpf1, x);
        x = processBiquad(lpf2, x);

        // Notch 129Hz
        x = processBiquad(notch129, x);

        block->data[i] = x;

        float absX = fabsf(x);
        if (absX > peak) peak = absX;
    }

    peakLevel = peak;

    // Auto-gain: reduce lineInLevel if clipping detected
    if (autoGainEnabled && sgtl && peak > 0.95f) {
        uint32_t now = millis();
        if (lineInLevel > 0 && (now - lastGainChange >= GAIN_COOLDOWN)) {
            lineInLevel--;
            applyLineInLevels();
            lastGainChange = now;
            Serial.printf("[InputCond] Clipping! lineInLevel(L) reduced to %d\r\n", lineInLevel);
            Serial.flush();
            ConfigStore::markDirty();
        }
    }

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// APPLY LINE-IN LEVELS — independent L/R
// ============================================================================
void Mod_InputCond::applyLineInLevels() {
    if (sgtl) {
        // SGTL5000 L/R register mapping is reversed from I2S channel assignment
        sgtl->lineInLevel(lineInLevelR, lineInLevel);
    }
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_InputCond* _self = nullptr;

static void cmdInput(const char* args) {
    if (!_self) return;
    if (args[0] == '\0') {
        Serial.printf("[InputCond] lineInLevel: L=%d  R=%d  peak=%.3f  auto=%s\r\n",
            _self->lineInLevel, _self->lineInLevelR, _self->peakLevel,
            _self->autoGainEnabled ? "ON" : "OFF");
        return;
    }
    if (strcmp(args, "auto") == 0) {
        _self->autoGainEnabled = true;
        Serial.println(F("[InputCond] Auto-gain enabled (left channel only)."));
        ConfigStore::markDirty();
        return;
    }
    // "input r <val>" — set right channel (AEC reference)
    if (args[0] == 'r' && args[1] == ' ') {
        int val = atoi(args + 2);
        if (val >= 0 && val <= 15) {
            _self->lineInLevelR = val;
            _self->applyLineInLevels();
            Serial.printf("[InputCond] lineInLevel(R)=%d (AEC reference)\r\n", val);
            ConfigStore::markDirty();
        } else {
            Serial.println(F("[InputCond] Range: 0-15"));
        }
        return;
    }
    int val = atoi(args);
    if (val >= 0 && val <= 15) {
        _self->lineInLevel = val;
        _self->autoGainEnabled = false;
        _self->applyLineInLevels();
        Serial.printf("[InputCond] lineInLevel(L)=%d (auto-gain disabled)\r\n", val);
        ConfigStore::markDirty();
    } else {
        Serial.println(F("[InputCond] Range: 0-15"));
    }
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const uint8_t DEF_LINE_IN   = 15;
static const uint8_t DEF_LINE_IN_R = 5;
static const bool    DEF_AUTO_GAIN = true;

static const ModuleCommand inputCmds[] = {
    { "input", "input [0-15|r 0-15|auto]  Set L/R input level", cmdInput },
};

static ModuleSetting inputSettings[] = {
    { 0, nullptr, sizeof(uint8_t), &DEF_LINE_IN   },
    { 0, nullptr, sizeof(uint8_t), &DEF_LINE_IN_R },
    { 0, nullptr, sizeof(bool),    &DEF_AUTO_GAIN  },
};

static ModuleInfo inputInfo = {
    "InputCond", "input", nullptr,
    inputCmds, 1,
    inputSettings, 3
};

const ModuleInfo& Mod_InputCond::getModuleInfo() {
    _self = this;
    inputInfo.enabledPtr = &enabled;
    inputSettings[0].valuePtr = &lineInLevel;
    inputSettings[1].valuePtr = &lineInLevelR;
    inputSettings[2].valuePtr = &autoGainEnabled;
    return inputInfo;
}
