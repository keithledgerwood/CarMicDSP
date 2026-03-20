// Mod_OutputStage.cpp — Module 7: Output level control + test tone
#include "Mod_OutputStage.h"
#include "RecordTap_F32.h"
#include "ConfigStore.h"
#include <Audio.h>
#include <math.h>

// ============================================================================
// APPLY HARDWARE LEVELS
// ============================================================================
void Mod_OutputStage::applyLevels() {
    if (sgtl) {
        sgtl->lineOutLevel(lineOutLevel);
        sgtl->volume(hpVolume);
    }
}

// ============================================================================
// UPDATE — applies digital gain in F32 domain, optional test tone
// ============================================================================
void Mod_OutputStage::update(void) {
    audio_block_f32_t* block = AudioStream_F32::receiveWritable_f32(0);
    if (!block) return;

    float peak = 0.0f;

    for (int i = 0; i < block->length; i++) {
        float s;

        if (toneEnabled) {
            // Generate 1kHz sine at -20dBFS, replacing input signal
            s = TONE_AMP * sinf(tonePhase * 2.0f * M_PI);
            tonePhase += TONE_PHASE_INC;
            if (tonePhase >= 1.0f) tonePhase -= 1.0f;
        } else {
            s = block->data[i];
        }

        s *= outputGain;

        // Comfort noise: prevents head unit AGC from cranking gain
        // during silence. Mimics electret mic self-noise floor.
        // LFSR generates cheap white noise at ~-55dBFS (inaudible).
        comfortLFSR ^= comfortLFSR << 13;
        comfortLFSR ^= comfortLFSR >> 17;
        comfortLFSR ^= comfortLFSR << 5;
        float noise = (float)(int32_t)comfortLFSR * (1.0f / 2147483648.0f);  // ±1.0
        s += noise * COMFORT_NOISE_AMP;

        if (s > 1.0f)  s = 1.0f;
        if (s < -1.0f) s = -1.0f;

        block->data[i] = s;

        float a = fabsf(s);
        if (a > peak) peak = a;
    }
    outputPeak = peak;

    if (recordTap && recordTap->isActive()) recordTap->capture(block->data, block->length);

    AudioStream_F32::transmit(block);
    AudioStream_F32::release(block);
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_OutputStage* _self = nullptr;

static void cmdVol(const char* args) {
    if (!_self) return;
    if (args[0] == '\0') {
        float dB = 20.0f * log10f(_self->outputGain + 1e-8f);
        Serial.printf("[Output] digital gain=%.2f (%.1f dB)\r\n", _self->outputGain, dB);
        return;
    }
    float val = atof(args);
    if (val >= 0.0f && val <= 3.0f) {
        _self->outputGain = val;
        float dB = 20.0f * log10f(val + 1e-8f);
        Serial.printf("[Output] digital gain=%.2f (%.1f dB)\r\n", val, dB);
        ConfigStore::markDirty();
    } else {
        Serial.println(F("[Output] Range: 0.0-3.0 (1.0=unity, 2.0=+6dB)"));
    }
}

static void cmdLineOut(const char* args) {
    if (!_self) return;
    if (args[0] == '\0') {
        Serial.printf("[Output] lineOutLevel=%d\r\n", _self->lineOutLevel);
        return;
    }
    int val = atoi(args);
    if (val >= 0 && val <= 31) {
        _self->lineOutLevel = (uint8_t)val;
        _self->applyLevels();
        Serial.printf("[Output] lineOutLevel=%d\r\n", val);
        ConfigStore::markDirty();
    } else {
        Serial.println(F("[Output] Range: 0-31"));
    }
}

static void cmdHP(const char* args) {
    if (!_self) return;
    if (args[0] == '\0') {
        Serial.printf("[Output] headphone=%.2f\r\n", _self->hpVolume);
        return;
    }
    float val = atof(args);
    if (val >= 0.0f && val <= 1.0f) {
        _self->hpVolume = val;
        _self->applyLevels();
        Serial.printf("[Output] headphone=%.2f\r\n", val);
        ConfigStore::markDirty();
    } else {
        Serial.println(F("[Output] Range: 0.0-1.0"));
    }
}

static void cmdTone(const char* args) {
    if (!_self) return;
    if (strcmp(args, "on") == 0) {
        _self->startTone();
        Serial.println(F("[Output] Tone ON — 1kHz at -20dBFS"));
        Serial.println(F("  Measure AC mV at output jack with multimeter."));
        Serial.printf("  Current: vol=%.2f  lineout=%d\r\n",
            _self->outputGain, _self->lineOutLevel);
    } else if (strcmp(args, "off") == 0) {
        _self->stopTone();
        Serial.println(F("[Output] Tone OFF"));
    } else {
        Serial.println(F("[Output] Usage: tone on | tone off"));
    }
}

// ============================================================================
// MODULE INFO — shortName "" prevents toggle
// ============================================================================
static const float   DEF_GAIN    = 1.0f;
static const uint8_t DEF_LINEOUT = 29;
static const float   DEF_HP_VOL  = 0.5f;

static const ModuleCommand outputCmds[] = {
    { "vol",     "vol <0.0-3.0>     Set digital output gain (1.0=unity)", cmdVol     },
    { "lineout", "lineout <0-31>    Set hardware line-out level",         cmdLineOut },
    { "hp",      "hp <0.0-1.0>      Set headphone volume",               cmdHP      },
    { "tone",    "tone on/off       1kHz test tone for output calibration", cmdTone  },
};

static ModuleSetting outputSettings[] = {
    { 0, nullptr, sizeof(float),   &DEF_GAIN    },
    { 0, nullptr, sizeof(uint8_t), &DEF_LINEOUT },
    { 0, nullptr, sizeof(float),   &DEF_HP_VOL  },
};

static ModuleInfo outputInfo = {
    "OutputStage", "", nullptr,
    outputCmds, 4,
    outputSettings, 3
};

const ModuleInfo& Mod_OutputStage::getModuleInfo() {
    _self = this;
    outputInfo.enabledPtr = &enabled;
    outputSettings[0].valuePtr = &outputGain;
    outputSettings[1].valuePtr = &lineOutLevel;
    outputSettings[2].valuePtr = &hpVolume;
    return outputInfo;
}
