// Mod_VoiceGate.h — Smooth envelope gate driven by RNNoise VAD
//
// Uses RNNoise vadProb for speech detection (no internal VAD):
//   Open:  vadProb > 0.85 (clearly speech)
//   Close: vadProb < 0.50 (not speech)
//   Smooth gain envelope prevents clicks on transitions.
//   500ms hold after speech ends before closing.

#ifndef MOD_VOICEGATE_H
#define MOD_VOICEGATE_H

#include <AudioStream_F32.h>
#include "Framework.h"

class RecordTap_F32;

class Mod_VoiceGate : public AudioStream_F32 {
public:
    Mod_VoiceGate() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool enabled = true;
    bool monitorEnabled = false;

    // VAD source — pointer to RNNoise vadProb
    void setVadSource(volatile float* vad) { vadPtr = vad; }

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    // Public for status display
    bool  gateOpen = false;
    float lastVadProb = 0.0f;

private:
    audio_block_f32_t* inputQueueArray[1];

    // VAD source
    volatile float* vadPtr = nullptr;

    // Gate envelope
    float currentGain = 0.0f;
    bool  prevGateOpen = false;
    int   holdCounter = 0;

    // Thresholds
    static constexpr float VAD_OPEN_THRESH  = 0.85f;
    static constexpr float VAD_CLOSE_THRESH = 0.50f;

    // Envelope parameters
    static constexpr float ATTACK_COEFF     = 0.05f;   // Fast open (~3ms)
    static constexpr float RELEASE_COEFF    = 0.002f;   // Slow close
    static constexpr int   HOLD_SAMPLES     = 24000;    // 500ms at 48kHz
    static constexpr float GATE_FLOOR       = 0.001f;   // -60dB when closed
};

#endif
