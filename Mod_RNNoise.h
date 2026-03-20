// Mod_RNNoise.h — Neural network noise suppression (RNNoise v0.1.1)
//
// Wraps the xiph.org RNNoise library as an AudioStream_F32 module.
// RNNoise processes 480-sample frames at 48kHz. Our pipeline now runs
// at 48kHz natively, matching RNNoise's design frequency for optimal
// band alignment and suppression quality.
//
// RNNoise outputs per-band gains AND a VAD probability, handling both
// stationary noise, non-stationary noise (rattles, bumps, wind), and
// voice activity detection in a single neural network inference.
//
// BSD license — see rnnoise source files for details.

#ifndef MOD_RNNOISE_H
#define MOD_RNNOISE_H

#include <AudioStream_F32.h>
#include "Framework.h"

// Forward declare — defined in denoise.c
struct DenoiseState;

class RecordTap_F32;
class Mod_TestHarness;

class Mod_RNNoise : public AudioStream_F32 {
public:
    Mod_RNNoise() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool  enabled = true;
    float vadProb = 0.0f;
    bool  initialized = false;

    // Recording tap (captures output by default)
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    // Training capture mode — controlled by TestHarness
    bool  trainCaptureInput = false;   // tap gets pre-processing input
    bool  trainBgMode = false;         // silence frames where VAD > 0.5
    float trainInputSave[128];         // saved input before RNNoise modifies block

    void setTestHarness(Mod_TestHarness* th);

private:
    audio_block_f32_t* inputQueueArray[1];

    // RNNoise state (allocated on first use via malloc in RAM2)
    DenoiseState* rnState = nullptr;

    // Frame buffering: 128-sample blocks → 480-sample RNNoise frames
    static constexpr int RNNOISE_FRAME = 480;
    float inBuf[RNNOISE_FRAME];     // Accumulate input samples
    float outBuf[RNNOISE_FRAME];    // Buffered output samples
    int   inBufPos  = 0;
    int   outBufPos = 0;
    bool  hasOutput = false;

    void initRNNoise();
};

#endif
