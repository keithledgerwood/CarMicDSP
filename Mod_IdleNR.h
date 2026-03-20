// Mod_IdleNR.h — Module 3: Continuous spectral subtraction of driving noise
#ifndef MOD_IDLENR_H
#define MOD_IDLENR_H

#include <AudioStream_F32.h>
#include <arm_math.h>
#include <math.h>
#include "Framework.h"

class RecordTap_F32;

class Mod_IdleNR : public AudioStream_F32 {
public:
    Mod_IdleNR() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool enabled = true;
    bool profileSeeded = false;
    bool monitorEnabled = false;
    float noiseEst[FFT_BINS];

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    void startTraining();
    bool isTraining() const { return training; }
    void finishTraining();

    float getNoiseFloorDB() const {
        float total = 0.0f;
        for (int k = 0; k < FFT_BINS; k++) total += noiseEst[k];
        return (total > 1e-15f) ? 10.0f * log10f(total / FFT_BINS) : -80.0f;
    }

private:
    audio_block_f32_t* inputQueueArray[1];

    // FFT
    arm_rfft_fast_instance_f32 fftInst;
    float windowFunc[FFT_SIZE];
    float inputBuffer[FFT_SIZE];
    float outputBuffer[FFT_HOP];
    float overlapBuffer[FFT_HOP];
    float fftWork[FFT_SIZE * 2];
    int   inputPos = 0;
    int   outputPos = 0;
    bool  hasOverlap = false;
    bool  hasOutput  = false;
    bool  initialized = false;

    // Per-bin state
    float prevGain[FFT_BINS];
    float prevSNRpost[FFT_BINS];
    bool  internalSpeech = false;
    bool  prevInternalSpeech = false;  // Transition detection

    // Trained anchor
    float trainedProfile[FFT_BINS];

    // Training
    bool     training = false;
    float    trainAccum[FFT_BINS];
    uint32_t trainFrames = 0;

    // Parameters
    static constexpr float ALPHA              = 0.98f;
    static constexpr float BETA_SILENCE_DOWN  = 0.08f;   // Fast downward during silence
    static constexpr float BETA_SILENCE_UP    = 0.005f;  // Very slow upward during silence
    static constexpr float BETA_SPEECH        = 0.02f;   // Conservative during speech
    static constexpr float OVER_SUB_SILENCE   = 3.0f;
    static constexpr float OVER_SUB_SPEECH    = 2.0f;
    static constexpr float FLOOR_SILENCE      = 0.01f;   // -40dB
    static constexpr float FLOOR_SPEECH       = 0.05f;   // -26dB
    static constexpr float ENERGY_GATE_DB     = 6.0f;
    static constexpr float VAD_OPEN           = 0.4f;
    static constexpr float VAD_CLOSE          = 0.2f;
    static constexpr int   VOICE_BIN_LO       = 2;
    static constexpr int   VOICE_BIN_HI       = 44;
    static constexpr float CEILING_FACTOR     = 4.0f;    // +6dB max above trained

    void initFFT();
    void processFrame();
};

#endif
