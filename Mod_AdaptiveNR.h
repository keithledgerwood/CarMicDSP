// Mod_AdaptiveNR.h — Adaptive notch filter bank
//
// Sits between BaselineNR and MicEQ. Continuously tracks and removes
// tonal peaks (engine harmonics, alternator whine, etc.) that shift
// with RPM and conditions.
//
// Design:
//   - Captures FFT spectrum every 5 sec during VAD-quiet periods
//   - Maintains sliding window of 15 recent spectra
//   - Finds consensus tonal peaks across recent history
//   - Deploys up to 8 adaptive notch filters that smoothly track peaks
//   - Notches fade in/out based on confidence (no clicks or artifacts)
//   - Detects harmonic series for efficient allocation
//
// Uses 1024-point FFT for 46.875 Hz/bin resolution (sub-bin precision
// via parabolic interpolation). Runtime processing is pure biquads.

#ifndef MOD_ADAPTIVENR_H
#define MOD_ADAPTIVENR_H

#include <AudioStream_F32.h>
#include <arm_math.h>
#include "Framework.h"

#define ADAPT_FFT_SIZE       1024
#define ADAPT_FFT_HOP        (ADAPT_FFT_SIZE / 2)
#define ADAPT_FFT_BINS       (ADAPT_FFT_SIZE / 2)
#define ADAPT_MAX_NOTCHES    8
#define ADAPT_HISTORY        15

// Analysis range: ~94 Hz to ~2000 Hz
#define ADAPT_LO_BIN         2
#define ADAPT_HI_BIN         42
#define ADAPT_NUM_BINS        (ADAPT_HI_BIN - ADAPT_LO_BIN + 1)

class RecordTap_F32;

class Mod_AdaptiveNR : public AudioStream_F32 {
public:
    Mod_AdaptiveNR() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool enabled = true;
    bool monitorEnabled = false;

    // VAD source — pointer to RNNoise vadProb
    void setVadSource(volatile float* vad) { vadPtr = vad; }
    float getVadProb() const { return vadPtr ? *vadPtr : 0.0f; }

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    // Public methods for poll/command access
    void clearState();        // Reset history, notches, and timing
    void poll();              // Called from main loop — drives capture/analysis cycle

    // Status (public for serial display)
    struct NotchInfo {
        bool  active;
        float targetFreq;     // consensus peak frequency
        float currentFreq;    // smoothed tracking frequency
        float confidence;     // fraction of recent spectra with this peak
        float gainEnvelope;   // 0=passthrough, 1=full notch
    };
    NotchInfo notchStatus[ADAPT_MAX_NOTCHES];
    int numActiveNotches = 0;
    int historyCount = 0;     // how many spectra in sliding window

    // Harmonic group info (for status display)
    struct HarmonicGroup {
        float fundamental;
        int   numHarmonics;
    };
    HarmonicGroup harmonicGroups[4];
    int numHarmonicGroups = 0;

    // Biquad (public for static design functions)
    struct Biquad {
        float b0, b1, b2, a1, a2;
        float x1, x2, y1, y2;
    };

private:
    audio_block_f32_t* inputQueueArray[1];

    // VAD
    volatile float* vadPtr = nullptr;

    // Adaptive notch state
    struct AdaptNotch {
        bool  active;
        float targetFreq;
        float currentFreq;
        float confidence;
        float gainEnvelope;    // smooth fade 0→1
        float designedFreq;    // freq biquad is currently designed for
        Biquad bq;
    };
    AdaptNotch notches[ADAPT_MAX_NOTCHES];

    // FFT (1024-point for ~47 Hz/bin resolution)
    arm_rfft_fast_instance_f32 fftInst;
    bool     fftInitDone = false;
    int      fftInputPos = 0;
    // Large FFT buffers are in DMAMEM (see .cpp)

    // Capture accumulator
    uint32_t captureFrames = 0;
    bool     accumulating = false;
    bool     accumComplete = false;
    bool     vadTriggered = false;

    // Sliding window of spectra (analysis range only)
    // Large history buffer is in DMAMEM (see .cpp)
    int      historyWriteIdx = 0;

    // Timing
    uint32_t nextSampleMs = 0;

    // Parameters
    static constexpr float   BIN_HZ          = (float)SAMPLE_RATE / (float)ADAPT_FFT_SIZE;
    static constexpr float   VAD_START_THRESH = 0.6f;   // must be below this to start capture
    static constexpr float   VAD_REJECT_THRESH = 0.8f;  // above this during capture = discard
    static constexpr float   PEAK_DB          = 6.0f;    // prominence threshold
    static constexpr float   NOTCH_Q          = 10.0f;   // narrower than BaselineNR
    static constexpr float   CONSENSUS_THRESH = 0.4f;    // 40% of recent spectra must agree
    static constexpr float   FREQ_SMOOTH      = 0.15f;   // per-analysis frequency tracking
    static constexpr float   ENV_ATTACK       = 0.0004f; // gain envelope attack (~50ms)
    static constexpr float   ENV_RELEASE      = 0.0001f; // gain envelope release (~200ms)
    static constexpr float   FREQ_REDESIGN_HZ = 3.0f;    // redesign biquad when freq drifts this much
    static constexpr float   HARMONIC_TOL     = 0.06f;   // 6% tolerance for harmonic detection
    static constexpr uint32_t SAMPLE_INTERVAL_MS = 5000;
    static constexpr uint32_t RETRY_INTERVAL_MS  = 1000;
    static constexpr uint32_t CAPTURE_DURATION_MS = 500;  // 0.5 sec accumulation
    static constexpr int     TARGET_CAPTURE_FRAMES = (int)(SAMPLE_RATE * 0.5f / ADAPT_FFT_HOP);

    // Methods
    void initFFT();
    void startAccumulation();
    void storeAndAnalyze();
    void findConsensusPeaks();
    void detectHarmonics();
    void updateNotchTargets();
    float parabolicInterp(float alpha, float beta, float gamma);

    static void designNotch(Biquad* bq, float freq, float Q, float fs);
};

#endif
