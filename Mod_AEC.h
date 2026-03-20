// Mod_AEC.h — Acoustic Echo Cancellation with delay compensation
//
// Architecture: Pre-delay line + NLMS + Residual Echo Suppressor
//   - Delay line: compensates 175ms bulk delay (CarPlay USB + DAC + acoustic)
//   - NLMS: 15-partition FDAF catches the 30ms echo tail
//   - Polarity inversion: echo is phase-inverted (measured)
//   - Residual suppressor: spectral gate on NLMS residual
//   - Calibration: magnitude-only H(f) for spectral pre-shaping

#ifndef MOD_AEC_H
#define MOD_AEC_H

#include <AudioStream_F32.h>
#include <arm_math.h>
#include "Framework.h"

#define AEC_BLOCK     128
#define AEC_FFT_SIZE  256
#define AEC_NUM_PARTS 15         // 15 x 128 = 1920 samples = 40ms tail
#define AEC_BINS      (AEC_FFT_SIZE / 2)  // 128 usable bins

// Delay line: 200ms max at 48kHz = 9600 samples
#define AEC_DELAY_MAX      9600
#define AEC_DELAY_DEFAULT  8320  // 65 blocks = 173ms

class RecordTap_F32;

class Mod_AEC : public AudioStream_F32 {
public:
    Mod_AEC() : AudioStream_F32(2, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool enabled = true;
    bool suppressionEnabled = true;  // Residual echo suppressor

    // Calibration
    void startCalibration();
    void analyzeCalibration();
    bool calibrating = false;
    bool calibrated  = false;
    bool calPendingSave = false;  // Deferred to loop context

    // Delay compensation
    int preDelaySamples = AEC_DELAY_DEFAULT;
    void resetFilter();
    void saveCalibration();
    void loadCalibration();

    // Status (public for display)
    float echoReturnLoss = 0.0f;
    float peakERLE = 0.0f;       // Best ERLE achieved (survives silence)
    bool  filterConverged = false;
    float lastMu = 0.0f;
    float lastRefPow = 0.0f;
    float lastErrPow = 0.0f;
    float noiseFloorEst = 0.0f;
    bool  dtalkDetected = false;
    int   calFrameCount = 0;
    float lastSuppGain = 1.0f;   // Residual suppressor gain for display

    // Recording taps
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32* refTap    = nullptr;
    RecordTap_F32** tapPtr()    { return &recordTap; }
    RecordTap_F32** refTapPtr() { return &refTap; }

private:
    audio_block_f32_t* inputQueueArray[2];

    // FFT instance
    arm_rfft_fast_instance_f32 fftInst;
    bool fftInitDone = false;

    // Delay line
    int delayWritePos = 0;
    bool delayLineFull = false;

    // Overlap-save buffers
    float micOlap[AEC_FFT_SIZE];
    float refOlap[AEC_FFT_SIZE];

    // Delayed ref temp buffer
    float delayedRef[AEC_BLOCK];

    // Reference FFT history
    int refWriteIdx = 0;

    // Smoothed power per partition
    float partitionPower[AEC_NUM_PARTS];

    // ERLE smoothing
    float smoothMicPow = 0.0f;
    float smoothErrPow = 0.0f;

    // Internal double-talk detection
    float errNoiseFloor = 1e-6f;
    float smoothRefPow  = 0.0f;

    // Residual echo suppressor
    float smoothRefSpec[AEC_BINS];  // Smoothed reference spectrum for suppression
    float smoothSuppGain = 1.0f;   // Smoothed overall suppression gain

    // Calibration timing
    uint32_t calStartMs = 0;
    static constexpr uint32_t CAL_DURATION_MS = 10000;

    // NLMS parameters
    static constexpr float MU_MAX           = 0.08f;   // Deeper convergence (was 0.12)
    static constexpr float MU_CONVERGED     = 0.03f;
    static constexpr float MU_MIN           = 0.005f;
    static constexpr float MU_DTALK         = 0.01f;
    static constexpr float DELTA            = 1e-8f;
    static constexpr float POWER_SMOOTH     = 0.9f;
    static constexpr float ERLE_SMOOTH      = 0.95f;
    static constexpr float CONVERGE_ERLE_DB = 6.0f;
    static constexpr float DTALK_ENABLE_ERLE = 3.0f;
    static constexpr float WEIGHT_LEAK      = 0.9999f;

    // Double-talk detector
    static constexpr float REF_ACTIVE_THRESH = 1e-3f;
    static constexpr float DTALK_RATIO_DB    = 10.0f;
    static constexpr float FLOOR_DOWN        = 0.05f;
    static constexpr float FLOOR_UP          = 0.002f;
    static constexpr float REF_SMOOTH        = 0.8f;

    // Residual echo suppressor parameters
    static constexpr float RES_SPEC_SMOOTH   = 0.85f;  // Reference spectrum smoothing
    static constexpr float RES_MAX_SUPP_DB   = -30.0f; // Max suppression depth
    static constexpr float RES_GAIN_SMOOTH   = 0.7f;   // Gain transition smoothing
    static constexpr float RES_ONSET_DB      = -20.0f;  // Ref power to start suppressing
    static constexpr float RES_OVER_EST      = 4.0f;   // Echo overestimation (aggressive)

    // Comfort gate — kills musical noise below voice threshold
    static constexpr float COMFORT_GATE_THRESH_DB = -38.0f;  // Below this, gate to zero

    // Calibration
    static constexpr float CAL_MAX_GAIN_DB  = 40.0f;

    void initFFT();
    void applyCorrection(float* refFFT);
    void applyResidualSuppression(float* errFFT, bool refActive);
};

#endif
