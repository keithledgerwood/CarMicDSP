// Mod_BaselineNR.h — Module 2: Training-designed deterministic filter bank
//
// Multi-capture consensus training:
//   "train baseline"  Capture 3 sec noise, analyze & design filters
//   "baseline status" Show designed filter chain
//
// Each capture adds to the pool (RAM-only, clears on reboot).
// Filters improve with each additional capture across conditions
// (idle, highway, AC, etc.) — HPF and shelf from averaged spectrum,
// notches only placed where tonal peaks appear in 50%+ of captures.
//
// Training uses 1024-point FFT (46.875 Hz/bin) for sub-100Hz resolution.
// Runtime is pure cascaded biquads — no FFT, no estimation, no artifacts.

#ifndef MOD_BASELINENR_H
#define MOD_BASELINENR_H

#include <AudioStream_F32.h>
#include <arm_math.h>
#include "Framework.h"

#define BASELINE_MAX_NOTCHES  3
#define BASELINE_MAX_CAPTURES 10

// Training FFT — 1024-point for 46.875 Hz/bin resolution at 48kHz
#define BASELINE_TRAIN_FFT    1024
#define BASELINE_TRAIN_HOP    (BASELINE_TRAIN_FFT / 2)
#define BASELINE_TRAIN_BINS   (BASELINE_TRAIN_FFT / 2)

class RecordTap_F32;

class Mod_BaselineNR : public AudioStream_F32 {
public:
    Mod_BaselineNR() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    // Training — multi-capture workflow
    void startCapture();                  // Begin a 3-sec noise capture
    bool isCapturing() const { return capturing; }
    void storeCapture();                  // Called by poll when 3 sec elapsed
    void finishTraining();                // Consensus analysis → design filters

    bool enabled = true;
    bool profileValid = false;

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    // Biquad filter structure
    struct Biquad {
        float b0, b1, b2, a1, a2;
        float x1, x2, y1, y2;
    };

    // Trained profile parameters (stored in EEPROM)
    struct Profile {
        float    hpfCutoff;                        // Hz
        uint8_t  numNotches;                       // 0-3
        float    notchFreqs[BASELINE_MAX_NOTCHES]; // Hz
        float    shelfFreq;                        // Hz
        float    shelfGainDB;                      // dB (negative)
    };
    Profile profile;

    // Capture count — public for status display
    int numCaptures = 0;

private:
    audio_block_f32_t* inputQueueArray[1];

    // Runtime filter bank (computed from profile)
    Biquad hpf1;                                // 4th-order Butterworth HPF
    Biquad hpf2;                                // (two cascaded 2nd-order)
    Biquad notches[BASELINE_MAX_NOTCHES];       // Tonal notch filters
    Biquad lowShelf;                            // Spectral tilt correction

    bool filtersInit = false;

    // Training state — large buffers are in DMAMEM (see .cpp)
    bool     capturing = false;
    uint32_t captureFrames = 0;
    arm_rfft_fast_instance_f32 fftInst;
    bool     fftInitDone = false;
    int      fftInputPos = 0;

    // Analysis constants
    static constexpr float TONAL_PEAK_DB            = 6.0f;   // dB above neighbors
    static constexpr float NOTCH_Q                  = 8.0f;   // Narrow notch
    static constexpr float DEFAULT_HPF              = 80.0f;  // Fallback HPF
    static constexpr float MIN_HPF                  = 40.0f;
    static constexpr float MAX_HPF                  = 150.0f; // Protect voice fundamental
    static constexpr float SHELF_FREQ               = 300.0f;
    static constexpr float MIN_SHELF_TILT_DB        = 3.0f;
    static constexpr float MAX_SHELF_CUT_DB         = -6.0f;
    static constexpr float MIN_TRAIN_FLOOR_DB       = -40.0f;
    static constexpr float CONSENSUS_THRESH         = 0.5f;   // 50% of captures must agree

    // Filter design
    void computeFiltersFromProfile();
    void loadDefaults();
    float processBiquad(Biquad& bq, float x);

    // Consensus analysis
    void analyzeConsensus();

    // Biquad coefficient design
    static void designHPF(Biquad* bq, float freq, float Q, float fs);
    static void designNotch(Biquad* bq, float freq, float Q, float fs);
    static void designLowShelf(Biquad* bq, float freq, float gainDB, float Q, float fs);
};

#endif
