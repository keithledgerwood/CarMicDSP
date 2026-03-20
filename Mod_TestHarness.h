// Mod_TestHarness.h — Multi-channel WAV recording and playback
//
// Recording: All active taps interleave into a single WAV file.
//   rec start TAG[,TAG] LABEL → T_LABEL.WAV (N-channel interleaved)
//   rec stop → patches WAV header, writes companion T_LABEL.TXT
//
// Playback: Extracts selected channel to temp mono file, loops via AudioPlaySdRaw.
//   play LABEL [CH] → extracts channel CH (default 1) from T_LABEL.WAV
//   play stop → stops playback, deletes temp file

#ifndef MOD_TESTHARNESS_H
#define MOD_TESTHARNESS_H

#include <Audio.h>
#include <SD.h>
#include "Framework.h"
#include "RecordTap_F32.h"

#define MAX_TAP_SLOTS    12
#define MAX_ACTIVE_TAPS  10

class Mod_RNNoise;

class Mod_TestHarness {
public:
    void init();
    void poll();
    const ModuleInfo& getModuleInfo();

    // Tap slot registration — called from Pipeline.h during setup
    void registerTapSlot(const char* tag, RecordTap_F32** modulePtr);

    // Recording
    void startRecording(const char* tagList, const char* label);
    void stopRecording();
    bool isRecording() const { return numActiveTaps > 0; }

    // RNNoise training — called from RNNoise command handler
    void setRNNoise(Mod_RNNoise* rn) { rnNoise = rn; }
    void startTrainRNNoise(bool bgMode);
    void stopTrainRNNoise();

    // Playback
    void startPlayback(const char* label, int channel);
    void stopPlayback();
    bool isPlaying() const { return playing; }

    void setMixer(AudioMixer4* mix) { mixer = mix; }
    void setPlayer(AudioPlaySdRaw* p) { player = p; }

    // WAV utilities (public — used by serial commands)
    bool readWavHeader(File& f, int& numChannels, uint32_t& dataSize);

private:
    AudioMixer4*        mixer    = nullptr;
    AudioPlaySdRaw*     player   = nullptr;
    Mod_RNNoise*        rnNoise  = nullptr;

    bool  playing = false;
    bool  enabled = true;  // Always true — framework needs it
    char  playFilename[32];

    // Tap slot registry
    struct TapSlot {
        const char*     tag;
        RecordTap_F32** modulePtr;
    };
    TapSlot tapSlots[MAX_TAP_SLOTS];
    int numSlots = 0;

    // Active taps during recording
    struct ActiveTap {
        int            slotIndex;
        RecordTap_F32* tap;         // dynamically allocated
    };
    ActiveTap activeTaps[MAX_ACTIVE_TAPS];
    int       numActiveTaps = 0;

    // Single WAV recording state
    File      recFile;
    byte*     writeBuf;              // dynamically allocated, sized per channel count
    int       writeBufSize;          // actual allocated size
    int       writeBufPos;
    int       maxFramesPerDrain;     // pre-computed: how many frames fit in writeBuf
    uint32_t  framesWritten;         // 128-sample interleaved frames
    char      recLabel[8];           // for companion file
    uint32_t  lastDropCheckMs;
    static const uint32_t DROP_CHECK_INTERVAL = 1000;

    // WAV header
    void writeWavHeader(File& f, int numChannels, uint32_t dataSize);

    // Drain
    void drainLockstep();
    void flushWriteBuffer();

    // Playback helpers
    bool extractChannel(const char* wavPath, int channel, const char* outPath);

    void setLiveMode();
    void setPlaybackMode();
    int  findSlot(const char* tag);

    // RNNoise training auto-cycle state
    bool     rnTrainActive = false;       // training session running
    bool     rnTrainBgMode = false;       // current mode
    bool     rnAutoEnabled = false;       // auto-cycle enabled
    bool     rnBootStartDone = false;    // true after first auto-start attempt
    uint16_t rnTrainSeq = 0;             // file sequence number
    uint32_t rnNextCycleMs = 0;          // when to stop/restart
    static const uint32_t RN_BOOT_DELAY_MS   = 20000;   // 20s after boot
    static const uint32_t RN_CYCLE_INTERVAL  = 300000;   // 5 minutes
};

#endif
