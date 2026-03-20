// Mod_TestHarness.cpp — Multi-channel WAV recording and playback
#include "Mod_TestHarness.h"
#include "Mod_RNNoise.h"
#include <SPI.h>
#include <string.h>

// ============================================================================
// INIT
// ============================================================================
void Mod_TestHarness::init() {
    playing = false;
    numActiveTaps = 0;
    writeBuf = nullptr;
    writeBufPos = 0;
    framesWritten = 0;
    lastDropCheckMs = 0;
    rnTrainActive = false;
    rnTrainBgMode = false;
    rnAutoEnabled = false;
    rnBootStartDone = false;
    rnTrainSeq = 0;
    rnNextCycleMs = 0;
    memset(playFilename, 0, sizeof(playFilename));
    memset(recLabel, 0, sizeof(recLabel));

    // Scan SD for existing training files to seed sequence number
    // Looks for T_BG*.WAV and T_SP*.WAV, finds highest NNN
    File root = SD.open("/");
    if (root) {
        File entry;
        while ((entry = root.openNextFile())) {
            const char* name = entry.name();
            // Match T_BG or T_SP prefix, extract 3-digit sequence
            if (name[0] == 'T' && name[1] == '_' &&
                (name[2] == 'B' || name[2] == 'S') &&
                strlen(name) >= 10) {
                // T_BG001.WAV or T_SP001.WAV — digits at positions 4,5,6
                int seq = 0;
                bool valid = true;
                for (int i = 4; i < 7 && name[i]; i++) {
                    if (name[i] >= '0' && name[i] <= '9') {
                        seq = seq * 10 + (name[i] - '0');
                    } else {
                        valid = false;
                        break;
                    }
                }
                if (valid && seq > rnTrainSeq) {
                    rnTrainSeq = seq;
                }
            }
            entry.close();
        }
        root.close();
        if (rnTrainSeq > 0) {
            Serial.printf("[Test] Found existing training files, resuming at seq #%u\r\n",
                (unsigned)rnTrainSeq);
        }
    }
}

// ============================================================================
// TAP SLOT REGISTRATION
// ============================================================================
void Mod_TestHarness::registerTapSlot(const char* tag, RecordTap_F32** modulePtr) {
    if (numSlots >= MAX_TAP_SLOTS) return;
    tapSlots[numSlots].tag = tag;
    tapSlots[numSlots].modulePtr = modulePtr;
    numSlots++;
}

int Mod_TestHarness::findSlot(const char* tag) {
    for (int i = 0; i < numSlots; i++) {
        if (strcmp(tapSlots[i].tag, tag) == 0) return i;
    }
    return -1;
}

// ============================================================================
// SOURCE SWITCHING
// ============================================================================
void Mod_TestHarness::setLiveMode() {
    if (mixer) {
        mixer->gain(0, 1.0f);
        mixer->gain(1, 0.0f);
    }
}

void Mod_TestHarness::setPlaybackMode() {
    if (mixer) {
        mixer->gain(0, 0.0f);
        mixer->gain(1, 1.0f);
    }
}

// ============================================================================
// WAV HEADER — 44-byte standard PCM header
// ============================================================================
void Mod_TestHarness::writeWavHeader(File& f, int numChannels, uint32_t dataSize) {
    uint32_t sampleRate = SAMPLE_RATE;
    uint16_t bitsPerSample = 16;
    uint16_t blockAlign = numChannels * (bitsPerSample / 8);
    uint32_t byteRate = sampleRate * blockAlign;
    uint32_t chunkSize = 36 + dataSize;

    f.seek(0);
    f.write("RIFF", 4);
    f.write((byte*)&chunkSize, 4);
    f.write("WAVE", 4);
    f.write("fmt ", 4);
    uint32_t fmtSize = 16;
    f.write((byte*)&fmtSize, 4);
    uint16_t audioFormat = 1;  // PCM
    f.write((byte*)&audioFormat, 2);
    uint16_t nc = numChannels;
    f.write((byte*)&nc, 2);
    f.write((byte*)&sampleRate, 4);
    f.write((byte*)&byteRate, 4);
    f.write((byte*)&blockAlign, 2);
    f.write((byte*)&bitsPerSample, 2);
    f.write("data", 4);
    f.write((byte*)&dataSize, 4);
}

// ============================================================================
// READ WAV HEADER — extract channel count and data size
// ============================================================================
bool Mod_TestHarness::readWavHeader(File& f, int& numChannels, uint32_t& dataSize) {
    byte hdr[44];
    f.seek(0);
    if (f.read(hdr, 44) != 44) return false;
    if (memcmp(hdr, "RIFF", 4) != 0) return false;
    if (memcmp(hdr + 8, "WAVE", 4) != 0) return false;
    if (memcmp(hdr + 12, "fmt ", 4) != 0) return false;

    numChannels = hdr[22] | (hdr[23] << 8);
    dataSize = hdr[40] | (hdr[41] << 8) | (hdr[42] << 16) | (hdr[43] << 24);
    return true;
}

// ============================================================================
// RECORDING — START
// ============================================================================
void Mod_TestHarness::startRecording(const char* tagList, const char* label) {
    if (playing) {
        Serial.println(F("[Test] Stop playback before recording."));
        return;
    }
    if (numActiveTaps > 0) {
        Serial.println(F("[Test] Already recording. Use 'rec stop' first."));
        return;
    }
    if (!label || label[0] == '\0') {
        Serial.println(F("[Test] Usage: rec start TAG[,TAG] LABEL"));
        return;
    }

    // Parse comma-separated tag list, build tap array
    char tagBuf[64];
    strncpy(tagBuf, tagList, sizeof(tagBuf) - 1);
    tagBuf[sizeof(tagBuf) - 1] = '\0';

    // First pass: validate tags and allocate taps
    char* saveptr = nullptr;
    char* tok = strtok_r(tagBuf, ",", &saveptr);

    while (tok && numActiveTaps < MAX_ACTIVE_TAPS) {
        while (*tok == ' ') tok++;

        int slotIdx = findSlot(tok);
        if (slotIdx < 0) {
            Serial.printf("[Test] Unknown tap: '%s'\r\n", tok);
            tok = strtok_r(nullptr, ",", &saveptr);
            continue;
        }

        // Reject duplicate tags — same modulePtr would break lockstep
        bool dup = false;
        for (int i = 0; i < numActiveTaps; i++) {
            if (activeTaps[i].slotIndex == slotIdx) {
                Serial.printf("[Test] Duplicate tap '%s' — skipped.\r\n", tok);
                dup = true;
                break;
            }
        }
        if (dup) {
            tok = strtok_r(nullptr, ",", &saveptr);
            continue;
        }

        RecordTap_F32* tap = new RecordTap_F32();
        if (!tap) {
            Serial.println(F("[Test] Failed to allocate tap."));
            tok = strtok_r(nullptr, ",", &saveptr);
            continue;
        }

        activeTaps[numActiveTaps].slotIndex = slotIdx;
        activeTaps[numActiveTaps].tap = tap;
        numActiveTaps++;

        tok = strtok_r(nullptr, ",", &saveptr);
    }

    if (numActiveTaps == 0) {
        Serial.println(F("[Test] No valid taps."));
        return;
    }

    // Allocate write buffer — sized for channel count so drain never flushes
    // Target: hold 32 interleaved frames per drain cycle for efficient SD writes
    int frameBytes = 128 * numActiveTaps * 2;
    writeBufSize = frameBytes * 32;
    if (writeBufSize < 16384) writeBufSize = 16384;  // Minimum 16KB
    if (writeBufSize > 65536) writeBufSize = 65536;  // Cap at 64KB
    maxFramesPerDrain = writeBufSize / frameBytes;

    writeBuf = new byte[writeBufSize];
    if (!writeBuf) {
        Serial.println(F("[Test] Failed to allocate write buffer."));
        for (int i = 0; i < numActiveTaps; i++) {
            delete activeTaps[i].tap;
        }
        numActiveTaps = 0;
        return;
    }
    writeBufPos = 0;
    framesWritten = 0;

    // Save label for companion file
    snprintf(recLabel, sizeof(recLabel), "%.6s", label);

    // Build WAV filename
    char filename[32];
    snprintf(filename, sizeof(filename), "T_%.6s.WAV", label);
    for (char* p = filename; *p; p++) {
        if (*p >= 'a' && *p <= 'z') *p -= 32;
    }

    if (SD.exists(filename)) SD.remove(filename);

    recFile = SD.open(filename, FILE_WRITE);
    if (!recFile) {
        Serial.printf("[Test] Failed to open %s\r\n", filename);
        delete[] writeBuf;
        writeBuf = nullptr;
        for (int i = 0; i < numActiveTaps; i++) {
            delete activeTaps[i].tap;
        }
        numActiveTaps = 0;
        return;
    }

    // Prime SD — force FAT cluster allocation before capture starts
    {
        byte zeros[512];
        memset(zeros, 0, sizeof(zeros));
        recFile.write(zeros, sizeof(zeros));
        recFile.flush();
    }

    // Write WAV header with placeholder data size (will be patched on stop)
    writeWavHeader(recFile, numActiveTaps, 0);

    // Print channel map
    Serial.printf("[Test] Recording → %s (%d ch)\r\n", filename, numActiveTaps);
    for (int i = 0; i < numActiveTaps; i++) {
        const char* tag = tapSlots[activeTaps[i].slotIndex].tag;
        Serial.printf("[Test]   Ch %d: %s\r\n", i + 1, tag);
    }

    // Arm all taps atomically
    for (int i = 0; i < numActiveTaps; i++) {
        *(tapSlots[activeTaps[i].slotIndex].modulePtr) = activeTaps[i].tap;
        activeTaps[i].tap->begin();
    }
    lastDropCheckMs = millis();
}

// ============================================================================
// RECORDING — STOP
// ============================================================================
void Mod_TestHarness::stopRecording() {
    if (numActiveTaps == 0) {
        Serial.println(F("[Test] Not recording."));
        return;
    }

    Serial.printf("[Test] Stopping %d tap(s)...\r\n", numActiveTaps);
    Serial.flush();

    // End all taps (stops ISR capture)
    for (int i = 0; i < numActiveTaps; i++) {
        activeTaps[i].tap->end();
    }
    Serial.println(F("[Test] Taps ended."));
    Serial.flush();

    // Final drain + flush
    drainLockstep();
    Serial.println(F("[Test] Drain complete."));
    Serial.flush();

    flushWriteBuffer();
    Serial.println(F("[Test] Flush complete."));
    Serial.flush();

    // Compute data size and patch WAV header
    uint32_t dataSize = (uint32_t)framesWritten * 128U * (uint32_t)numActiveTaps * 2U;
    Serial.printf("[Test] Patching WAV header: %u frames, %u bytes data\r\n",
        (unsigned)framesWritten, (unsigned)dataSize);
    Serial.flush();

    writeWavHeader(recFile, numActiveTaps, dataSize);
    Serial.println(F("[Test] Header patched."));
    Serial.flush();

    uint32_t fileSize = recFile.size();
    recFile.close();
    Serial.printf("[Test] File closed. %u bytes.\r\n", (unsigned)fileSize);
    Serial.flush();

    float seconds = (float)(framesWritten * 128) / SAMPLE_RATE_F;
    Serial.printf("[Test] Stopped. %.1f sec, %u frames", seconds, (unsigned)framesWritten);

    // Report drops per tap
    bool anyDrops = false;
    for (int i = 0; i < numActiveTaps; i++) {
        uint32_t drops = activeTaps[i].tap->dropCount;
        if (drops > 0) {
            if (!anyDrops) { Serial.print(", drops:"); anyDrops = true; }
            const char* tag = tapSlots[activeTaps[i].slotIndex].tag;
            Serial.printf(" %s=%u", tag, (unsigned)drops);
        }
    }

    // Report peak fill
    int maxHW = 0;
    for (int i = 0; i < numActiveTaps; i++) {
        if (activeTaps[i].tap->highWater > maxHW)
            maxHW = activeTaps[i].tap->highWater;
    }
    Serial.printf(", peak fill %d/%d\r\n", maxHW, (int)RecordTap_F32::QUEUE_SIZE);
    Serial.flush();

    // Print channel map
    Serial.println(F("[Test] Channel map:"));
    for (int i = 0; i < numActiveTaps; i++) {
        const char* tag = tapSlots[activeTaps[i].slotIndex].tag;
        Serial.printf("[Test]   Ch %d: %s\r\n", i + 1, tag);
    }
    Serial.flush();

    // Write companion text file
    Serial.println(F("[Test] Writing companion TXT..."));
    Serial.flush();
    {
        char txtName[32];
        snprintf(txtName, sizeof(txtName), "T_%.6s.TXT", recLabel);
        for (char* p = txtName; *p; p++) {
            if (*p >= 'a' && *p <= 'z') *p -= 32;
        }
        if (SD.exists(txtName)) SD.remove(txtName);
        File txt = SD.open(txtName, FILE_WRITE);
        if (txt) {
            char wavName[32];
            snprintf(wavName, sizeof(wavName), "T_%.6s.WAV", recLabel);
            for (char* p = wavName; *p; p++) {
                if (*p >= 'a' && *p <= 'z') *p -= 32;
            }
            txt.print(wavName);
            txt.println(" Channel Map");
            for (int i = 0; i < numActiveTaps; i++) {
                const char* tag = tapSlots[activeTaps[i].slotIndex].tag;
                txt.print("Ch ");
                txt.print(i + 1);
                txt.print(": ");
                txt.println(tag);
            }
            txt.print(seconds, 1);
            txt.print(" sec, 48000 Hz, 16-bit, ");
            txt.print(numActiveTaps);
            txt.println(" channels");
            txt.close();
            Serial.println(F("[Test] TXT written."));
        } else {
            Serial.println(F("[Test] TXT open failed (non-fatal)."));
        }
        Serial.flush();
    }

    // Clear RNNoise training flags if applicable
    if (rnTrainActive && rnNoise) {
        rnNoise->trainCaptureInput = false;
        rnNoise->trainBgMode = false;
    }

    // Disconnect taps and free
    Serial.println(F("[Test] Freeing taps..."));
    Serial.flush();
    for (int i = 0; i < numActiveTaps; i++) {
        *(tapSlots[activeTaps[i].slotIndex].modulePtr) = nullptr;
        delete activeTaps[i].tap;
        activeTaps[i].tap = nullptr;
    }
    numActiveTaps = 0;

    delete[] writeBuf;
    writeBuf = nullptr;

    Serial.println(F("[Test] Recording stopped."));
    Serial.flush();
}

// ============================================================================
// RNNOISE TRAINING — start/stop/auto-cycle
// ============================================================================
void Mod_TestHarness::startTrainRNNoise(bool bgMode) {
    if (!rnNoise) {
        Serial.println(F("[Test] RNNoise not connected."));
        return;
    }
    if (numActiveTaps > 0) {
        Serial.println(F("[Test] Stop current recording first."));
        return;
    }

    rnTrainBgMode = bgMode;

    // Build sequential label: BG001, BG002... or SP001, SP002...
    char label[8];
    rnTrainSeq++;
    snprintf(label, sizeof(label), "%s%03u",
        bgMode ? "BG" : "SP", (unsigned)(rnTrainSeq % 1000));

    // Set RNNoise to capture input
    rnNoise->trainCaptureInput = true;
    rnNoise->trainBgMode = bgMode;

    // Start recording on the rnnoise tap
    startRecording("rnnoise", label);

    if (numActiveTaps > 0) {
        rnTrainActive = true;
        rnAutoEnabled = true;
        rnNextCycleMs = millis() + RN_CYCLE_INTERVAL;
        Serial.printf("[Test] RNNoise %s training started (auto-cycle 5 min, seq #%u)\r\n",
            bgMode ? "bg" : "speech", (unsigned)rnTrainSeq);
    } else {
        // startRecording failed — clean up
        rnNoise->trainCaptureInput = false;
        rnNoise->trainBgMode = false;
        Serial.println(F("[Test] RNNoise training failed to start."));
    }
}

void Mod_TestHarness::stopTrainRNNoise() {
    if (!rnTrainActive) {
        Serial.println(F("[Test] RNNoise training not active."));
        return;
    }

    rnAutoEnabled = false;
    stopRecording();
    rnTrainActive = false;
    Serial.println(F("[Test] RNNoise training stopped."));
}

// ============================================================================
// LOCKSTEP DRAIN — interleave all taps into write buffer
//
// Uses MAX available across taps (not min). Taps with data get read;
// taps without data get silence (zeros) for that channel. This prevents
// one stalled tap from blocking all others. NEVER does SD I/O — poll()
// flushes after this returns.
// ============================================================================
static const int16_t SILENCE_BLOCK[128] = {0};

void Mod_TestHarness::drainLockstep() {
    int N = numActiveTaps;
    if (N == 0) return;

    // Snapshot: drain as many frames as the fullest tap has
    int framesToDrain = 0;
    for (int i = 0; i < N; i++) {
        int a = activeTaps[i].tap->available();
        if (a > framesToDrain) framesToDrain = a;
    }
    if (framesToDrain == 0) return;

    // Cap to what fits in the write buffer
    int frameBytes = 128 * N * sizeof(int16_t);
    int spaceLeft = writeBufSize - writeBufPos;
    int fitFrames = spaceLeft / frameBytes;
    if (framesToDrain > fitFrames) framesToDrain = fitFrames;
    if (framesToDrain == 0) return;  // Buffer full — poll() will flush

    for (int f = 0; f < framesToDrain; f++) {
        // For each tap: use real data if available, silence if not
        const int16_t* src[MAX_ACTIVE_TAPS];
        bool hasData[MAX_ACTIVE_TAPS];
        int len = 128;

        for (int i = 0; i < N; i++) {
            if (activeTaps[i].tap->available() > 0) {
                src[i] = activeTaps[i].tap->readBuffer();
                len = activeTaps[i].tap->readLength();
                hasData[i] = true;
            } else {
                src[i] = SILENCE_BLOCK;
                hasData[i] = false;
            }
        }

        // Interleave: [ch0_s0, ch1_s0, ..., chN-1_s0, ch0_s1, ...]
        int16_t* dst = (int16_t*)(writeBuf + writeBufPos);
        for (int s = 0; s < len; s++) {
            for (int ch = 0; ch < N; ch++) {
                dst[s * N + ch] = src[ch][s];
            }
        }
        writeBufPos += len * N * sizeof(int16_t);

        // Free only taps that had data
        for (int i = 0; i < N; i++) {
            if (hasData[i]) activeTaps[i].tap->freeBuffer();
        }
        framesWritten++;
    }
}

// ============================================================================
// FLUSH — write buffer to file
// ============================================================================
void Mod_TestHarness::flushWriteBuffer() {
    if (writeBufPos > 0 && recFile) {
        recFile.write(writeBuf, writeBufPos);
        writeBufPos = 0;
    }
}

// ============================================================================
// POLL
// ============================================================================
void Mod_TestHarness::poll() {
    // --- RNNoise training auto-cycle ---
    if (rnNoise) {
        uint32_t now = millis();

        // Auto-start bg training 20s after boot (disabled)
        //if (!rnBootStartDone && !rnTrainActive && numActiveTaps == 0 &&
        //    now >= RN_BOOT_DELAY_MS) {
        //    rnBootStartDone = true;
        //    Serial.println(F("[Test] Auto-starting RNNoise bg training..."));
        //    startTrainRNNoise(true);
        //}

        // Auto-cycle: stop current, start next
        if (rnAutoEnabled && rnTrainActive && now >= rnNextCycleMs) {
            bool mode = rnTrainBgMode;
            stopRecording();    // saves file, clears training flags
            rnTrainActive = false;
            // Restart with next sequence number
            startTrainRNNoise(mode);
        }
    }

    // --- Recording ---
    if (numActiveTaps > 0) {
        // Phase 1: drain all taps into write buffer (fast — no SD I/O)
        drainLockstep();

        // Phase 2: flush when buffer is half full (one SD write, max efficiency)
        if (writeBufPos >= writeBufSize / 2) {
            flushWriteBuffer();
        }

        // Periodic drop check
        uint32_t now = millis();
        if (now - lastDropCheckMs >= DROP_CHECK_INTERVAL) {
            lastDropCheckMs = now;
            for (int i = 0; i < numActiveTaps; i++) {
                uint32_t drops = activeTaps[i].tap->dropCount;
                // On first check, just seed the count
                if (drops > 0) {
                    const char* tag = tapSlots[activeTaps[i].slotIndex].tag;
                    int fill = activeTaps[i].tap->available();
                    int hw = activeTaps[i].tap->highWater;
                    Serial.printf("[Test] WARNING: '%s' total %u drops, fill %d, peak %d/%d\r\n",
                        tag, (unsigned)drops, fill, hw, (int)RecordTap_F32::QUEUE_SIZE);
                }
            }
        }
    }

    // --- Playback looping ---
    if (playing && player) {
        if (!player->isPlaying()) {
            player->play(playFilename);
        }
    }
}

// ============================================================================
// PLAYBACK — EXTRACT CHANNEL FROM WAV
// ============================================================================
bool Mod_TestHarness::extractChannel(const char* wavPath, int channel,
                                      const char* outPath) {
    File src = SD.open(wavPath);
    if (!src) return false;

    int numChannels = 0;
    uint32_t dataSize = 0;
    if (!readWavHeader(src, numChannels, dataSize)) {
        Serial.println(F("[Test] Invalid WAV header."));
        src.close();
        return false;
    }

    if (channel < 1 || channel > numChannels) {
        Serial.printf("[Test] Channel %d out of range (file has %d channels)\r\n",
            channel, numChannels);
        src.close();
        return false;
    }

    // Data starts at byte 44
    src.seek(44);

    if (SD.exists(outPath)) SD.remove(outPath);
    File dst = SD.open(outPath, FILE_WRITE);
    if (!dst) {
        src.close();
        return false;
    }

    int chIdx = channel - 1;  // 0-based
    int frameSize = numChannels * sizeof(int16_t);
    int readBufFrames = 256;  // Read 256 interleaved frames at a time
    int readBufSize = readBufFrames * frameSize;
    byte* readBuf = new byte[readBufSize];
    int16_t* outBuf = new int16_t[readBufFrames];

    if (!readBuf || !outBuf) {
        delete[] readBuf;
        delete[] outBuf;
        src.close();
        dst.close();
        return false;
    }

    uint32_t totalFrames = dataSize / frameSize;
    uint32_t framesLeft = totalFrames;

    Serial.printf("[Test] Extracting ch %d from %d-ch WAV (%u frames)...\r\n",
        channel, numChannels, (unsigned)totalFrames);

    while (framesLeft > 0) {
        int chunk = (framesLeft > (uint32_t)readBufFrames) ? readBufFrames : framesLeft;
        int bytesRead = src.read(readBuf, chunk * frameSize);
        if (bytesRead <= 0) break;

        int framesRead = bytesRead / frameSize;
        int16_t* samples = (int16_t*)readBuf;

        for (int f = 0; f < framesRead; f++) {
            outBuf[f] = samples[f * numChannels + chIdx];
        }

        dst.write((byte*)outBuf, framesRead * sizeof(int16_t));
        framesLeft -= framesRead;
    }

    delete[] readBuf;
    delete[] outBuf;
    src.close();
    dst.close();

    return true;
}

// ============================================================================
// PLAYBACK — START
// ============================================================================
void Mod_TestHarness::startPlayback(const char* label, int channel) {
    if (numActiveTaps > 0) {
        Serial.println(F("[Test] Stop recording before playback."));
        return;
    }
    if (!player) {
        Serial.println(F("[Test] Player not connected."));
        return;
    }

    // Build WAV filename
    char wavName[32];
    snprintf(wavName, sizeof(wavName), "T_%.6s.WAV", label);
    for (char* p = wavName; *p; p++) {
        if (*p >= 'a' && *p <= 'z') *p -= 32;
    }

    if (!SD.exists(wavName)) {
        Serial.printf("[Test] File %s not found.\r\n", wavName);

        // List available recordings
        Serial.println(F("[Test] Available recordings:"));
        File root = SD.open("/");
        if (root) {
            File entry;
            while ((entry = root.openNextFile())) {
                const char* name = entry.name();
                size_t len = strlen(name);
                if (name[0] == 'T' && name[1] == '_' &&
                    len > 4 && strcmp(name + len - 4, ".WAV") == 0) {
                    // Read channel count from header
                    int nc = 0;
                    uint32_t ds = 0;
                    if (readWavHeader(entry, nc, ds)) {
                        float sec = (float)ds / (SAMPLE_RATE_F * nc * 2.0f);
                        Serial.printf("  %-16s (%d ch, %.1f sec)\r\n", name, nc, sec);
                    }
                    entry.seek(0);
                }
                entry.close();
            }
            root.close();
        }
        return;
    }

    // Print channel map from companion file if available
    {
        char txtName[32];
        snprintf(txtName, sizeof(txtName), "T_%.6s.TXT", label);
        for (char* p = txtName; *p; p++) {
            if (*p >= 'a' && *p <= 'z') *p -= 32;
        }
        if (SD.exists(txtName)) {
            File txt = SD.open(txtName);
            if (txt) {
                Serial.println(F("[Test] Channel map:"));
                while (txt.available()) {
                    char c = txt.read();
                    Serial.print(c);
                }
                txt.close();
            }
        }
    }

    // Extract selected channel to temp mono raw file
    const char* tempFile = "T__TEMP.RAW";
    if (!extractChannel(wavName, channel, tempFile)) {
        Serial.println(F("[Test] Channel extraction failed."));
        return;
    }

    // Play the temp file
    memset(playFilename, 0, sizeof(playFilename));
    strncpy(playFilename, tempFile, sizeof(playFilename) - 1);
    player->play(playFilename);
    setPlaybackMode();
    playing = true;

    // Report
    File f = SD.open(tempFile);
    float seconds = (float)f.size() / (SAMPLE_RATE_F * 2.0f);
    f.close();
    Serial.printf("[Test] Playing %s ch %d (%.1f sec, looping). Use 'play stop' to end.\r\n",
        wavName, channel, seconds);
}

// ============================================================================
// PLAYBACK — STOP
// ============================================================================
void Mod_TestHarness::stopPlayback() {
    if (!playing) {
        Serial.println(F("[Test] Not playing."));
        return;
    }

    if (player) {
        player->stop();
    }
    setLiveMode();
    playing = false;

    // Clean up temp file
    if (SD.exists("T__TEMP.RAW")) {
        SD.remove("T__TEMP.RAW");
    }

    Serial.println(F("[Test] Playback stopped. Live input restored."));
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
static Mod_TestHarness* _self = nullptr;

// ============================================================================
// SD CARD MANAGEMENT
// ============================================================================
static uint32_t sdFormatConfirmMs = 0;

static void cmdSD(const char* args) {
    if (!_self) return;

    if (_self->isRecording()) {
        Serial.println(F("[SD] Cannot format while recording. Stop first."));
        return;
    }

    if (strcmp(args, "format") == 0) {
        if (millis() - sdFormatConfirmMs < 10000 && sdFormatConfirmMs > 0) {
            Serial.println(F("[SD] Quick-formatting SD card..."));
            Serial.flush();

            // Format without end() — SdFat handles it internally
            // Pass &Serial so progress is visible
            if (SD.sdfs.format(&Serial)) {
                Serial.println(F("[SD] Format successful."));
            } else {
                Serial.println(F("[SD] Format FAILED. Try reformatting on a computer."));
            }

            // Re-mount
            SPI.setMOSI(7);
            SPI.setSCK(14);
            if (SD.begin(10)) {
                Serial.println(F("[SD] Card re-mounted."));
            } else {
                Serial.println(F("[SD] WARNING: Re-mount failed. Reboot recommended."));
            }
            Serial.flush();
            sdFormatConfirmMs = 0;
        } else {
            Serial.println(F("[SD] WARNING: This will ERASE the entire SD card."));
            Serial.println(F("[SD] All recordings and training files will be lost."));
            Serial.println(F("[SD] Type 'sd format' again within 10 seconds to confirm."));
            sdFormatConfirmMs = millis();
        }
        return;
    }

    if (strcmp(args, "info") == 0 || args[0] == '\0') {
        Serial.println(F("[SD] Card contents:"));
        File root = SD.open("/");
        if (root) {
            int fileCount = 0;
            uint32_t totalBytes = 0;
            File entry;
            while ((entry = root.openNextFile())) {
                if (!entry.isDirectory()) {
                    Serial.printf("  %-16s %7u bytes\r\n", entry.name(), (unsigned)entry.size());
                    totalBytes += entry.size();
                    fileCount++;
                }
                entry.close();
            }
            root.close();
            Serial.printf("[SD] %d files, %u bytes total\r\n", fileCount, (unsigned)totalBytes);
        } else {
            Serial.println(F("[SD] Failed to open root directory."));
        }
        Serial.flush();
        return;
    }

    Serial.println(F("[SD] Commands: sd info | sd format"));
}

static void cmdRec(const char* args) {
    if (!_self) return;

    if (strncmp(args, "start ", 6) == 0) {
        const char* rest = args + 6;
        while (*rest == ' ') rest++;

        const char* space = strchr(rest, ' ');
        if (!space) {
            Serial.println(F("[Test] Usage: rec start TAG[,TAG] LABEL"));
            return;
        }

        char tagList[64];
        int tagLen = space - rest;
        if (tagLen >= (int)sizeof(tagList)) tagLen = sizeof(tagList) - 1;
        memcpy(tagList, rest, tagLen);
        tagList[tagLen] = '\0';

        const char* label = space + 1;
        while (*label == ' ') label++;
        if (*label == '\0') {
            Serial.println(F("[Test] Usage: rec start TAG[,TAG] LABEL"));
            return;
        }

        _self->startRecording(tagList, label);

    } else if (strcmp(args, "stop") == 0) {
        _self->stopRecording();
    } else if (args[0] == '\0') {
        Serial.println(F("[Test] Usage: rec start TAG[,TAG] LABEL | rec stop"));
        Serial.println(F("[Test] Tags: raw, in, aec, baseline, adaptive, mic, rnnoise, gate, eq, comp, out"));
        Serial.println(F("[Test] Example: rec start in,out TEST"));
    } else {
        Serial.println(F("[Test] Usage: rec start TAG[,TAG] LABEL | rec stop"));
    }
}

static void cmdPlay(const char* args) {
    if (!_self) return;

    if (strcmp(args, "stop") == 0) {
        _self->stopPlayback();
    } else if (args[0] == '\0') {
        // List available recordings
        Serial.println(F("[Test] Usage: play LABEL [CH] | play stop"));
        Serial.println(F("[Test] Available recordings:"));
        File root = SD.open("/");
        if (root) {
            File entry;
            while ((entry = root.openNextFile())) {
                const char* name = entry.name();
                size_t len = strlen(name);
                if (name[0] == 'T' && name[1] == '_' &&
                    len > 4 && strcmp(name + len - 4, ".WAV") == 0) {
                    int nc = 0;
                    uint32_t ds = 0;
                    if (_self->readWavHeader(entry, nc, ds)) {
                        float sec = (float)ds / (SAMPLE_RATE_F * nc * 2.0f);
                        // Extract label from T_LABEL.WAV
                        char lbl[16];
                        strncpy(lbl, name + 2, sizeof(lbl) - 1);
                        lbl[sizeof(lbl) - 1] = '\0';
                        char* dot = strchr(lbl, '.');
                        if (dot) *dot = '\0';
                        Serial.printf("  %-8s (%d ch, %.1f sec)\r\n", lbl, nc, sec);
                    }
                    entry.seek(0);
                }
                entry.close();
            }
            root.close();
        }
    } else {
        // Parse: LABEL or LABEL CH
        char argBuf[64];
        strncpy(argBuf, args, sizeof(argBuf) - 1);
        argBuf[sizeof(argBuf) - 1] = '\0';

        char* label = argBuf;
        int channel = 1;  // Default to channel 1

        // Find last space — if followed by a number, that's the channel
        char* lastSpace = strrchr(argBuf, ' ');
        if (lastSpace) {
            char* numStart = lastSpace + 1;
            // Check if it's a number
            bool isNum = true;
            for (char* p = numStart; *p; p++) {
                if (*p < '0' || *p > '9') { isNum = false; break; }
            }
            if (isNum && *numStart != '\0') {
                channel = atoi(numStart);
                *lastSpace = '\0';  // Truncate label
            }
        }

        _self->startPlayback(label, channel);
    }
}

// ============================================================================
// MODULE INFO
// ============================================================================
static const ModuleCommand testCmds[] = {
    { "rec",  "rec start TAG[,TAG] LABEL | rec stop\r\n"
              "                       Tags: raw,in,aec,ref,baseline,adaptive,mic,rnnoise,gate,eq,comp,out\r\n"
              "                       Output: T_LABEL.WAV (multi-channel)",  cmdRec  },
    { "play", "play LABEL [CH] | play stop\r\n"
              "                       Play channel CH (default 1) from T_LABEL.WAV", cmdPlay },
    { "sd",   "sd info | sd format    List or wipe all SD files",  cmdSD   },
};

static ModuleInfo testInfo = {
    "TestHarness", "", nullptr,
    testCmds, 3,
    nullptr, 0
};

const ModuleInfo& Mod_TestHarness::getModuleInfo() {
    _self = this;
    testInfo.enabledPtr = &enabled;
    return testInfo;
}
