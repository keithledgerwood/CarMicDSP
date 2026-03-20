# CarMicDSP v6.2 — Project Architecture & Design

## 1. Project Overview

CarMicDSP is a real-time embedded audio DSP system that processes a car microphone signal for voice calls and CarPlay. It takes the raw output of a FET condenser microphone mounted in the car cabin, suppresses engine noise, road noise, echo from the car speakers, and spectral artifacts, then delivers a broadcast-quality voice signal to an aftermarket CarPlay head unit's microphone input.

The system runs on a **Teensy 4.0** (ARM Cortex-M7 @ 600MHz) with a **PJRC Audio Adapter Board Rev D** (SGTL5000 codec) at **48kHz / 16-bit I2S**. The entire DSP pipeline processes 128-sample blocks (2.67ms) with deterministic latency and zero buffer underruns.

**Key specifications:**

| Parameter              | Value                              |
|------------------------|------------------------------------|
| Platform               | Teensy 4.0 (NXP i.MX RT1062)      |
| Codec                  | SGTL5000 (PJRC Audio Board Rev D)  |
| Sample rate            | 48,000 Hz                          |
| Block size             | 128 samples (2.67ms)               |
| Pipeline depth         | 10 processing modules              |
| Total source files     | 43 files, ~21,700 lines            |
| EEPROM persistence     | All trained profiles + settings    |
| SD card                | WAV recording, AEC calibration     |

---

## 2. Hardware Architecture

### 2.1 Signal Chain

```
┌─────────────────────────────────────────────────────────────────────┐
│  CAR ENVIRONMENT                                                    │
│                                                                     │
│  FET Condenser Mic ─── 3.5mm Input Jack ─── Input Circuit ───┐     │
│  (4.8V bias from car)                                         │     │
│                                                               ▼     │
│  ┌──────────────────────────────────────────────────────────┐       │
│  │  TEENSY 4.0 + SGTL5000 AUDIO BOARD                      │       │
│  │                                                          │       │
│  │  I2S Left (Mic) ──► DSP Pipeline (10 stages) ──► I2S Out│       │
│  │  I2S Right (Ref) ──► AEC Reference Input                │       │
│  │                                                          │       │
│  │  USB Serial ──► Console (commands, diagnostics)          │       │
│  │  SPI ──► SD Card (recording, calibration files)          │       │
│  │  EEPROM ──► Persistent settings and trained profiles     │       │
│  └──────────────────────────────────────────────────────────┘       │
│                              │                                      │
│                         Output Circuit                              │
│                              │                                      │
│                    3.5mm Output Jack                                 │
│                              │                                      │
│                  CarPlay Head Unit Mic Input                         │
└─────────────────────────────────────────────────────────────────────┘
```

### 2.2 Input Circuit

The FET microphone produces a small AC signal (5–50mV peak) riding on a 4.8V DC bias from the car's head unit wiring. The input circuit conditions this for the SGTL5000's line-in:

```
FET Mic (4.8V DC bias + AC audio)
    │
  R3 (47kΩ) ── GND          Bias drain: gives DC a path to ground
    │
  C1 (1µF polypropylene)     DC blocking: passes only AC audio
    │
  SGTL5000 LINEINL            ADC input (lineInLevel adjustable 0–15)
```

No voltage divider — the SGTL5000's configurable input gain (lineInLevel 0–15) handles the full range from FET mic levels (~20mV) to line level (~300mV). Auto-gain reduces lineInLevel on detected clipping.

The right channel (LINEINR) is wired to the CarPlay head unit's audio output for AEC reference capture, set independently at lineInLevel=5.

### 2.3 Output Circuit

The processed signal must be attenuated from line level (~1Vpp) down to microphone level (~10mV) for the head unit's mic input, while blocking DC bias from the head unit:

```
SGTL5000 LINEOUTL
    │
  R4 (1kΩ series)             Output protection + divider top
    │
    ├── R_div (220Ω) ── GND   Voltage divider shunt (Teensy side)
    │
  C2 (1µF polypropylene)      DC blocking capacitor
    │
    ├── R_load (1kΩ) ── GND   Head unit bias load (simulates electret mic)
    │
  Output Jack TIP ──► Head Unit Mic Input
```

**AC attenuation:** R_div (220Ω) ‖ R_load (1kΩ) = 180Ω effective shunt. Divider ratio = 180/(1000+180) = 0.15 = −16dB.

**DC bias handling:** R_load provides a continuous 1kΩ load on the head unit's mic bias voltage, preventing "no mic" detection and AGC instability between calls.

**Tuned output levels:** `lineOutLevel=31` (minimum hardware, −27dB) + `vol=0.2` (digital gain). Total analog+digital attenuation brings the signal into the head unit's expected mic-level range.

### 2.4 Power

USB micro from a car-mounted USB charger (12V ACC → 5V USB). No external regulator — the Teensy's onboard regulator powers both the MCU and the audio board via stacked headers.

---

## 3. Software Architecture

### 3.1 Module Framework

Every DSP module follows a standardized interface defined in `Framework.h`:

```cpp
struct ModuleInfo {
    const char*          name;         // Display name
    const char*          shortName;    // Toggle command (e.g., "baseline")
    bool*                enabledPtr;   // Module enable/disable flag
    const ModuleCommand* commands;     // Serial command table
    uint8_t              numCommands;
    const ModuleSetting* settings;     // EEPROM-persisted data
    uint8_t              numSettings;
};
```

Each module:
- Extends `AudioStream_F32` (OpenAudio_ArduinoLibrary)
- Has an `update()` method called every 128 samples by the Teensy audio engine
- Registers commands and EEPROM settings via `getModuleInfo()`
- Can be toggled on/off at runtime (disabled = pure passthrough)
- Has an optional `RecordTap_F32` for diagnostic WAV recording

### 3.2 Infrastructure Components

**Console** (`Console.h/.cpp`): Serial command router at 115200 baud. Parses input lines, matches against registered module commands using longest-prefix matching. Provides `help`, `status`, `bypass`, `save`, `reset`, and `meter` built-in commands. Module toggles use the shortName (e.g., typing `baseline` toggles BaselineNR on/off).

**ConfigStore** (`ConfigStore.h/.cpp`): EEPROM persistence manager. Each module registers settings with pointer, size, and default value. `ConfigStore::load()` reads all settings from EEPROM on boot (validated by magic number `0xCAFE000E`). `ConfigStore::markDirty()` schedules a deferred save (5-second debounce in `poll()`). Magic number is bumped whenever any persisted struct layout changes, triggering automatic reset to defaults.

**RecordTap_F32** (`RecordTap_F32.h`): Lock-free SPSC ring buffer for diagnostic recording. Each tap holds 225 blocks of 128 I16 samples (~600ms at 48kHz, ~58KB). The ISR (module `update()`) writes; the main loop drains to SD. Supports up to 4 concurrent taps via dynamic allocation.

**TestHarness** (`Mod_TestHarness.h/.cpp`): Multi-channel WAV recording and single-channel playback. Records interleaved multi-channel WAV files from any combination of pipeline taps. Supports playback injection into the pipeline via AudioMixer4 for A/B testing. Also manages RNNoise training capture (background noise and speech samples).

### 3.3 Pipeline Topology

All connections are defined in a single file (`Pipeline.h`). Audio flows through a linear chain of F32 AudioStream modules:

```
I2S Input Left ──► InputMixer ──► I16→F32 ──► Pipeline ──► F32→I16 ──► I2S Output
I2S Input Right ──► I16→F32 ──► AEC Reference Input

Pipeline order:
  InputCond → AEC → BaselineNR → AdaptiveNR → MicEQ →
  RNNoise → VoiceGate → VoiceEQ → Dynamics → OutputStage
```

The InputMixer allows switching between live mic input and SD card playback for testing.

### 3.4 Cross-Module Dependencies

```
RNNoise.vadProb ──► AdaptiveNR (quiet-period detection for safe capture)
RNNoise.vadProb ──► VoiceGate (speech/silence gating decisions)
RNNoise ◄──► TestHarness (training capture coordination)
MicEQ ──► VoiceEQ (combined 'train eq' drives both sequentially)
```

---

## 4. DSP Pipeline — Module by Module

### 4.1 InputCond — Input Conditioning

**Position:** First in chain. **Purpose:** Fixed filter bank that removes known artifacts.

**Filter chain (always active, no training):**

| Filter                  | Type                 | Purpose                            |
|-------------------------|----------------------|------------------------------------|
| HPF 80Hz (4th-order)    | Butterworth cascade  | Kills sub-bass rumble, DC offset   |
| LPF 9kHz (4th-order)    | Butterworth cascade  | Kills high-frequency hiss          |
| Notch 129Hz Q=10        | Biquad notch         | Kills measured electrical artifact |

Also handles auto-gain: monitors peak level and reduces `lineInLevel` if clipping is detected (3-second cooldown between adjustments). Maintains separate lineInLevel settings for left (mic) and right (AEC reference) channels.

**Recording taps:** Two — raw (before filters) and post-processing.

---

### 4.2 AEC — Acoustic Echo Cancellation

**Position:** After InputCond. **Purpose:** Cancels far-end audio (CarPlay music, caller voice, navigation) that leaks from car speakers into the FET mic.

**Five-layer architecture:**

**Layer 1 — Pre-Delay Line:** 9,600-sample DMAMEM circular buffer compensates the 175ms bulk echo delay (CarPlay USB buffer + head unit DAC + speaker-to-mic acoustic path). Default 8,320 samples (173ms), tunable via `aec delay`, saved in EEPROM.

**Layer 2 — Calibrated Spectral Pre-Shaping H(f):** A 10-second `aec calibrate` procedure measures the magnitude transfer function from the CarPlay reference to the mic, capturing the combined frequency response of the speaker-cabin-microphone acoustic path plus the FET mic's own resonance characteristics. The resulting correction filter (magnitude-only, phase-agnostic) pre-shapes the reference signal so the NLMS filter doesn't waste capacity learning spectral coloring. Saved to `AEC_CAL.BIN` on SD card, loaded automatically at boot.

**Layer 3 — NLMS Adaptive Filter:** 15-partition Frequency-Domain Adaptive Filter (FDAF). Overlap-save convolution with 256-point FFT. 1,920-sample filter (40ms tail) captures the short acoustic echo after bulk delay compensation. Adaptive step size: µ=0.08 (convergence), µ=0.03 (converged), µ=0.01 (double-talk). Output clamp prevents the filter from ever adding energy.

**Layer 4 — Residual Echo Suppressor:** Per-bin Wiener filter using the H(f)-corrected reference spectrum with 4× overestimation. −30dB maximum suppression depth. Operates on a copy of the error — the NLMS weight update uses pre-suppression error to avoid feedback contamination.

**Layer 5 — Comfort Gate:** When reference is active, suppressor is on, and post-suppression output < −38dBFS, gates the entire block to zero. Kills musical noise artifacts from per-bin processing.

**Persistence:** Pre-delay and suppressor toggle saved in EEPROM. Correction filter on SD card. NLMS weights reconverge each session (5–10 seconds with calibration, longer without).

---

### 4.3 BaselineNR — Trained Deterministic Filter Bank

**Position:** After AEC. **Purpose:** Removes stationary noise characteristics measured during training.

**Training workflow:**
1. User runs `train baseline` — captures 3 seconds of noise (engine, AC, road)
2. 1024-point FFT analysis (46.875 Hz/bin) accumulates power spectrum
3. Capture is stored in RAM (up to 10 captures across different conditions)
4. Consensus analysis runs automatically after each capture:
   - **HPF cutoff:** Energy-weighted, placed where 90% of cumulative noise sits (clamped 40–150Hz)
   - **Tonal notches:** Only placed where peaks appear in ≥50% of captures (up to 3 notches)
   - **Low shelf:** Corrects spectral tilt if low band exceeds mid band by >3dB

**Runtime processing:** Pure cascaded biquads — zero FFT overhead in the audio ISR:
- 4th-order Butterworth HPF (two cascaded 2nd-order sections)
- Up to 3 notch filters (Q=8)
- Low shelf correction

**Persistence:** Full profile (HPF cutoff, notch frequencies, shelf parameters) saved in EEPROM. Raw capture spectra are in DMAMEM and reset on power cycle, but designed filters survive reboot.

---

### 4.4 AdaptiveNR — Adaptive Notch Filter Bank

**Position:** After BaselineNR. **Purpose:** Tracks and removes tonal noise that shifts with engine RPM, road speed, and electrical load.

**Design rationale:** BaselineNR handles stationary noise measured during training. But engine harmonics, alternator whine, and tire noise shift frequency with driving conditions. AdaptiveNR continuously tracks these moving targets.

**Continuous tracking loop (driven by `poll()` in main loop):**
1. Every 5 seconds, during VAD-quiet periods (RNNoise vadProb < 0.6), captures a 0.5-second FFT spectrum (1024-point, 46.875 Hz/bin)
2. Stores in a sliding window of 15 recent spectra
3. Finds consensus tonal peaks (>6dB prominence, present in ≥40% of recent history)
4. Detects harmonic series for efficient notch allocation (6% tolerance)
5. Deploys up to 8 adaptive notch filters that smoothly track peaks

**Smooth tracking:** Notch frequencies slew at 15% per analysis cycle. Gain envelopes fade in over ~50ms and out over ~200ms. Biquad coefficients are redesigned only when frequency drifts >3Hz, avoiding unnecessary transients.

**Analysis range:** 94Hz–2kHz (bins 2–42 at 47Hz resolution). Covers engine fundamentals through 4th-order harmonics.

**Persistence:** No EEPROM storage — the adaptive state is volatile and reconverges within 15–30 seconds of driving.

---

### 4.5 MicEQ — FET Microphone Response Correction

**Position:** After AdaptiveNR. **Purpose:** Corrects the FET mic's native frequency response to match a broadcast voice target.

**The problem:** FET condenser microphones have a non-flat frequency response — typically a resonance peak at 5–6kHz, a rolled-off low end, and a rising high-frequency response. Without correction, the voice sounds thin and sibilant.

**Training:** `train mic` (or combined `train eq`) runs a 5-second voiced-speech capture:
1. 4096-point FFT with sqrt-Hann window, 50% overlap
2. Only accumulates voiced frames (RMS > −50dBFS threshold)
3. Computes Long-Term Average Spectrum (LTAS) of the user's voice through the mic
4. Compares against an EBU R128-derived broadcast voice target curve
5. Computes per-band correction (±15dB max) across 10 parametric bands

**10-band parametric EQ:**

| Band | Frequency | Type       | Purpose               |
|------|-----------|------------|-----------------------|
| 1    | 80 Hz     | Low shelf  | Sub-bass correction   |
| 2    | 160 Hz    | Peaking    | Low rumble correction |
| 3    | 315 Hz    | Peaking    | Chest/warmth          |
| 4    | 630 Hz    | Peaking    | Voice body            |
| 5    | 1.25 kHz  | Peaking    | Voice core            |
| 6    | 2.5 kHz   | Peaking    | Presence              |
| 7    | 3.5 kHz   | Peaking    | Consonant clarity     |
| 8    | 5 kHz     | Peaking    | Sibilance range       |
| 9    | 7 kHz     | Peaking    | Air/brightness        |
| 10   | 10 kHz    | High shelf | High-frequency rolloff|

**Persistence:** Corrections array saved in EEPROM. Re-training updates the profile.

---

### 4.6 RNNoise — Neural Network Noise Suppression

**Position:** After MicEQ. **Purpose:** Removes broadband and non-stationary noise using a recurrent neural network.

**Implementation:** Wraps the xiph.org RNNoise v0.1.1 library (85KB weights). Processes 480-sample frames at 48kHz — the pipeline's native sample rate matches RNNoise's design frequency for optimal band alignment.

**Frame buffering:** The Teensy audio engine delivers 128-sample blocks. RNNoise needs 480 samples. A double-buffer accumulates 128-sample blocks until a full 480-sample frame is available, processes it, then drains 128 samples at a time from the output buffer.

**Inference runs directly in the audio ISR.** At v0.1.1's 85KB model size, inference takes ~2–3ms per frame — well within the 10ms frame budget. The weights fit in the Cortex-M7's 32KB data cache, making this feasible. (The latest xiph version with 1.5MB weights was tested and rejected — 39ms/frame from cache thrashing.)

**Outputs:**
- Per-band gain applied to the input spectrum (noise suppression)
- `vadProb` (0.0–1.0) — voice activity probability, used downstream by AdaptiveNR and VoiceGate

**Training data collection:** The TestHarness manages automatic background capture cycles — recording 480-sample frames of background noise (with voiced frames silenced) and speech samples. Auto-cycles every 5 minutes starting 20 seconds after boot. This data could be used for future model fine-tuning.

**Key constraint:** RNNoise v0.1.1 is the ONLY version that fits. The latest xiph version's int8 weights (1.5MB) cause DTCM RAM overflow. Even with PROGMEM placement, inference takes 39ms/frame due to the weights being 47× larger than the 32KB data cache.

---

### 4.7 VoiceGate — RNNoise-Driven Speech Gate

**Position:** After RNNoise. **Purpose:** Passes speech and suppresses everything else using RNNoise's neural VAD output.

**Design:** A smooth envelope gate driven by `rnnoise.vadProb`:

| Condition           | Action                                    |
|---------------------|-------------------------------------------|
| vadProb > 0.85      | Open gate (speech detected)               |
| vadProb < 0.50      | Begin close (not speech)                  |
| After speech ends   | 500ms hold before closing (24,000 samples)|
| Gate closed         | −60dB floor (not hard zero)               |

**Envelope smoothing:** Attack coefficient 0.05 (~3ms open), release coefficient 0.002 (~slow close). No clicks or artifacts on transitions.

**Why this exists alongside RNNoise:** RNNoise does spectral noise suppression but doesn't fully silence non-speech. VoiceGate adds a hard-gating layer: if the neural network says "not speech," the signal is attenuated to −60dB. This eliminates residual noise between utterances that RNNoise only partially suppresses.

---

### 4.8 VoiceEQ — Voice Presence & Character EQ

**Position:** After VoiceGate. **Purpose:** Shapes the voice for broadcast/phone quality with warmth and presence.

**6-band voice-optimized parametric EQ:**

| Band | Frequency | Base Gain | Type       | Purpose                |
|------|-----------|-----------|------------|------------------------|
| 1    | 180 Hz    | +4 dB     | Low shelf  | Chest warmth/fullness  |
| 2    | 400 Hz    | +2 dB     | Peaking    | Body/weight            |
| 3    | 1200 Hz   | −3 dB     | Peaking    | Anti-nasal/tinny       |
| 4    | 3500 Hz   | +3 dB     | Peaking    | Presence/articulation  |
| 5    | 6000 Hz   | +1 dB     | Peaking    | Air/openness           |
| 6    | 8000 Hz   | −4 dB     | High shelf | Hiss/noise rolloff     |

**Training:** `train voice` (or combined `train eq`) measures the user's voice through dedicated bandpass measurement filters, compares per-band energy against a target curve, and computes offset corrections that modify the base gains. This personalizes the EQ to the individual speaker's voice characteristics.

**Combined training:** `train eq` runs MicEQ calibration first (5 seconds), then automatically triggers VoiceEQ calibration (5 seconds). One command, 10 seconds, both corrections applied.

---

### 4.9 Dynamics — Broadcast Dynamics Processing

**Position:** After VoiceEQ. **Purpose:** Professional broadcast-style dynamics chain for consistent output level and vocal presence.

**Four-stage internal chain:**

**Stage 1 — Soft Saturation:** Tanh waveshaper at drive=1.5, mixed 8% wet/92% dry. Adds subtle even harmonics for warmth without audible distortion. Operates on a copy — the dry signal is preserved for parallel mixing.

**Stage 2 — Parallel Compression ("New York style"):** The dry signal and a heavily compressed copy are mixed together (55% dry / 45% wet). Compression parameters: −28dB threshold, 3:1 ratio, 6dB soft knee, 15ms attack, 200ms release, +6dB makeup gain. This increases density and perceived loudness without killing transients — the dry signal preserves dynamics while the compressed signal fills in the quiet parts.

**Stage 3 — De-esser:** Dynamic sibilance control targeting 5.5kHz (Q=0.7). A bandpass biquad extracts the sibilance band energy. When it exceeds −20dB threshold, a 4:1 compressor engages on that band only (1ms attack, 50ms release). Tames harsh "S" and "T" sounds without affecting the rest of the voice.

**Stage 4 — Brick-Wall Limiter:** −1dBFS threshold, 0.5ms attack, 50ms release. Prevents any sample from exceeding digital full scale. Last line of defense before the DAC.

---

### 4.10 OutputStage — Output Level Control

**Position:** Last in chain. **Purpose:** Final gain staging and output conditioning.

**Three independent level controls:**

| Control    | Range    | Domain    | Purpose                                    |
|------------|----------|-----------|---------------------------------------------|
| `vol`      | 0.0–3.0  | Digital   | F32 gain multiplier before DAC              |
| `lineout`  | 0–31     | Hardware  | SGTL5000 DAC output level (1.5dB steps)     |
| `hp`       | 0.0–1.0  | Hardware  | SGTL5000 headphone jack volume              |

**Tuned defaults:** `lineOutLevel=31` (minimum hardware, −27dB from max), `vol=0.2` (−14dB digital). The combination delivers mic-level output through the external resistor divider.

**Comfort noise:** A xorshift32 PRNG generates white noise at −55dBFS, mixed into the output at all times. This prevents the head unit's mic preamp AGC from drifting to maximum gain during silence, which would cause clipping when speech resumes. The noise level is below audibility for the far-end caller but within the AGC's measurement range.

**Test tone:** `tone on` generates a 1kHz sine at −20dBFS for output level calibration.

---

## 5. Recording & Diagnostic System

### 5.1 Multi-Channel Recording

The TestHarness enables simultaneous capture at any point in the pipeline:

```
rec start raw,in,baseline,rnnoise,out LABEL
```

This creates `T_LABEL.WAV` — a multi-channel interleaved WAV file where each channel corresponds to a tap point. A companion `T_LABEL.TXT` file lists the channel mapping.

**Architecture:** Each tap point has a `RecordTap_F32` — a 225-slot ring buffer (~600ms, ~58KB) in RAM1. The ISR writes F32→I16 converted samples at the capture point. The main loop drains all active taps in lockstep, interleaving into a single WAV file written to SD.

**Maximum concurrent taps:** 4 (limited by RAM1 for ring buffers — DMAMEM caused dropouts due to uncached access from ISR context).

### 5.2 Playback Injection

```
play LABEL [CH]
```

Extracts a single channel from a multi-channel recording, writes a temp mono file, and plays it through the AudioMixer4 into the pipeline. Enables A/B comparison of processing stages from a single recording session.

### 5.3 SD Card Utilities

`sd format` — Quick FAT format with two-step confirmation. Refuses during active recording.

---

## 6. Memory Architecture

### 6.1 RAM1 (512KB, cached, fast — DTCM/OCRAM)

Used for: audio blocks, module state, biquad coefficients, RecordTap ring buffers, RNNoise state, overlap buffers.

**Critical constraint:** RNNoise v0.1.1's 85KB weights must fit in RAM1 to stay within the 32KB data cache. Larger models cause cache thrashing and real-time failure.

### 6.2 RAM2 (512KB, uncached — DMAMEM)

Used for: AEC delay line (38KB), AEC filter weights and reference history (30KB+), BaselineNR/AdaptiveNR training FFT buffers and capture spectra, AEC calibration buffers.

**Key lesson:** DMAMEM is non-cached. Every ISR write is a slow uncached access. RecordTap ring buffers were moved to DMAMEM experimentally and caused massive audio dropouts. They were reverted to RAM1.

### 6.3 EEPROM (1080 bytes on Teensy 4.0)

Stores: all module enable/disable states, BaselineNR profile, MicEQ corrections, VoiceEQ offsets, InputCond lineInLevel, OutputStage gain settings, AEC pre-delay and suppression toggle. Protected by magic number `0xCAFE000E` — bumped on struct layout changes to trigger automatic defaults reset.

### 6.4 SD Card

Stores: WAV recordings (`T_*.WAV`), AEC calibration file (`AEC_CAL.BIN`, 1KB). All SD I/O happens in loop() context — never from the audio ISR.

---

## 7. Boot Sequence

```
1. Console::init()                      Serial at 115200 baud
2. delay(1500)                          USB enumeration settle
3. AudioMemory(20) / AudioMemory_F32(50) Allocate I16 and F32 audio blocks
4. setI2SFreq(48000)                    Configure SAI PLL for 48kHz
5. sgtl5000.enable()                    Initialize codec
6. sgtl5000.inputSelect(AUDIO_INPUT_LINEIN)
7. sgtl5000.lineInLevel(15)             Maximum sensitivity (overridden by EEPROM)
8. sgtl5000.lineOutLevel(29)            Initial output level (overridden by EEPROM)
9. pipelineSetup()                      SD init, mixer gains, tap registration,
                                        cross-module wiring
10. registerAllModules()                All modules → Console + ConfigStore
11. ConfigStore::load()                 Read EEPROM, apply persisted settings
12. AEC loadCalibration()               Read AEC_CAL.BIN from SD
13. inputCond.applyLineInLevels()       Apply loaded input gain
14. outputStage.applyLevels()           Apply loaded output gains
15. Boot tips (if untrained)            Prompt user to train
16. "Ready. Type 'help' for commands."
```

---

## 8. Serial Command Interface

### 8.1 Built-in Commands

| Command         | Description                                  |
|-----------------|----------------------------------------------|
| `help`          | Show all commands with descriptions           |
| `status`        | Show all module states and key parameters     |
| `bypass`        | Toggle all processing on/off (A/B compare)    |
| `save`          | Force EEPROM write                            |
| `reset`         | Restore all settings to factory defaults      |
| `meter on/off`  | Toggle continuous input/output level display   |

### 8.2 Module Toggles

Typing a module's shortName toggles it on/off: `input`, `aec`, `baseline`, `adaptive`, `mic`, `rnnoise`, `gate`, `eq`, `comp`.

### 8.3 Module Commands

| Command               | Description                                          |
|-----------------------|------------------------------------------------------|
| `input [0-15\|auto]`  | Show/set input gain level                            |
| `aec status`          | Show ERLE, convergence, delay, filter energy          |
| `aec delay [N]`       | Get/set pre-delay in samples                          |
| `aec calibrate`       | 10-second transfer function measurement               |
| `aec suppress`        | Toggle residual echo suppressor                       |
| `aec cal show`        | Display correction filter curve                       |
| `aec cal clear`       | Remove calibration file                               |
| `train baseline`      | Capture 3 sec noise, design consensus filters         |
| `baseline status`     | Show filter chain and capture count                   |
| `adaptive status`     | Show tracked notches and harmonic groups              |
| `adaptive clear`      | Reset tracking history                                |
| `train eq`            | Combined mic + voice calibration (10 seconds)         |
| `train mic`           | Mic-only frequency response calibration               |
| `mic status`          | Show mic correction bands                             |
| `train voice`         | Voice-only EQ calibration                             |
| `eq status`           | Show EQ band settings                                 |
| `rnnoise status`      | Show RNNoise state and VAD probability                |
| `gate status`         | Show gate state, VAD, hold counter                    |
| `gate monitor`        | Toggle transition logging                             |
| `comp status`         | Show dynamics chain state                             |
| `vol <0.0-3.0>`       | Set digital output gain                               |
| `lineout <0-31>`      | Set hardware line-out level                           |
| `hp <0.0-1.0>`        | Set headphone volume                                  |
| `tone on/off`         | 1kHz test tone for calibration                        |
| `rec start TAGS LABEL` | Start multi-channel recording                        |
| `rec stop`            | Stop recording, finalize WAV                          |
| `play LABEL [CH]`     | Play back channel from recording                      |
| `play stop`           | Stop playback                                         |
| `sd format`           | Format SD card (two-step confirmation)                |

All commands use `[CMD]`-prefixed serial output for clean parsing. Settings that affect EEPROM automatically trigger deferred save.

---

## 9. Design Principles & Lessons Learned

### 9.1 Development Methodology

- **Surgical, minimal changes.** Every modification is scoped precisely to the files and functions in question. No drive-by reformatting, no variable name drift, no collateral damage to working code.
- **Baseline-first discipline.** Every new feature is validated against the known-good baseline before proceeding. Regressions trigger immediate rollback.
- **Iterative architecture.** Willingness to fully pivot (e.g., VoiceGate from internal VAD to RNNoise-driven, P3 from VAD gating to spectral shaping) when a design approach proves fundamentally unreliable.

### 9.2 Critical Constraints

- **Never add F32toI16 or AudioConnection_F32 branches.** These cause system hangs. All signal taps use software buffering within existing update() functions.
- **`.rodata` maps to RAM1 on Teensy 4.0**, not Flash. Large const arrays require PROGMEM, but PROGMEM has cache-miss consequences for data accessed at ISR rates.
- **EEPROM struct changes require magic number bumps.** Silent corruption occurs otherwise — settings load with wrong field alignment.
- **SD I/O from ISR context fails silently.** All file operations deferred to loop() via flags.
- **DMAMEM is uncached.** Fast per-sample access from ISR must use RAM1 buffers.
- **RNNoise inference in ISR is stable at v0.1.1 scale (~2-3ms).** Double-buffered polling for ISR offload introduced audio dropouts — direct ISR inference is the proven approach.

### 9.3 Signal Processing Insights

- **Spectral shaping is more robust than VAD gating** for intermediate noise control — eliminates false-trigger bugs from sniffing, typing, etc.
- **Echo delay compensation is the single most important AEC parameter.** A 15-partition filter covering 40ms cannot cancel an echo arriving at 175ms. The pre-delay line transforms the problem from impossible to tractable.
- **Magnitude-only spectral correction** for AEC calibration is sufficient — the NLMS adapts phase independently. Attempting full complex correction introduced polarity conflicts that changed between sessions.
- **Comfort noise at the output prevents head unit AGC runaway.** Without it, the head unit cranks gain to maximum during silence and clips on the next speech onset.
- **Parallel compression preserves transients** while increasing perceived density — better than simple compression for voice in noisy environments.
