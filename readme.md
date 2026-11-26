# SubHz 🎸🔊

Real-time full-duplex bass & vocal DSP rig, dual-band spectrum visualizer, triggered oscilloscope, and chromatic tuner written in **C++17** using **Raylib** and **PortAudio** (Windows WASAPI / optional ASIO, macOS CoreAudio, Linux JACK / ALSA). Licensed under the [MIT License](LICENSE).

![SubHz Application Screenshot](assets/subhz.png)

---

## Signal Flow

```text
IN (1+2 / 1 / 2) ─▶ Pre-Trim ADC Meter ─▶ Trim ─▶ DcBlocker (10 Hz HPF)
                                                     │
                                                     ├─▶ Dry Tap (fs) ─────────▶ Hybrid YIN + FFT Tuner
                                                     ▼
                                     [ Dynamic Reorderable DSP Rack ]
                                      GATE ⇄ COMP ⇄ OD (4x OS) ⇄ EQ ⇄ CAB
                                           (prepared dynamically at fs)
                                                     │
                                                     ▼
                                           Soft-Knee Limiter (±0.98)
                                                     │
                                                     ├─▶ Wet Tap (fs) ─────────▶ Triggered Scope & 900 Hz–10 kHz FFT
                                                     ├─▶ Decimator (~12 kHz) ──▶ ~2.93 Hz/bin Low-Band FFT (20–900 Hz)
                                                     ▼
                                            5 ms Mute Ramp ─▶ OUT (Dual Mono L/R)
```

---

## Features

- **Cross-Platform `IAudioBackend` & PortAudio Engine (`subhz_backend.h`, `subhz_portaudio_backend.cpp`)**:
  - Cleanly decouples the application from OS audio APIs via `IAudioBackend` (`availableHostApis()`, `enumerateDevices()`, `openStream()`, `start()`, `stop()`, standardized `AudioCallback`).
  - Automatic platform host-API priority cascade:
    - **Windows**: `ASIO` (when compiled with local SDK & hardware present) → `WASAPI Exclusive` (`eThreadPriorityProAudio`) → `WASAPI Shared`.
    - **macOS**: `CoreAudio`.
    - **Linux**: `JACK` / `PipeWire-JACK` → `ALSA`.
  - **Dynamic Sample-Rate Negotiation & DSP `prepare()`**: Queries device `defaultSampleRate` and `supportedSampleRates` (`44.1 / 48 / 88.2 / 96 kHz`) at startup instead of hardcoding `48 kHz`. Every stream open or device/rate switch invokes `IDspNode::prepare(sampleRate, maxBlockSize)` across the entire DSP chain, recomputing biquads, compressor/gate ballistics, decimation factor, and tuner/spectrum FFT bin mappings.
  - **Hardware Round-Trip Latency (RTL) & Atomic XRun Telemetry**: Reports real hardware + driver RTL directly from `PaStreamInfo::inputLatency + PaStreamInfo::outputLatency` (`ASIO | 128 smp | 48.0 kHz | RTL: 6.2 ms`), paired with an atomic red `XRUN` indicator pill that latches on buffer underruns/overruns (click to reset).
  - **Audio Settings Modal (`F3`) & `config.json` Persistence**: Interactive modal to select Host API, Input/Output device, Sample Rate, and Buffer Size (`32`–`1024` smp). Persists settings to `config.json`; if a saved USB interface is disconnected on next launch, SubHz silently falls back to the OS default device without crashing.
  - Pre-trim **ADC** peak meter & `ADC CLIP` indicator, post-FX **OUT** peak meter, soft-knee `tanh` safety limiter (`±0.98`), and click-free mute ramp (`Space`).
- **Dynamic Reorderable DSP Pedal Rack** (`subhz_audio.h`, `main.cpp`):
  - Drag any pedal block (`GATE`, `COMP`, `OD`, `EQ`, `CAB`) left or right in the Signal Flow panel to reorder the live signal chain via a wait-free bit-packed permutation (`std::atomic<uint32_t>`).
- **6-Stage Modular OOP DSP Chain** (`IDspNode` in `subhz_dsp.h`):
  1. `DcBlockerNode` *(fixed input stage)*: 1st-order **10 Hz** high-pass filter.
  2. `EnvelopeNoiseGateNode` (`G`): 1 ms attack / 80 ms release with hysteresis (`−54 dBFS` / `−62 dBFS`).
  3. `CompressorNode`: Feed-forward optical bass compressor (`10 ms` attack, `120 ms` single-stage release, `4:1` ratio) with sample-rate-scaled peak bridging and live Gain Reduction (`GR`) telemetry.
  4. `BassOverdriveNode` (`O`, `X`, `1/2`, `3/4`): Complementary crossover at **150 Hz** keeps sub-bass clean while driving `> 150 Hz` through **1× / 2× / 4× oversampled** asymmetric tube clipping, 4th-order Butterworth anti-aliasing LPF, **15 Hz DC blocker**, and smoothed blend.
  5. `ThreeBandEqNode` (`5/6`, `7/8`, `9/0`): 3 cascaded RBJ biquads in Transposed Direct Form II (`80 Hz`, `650 Hz`, `3.2 kHz`, `±15 dB`).
  6. `CabSimNode` (`C`): 2nd-order Butterworth LPF at `4.5 kHz` with 10 ms click-free crossfade.
- **Built-In Presets (`P`), JSON Rig Serialization (`S` / `L`) & Hybrid YIN + FFT Chromatic Tuner (`subhz_tuner.h`)**.

---

## Controls

| Input | Action | Default |
|---|---|---|
| **Space** | Toggle live speaker monitoring (`MUTED` / `LIVE`) | `MUTED` |
| **F3** | Open / Close Audio I/O & Driver Settings modal | `Closed` |
| **E** | Cycle available audio host APIs / driver modes | `Auto` |
| **D / F2** | Cycle Capture Input (`D`) / Playback Output (`F2`) device | `System Default` |
| **Mouse Drag** | Drag `GATE`, `COMP`, `OD`, `EQ`, `CAB` in rack to reorder chain | `GATE > COMP > OD > EQ > CAB` |
| **P** | Cycle 4 built-in Bass Tone Presets (click-free smoothed) | `Clean Studio DI` |
| **S / L** | Export / Import custom rig & chain order (`subhz_preset.json`) | `subhz_preset.json` |
| **O** | Toggle Split-Band Overdrive bypass | `OFF` |
| **X** | Cycle Overdrive oversampling (`1x` → `2x` → `4x`) | `4x` |
| **1 / 2**, **3 / 4** | Overdrive Drive (`1.0x – 25.0x`) & Dry/Wet Blend (`0% – 100%`) | `2.0x` / `0%` |
| **5..0** | Bass (`80 Hz`), Mid (`650 Hz`), Treble (`3.2 kHz`) EQ (`±15 dB`) | `0.0 dB` |
| **G / C** | Toggle Noise Gate (`G`) / 4.5 kHz Cab Sim (`C`) | `OFF` / `OFF` |
| **[ / ]** | Decrease / Increase Tuner Gate Threshold (`−60` to `−20 dB`) | `−44 dB` |
| **I** | Cycle input channel: `IN 1+2` → `IN 1` → `IN 2` | `IN 1+2` |
| **V** | Toggle `VSYNC` ↔ `180 FPS` frame pacing | `VSYNC ON` |
| **Up / Down / R** | Input trim `+1 / −1 dB` / Reset `0 dB` | `0.0 dB` |
| **Escape** | Close Audio Settings modal, or save `config.json` and exit | |

---

## Prerequisites & Building (CMake, Cross-Platform)

### 1. Windows (MSYS2 UCRT64)
Install [MSYS2](https://www.msys2.org/) and open **MSYS2 UCRT64**:
```bash
pacman -Syu
pacman -S --needed mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja mingw-w64-ucrt-x86_64-raylib
```

Build and run the default MIT-clean build (`WASAPI Exclusive` / `WASAPI Shared`, zero proprietary SDK files):
```bat
build.bat
SubHz.exe
```

Run the 19-test offline verification suite:
```bat
build.bat test
```

Or via CMake directly (works on **Windows**, **macOS**, and **Linux** once Raylib and system audio dev headers such as `libasound2-dev` / `libjack-jackd2-dev` on Linux are installed):
```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

### 2. Optional Local ASIO Build (Windows Only)
Steinberg's ASIO SDK is **not** included in or auto-downloaded by this repository. To build locally with ASIO support:
1. Download the official Steinberg ASIO SDK from Steinberg and extract it locally (e.g., `C:/SDKs/asiosdk`).
2. Pass `-DSUBHZ_ENABLE_ASIO=ON` and `-DSUBHZ_ASIO_SDK_DIR`:
```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DSUBHZ_ENABLE_ASIO=ON -DSUBHZ_ASIO_SDK_DIR="C:/SDKs/asiosdk"
cmake --build build
```
CMake validates `common/asio.h` and `host/asiodrivers.cpp` locally before configuring PortAudio and halts immediately if the SDK directory is missing.

---

## Licensing & ASIO Legal Notice

- **SubHz Source Code**: Licensed under the [MIT License](LICENSE). Third-party dependencies fetched or linked in the default build (**PortAudio**, MIT License; **Raylib**, zlib/libpng License) are permissive open-source.
- **Steinberg ASIO SDK**: Steinberg offers the ASIO SDK under a dual-licensing model:
  1. **Proprietary ASIO License Agreement**: Prohibits redistributing Steinberg ASIO SDK source files in public repositories and governs distribution terms for proprietary/closed binaries.
  2. **GNU GPLv3 Open-Source Option**: If you compile and publicly distribute binaries linked against the ASIO SDK under Steinberg's GPLv3 option, the distributed binary as a whole must comply with the **GNU General Public License v3 (GPLv3)** copyleft terms.
- **No ASIO SDK Redistribution**: This repository contains zero Steinberg ASIO SDK source files and disables ASIO by default (`SUBHZ_ENABLE_ASIO=OFF`).
- **Trademark Attribution**: ASIO is a trademark and software of Steinberg Media Technologies GmbH.

---

## Project Structure

- [`CMakeLists.txt`](CMakeLists.txt) — Cross-platform CMake configuration, legal ASIO SDK guard, PortAudio `FetchContent`, and CTest targets.
- [`main.cpp`](main.cpp) — Raylib UI loop, top RTL/XRUN telemetry bar, `[F3]` Audio Settings modal, drag-and-drop DSP rack, scope, and spectrum visualizer.
- [`subhz_config.h`](subhz_config.h) — Configuration constants, `DspSlot` validation, `LockFreeHistoryBuffer<N>`, `config.json` persistence, and `RigPreset` JSON serialization.
- [`subhz_backend.h`](subhz_backend.h) — Abstract `IAudioBackend` interface, `AudioCallback`, `HostApiKind`, and stream telemetry structs.
- [`subhz_portaudio_backend.cpp`](subhz_portaudio_backend.cpp) — Cross-platform `PortAudioBackend` implementation (ASIO, WASAPI Excl/Shared, CoreAudio, JACK, ALSA, true RTL & XRun tracking).
- [`subhz_dsp.h`](subhz_dsp.h) — `IDspNode` with `prepare(sampleRate, maxBlockSize)` and all 6 DSP nodes.
- [`subhz_tuner.h`](subhz_tuner.h) — In-place Radix-2 FFT, hybrid YIN + spectral `DetectBassPitch`, `TunerTracker`, and `FindScopeTriggerIndex`.
- [`subhz_audio.h`](subhz_audio.h) — Full-duplex `AudioEngine` over `IAudioBackend`, dynamic sample-rate negotiation, device-loss/fallback recovery, and lock-free routing.
- [`tests.cpp`](tests.cpp) — Automated 19-test offline verification suite covering DSP, dynamic sample rates, `config.json`, and `MockAudioBackend` fallback/RTL/XRun behavior.
- [`.github/workflows/ci.yml`](.github/workflows/ci.yml) — GitHub Actions CI compiling `SubHz` and running `subhz_tests` via CMake + Ninja + CTest.
