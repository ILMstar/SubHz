// =====================================================================================
//  subhz_audio.h - Full-Duplex AudioEngine over IAudioBackend & Lock-Free DSP Routing
// =====================================================================================
#pragma once

#include "subhz_backend.h"
#include "subhz_dsp.h"
#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

enum class InputSelect : int { In1 = 0, In2 = 1, Sum = 2 };

struct LatencyInfo {
    uint32_t periodFrames = 0;
    uint32_t periods      = 1;
    uint32_t sampleRate   = 0;
    float    periodMs     = 0.0f;
    float    roundTripMs  = 0.0f;
};

class AudioEngine {
public:
    using History = LockFreeHistoryBuffer<cfg::kFftSize>;

    explicit AudioEngine(std::unique_ptr<IAudioBackend> backend = CreateDefaultAudioBackend())
        : backend_(backend ? std::move(backend) : CreateDefaultAudioBackend()) {
        // Chain is built once before the device starts:
        // Fixed input stage: [DcBlocker 10Hz] -> dry tap
        // Dynamic reorderable rack: [NoiseGate, Compressor, Overdrive, 3BandEQ, CabSim]
        auto dcBlocker = std::make_unique<DcBlockerNode>();
        auto gate      = std::make_unique<EnvelopeNoiseGateNode>();
        auto comp      = std::make_unique<CompressorNode>();
        auto overdrive = std::make_unique<BassOverdriveNode>();
        auto eq        = std::make_unique<ThreeBandEqNode>();
        auto cab       = std::make_unique<CabSimNode>();
        dcBlocker_ = dcBlocker.get();
        gate_      = gate.get();
        comp_      = comp.get();
        overdrive_ = overdrive.get();
        eq_        = eq.get();
        cab_       = cab.get();
        rackNodes_ = { gate_, comp_, overdrive_, eq_, cab_ };
        dspChain_.reserve(6);
        dspChain_.push_back(std::move(dcBlocker));
        dspChain_.push_back(std::move(gate));
        dspChain_.push_back(std::move(comp));
        dspChain_.push_back(std::move(overdrive));
        dspChain_.push_back(std::move(eq));
        dspChain_.push_back(std::move(cab));
        ApplyPreset(0);
        PrepareDsp(static_cast<double>(cfg::kSampleRate), cfg::kPeriodFrames);
    }
    ~AudioEngine() { Stop(); }
    AudioEngine(const AudioEngine&)            = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    // Opens full-duplex audio stream using configured hostApi/devices/sampleRate/bufferSize,
    // silently falling back to system defaults or lower-priority platform APIs when needed.
    bool Start() {
        if (running_) return true;
        if (!backend_) return false;
        simulatedDeviceLost_.store(false, std::memory_order_relaxed);

        const auto availApis = backend_->availableHostApis();
        if (desiredConfig_.hostApi != HostApiKind::Auto) {
            if (TryStart(desiredConfig_)) {
                running_ = true;
                return true;
            }
            if (!desiredConfig_.inputDeviceName.empty() || !desiredConfig_.outputDeviceName.empty()) {
                AudioStreamConfig defCfg = desiredConfig_;
                defCfg.inputDeviceName.clear();
                defCfg.outputDeviceName.clear();
                if (TryStart(defCfg)) {
                    desiredConfig_.inputDeviceName.clear();
                    desiredConfig_.outputDeviceName.clear();
                    SetNotice("SAVED AUDIO DEVICE UNAVAILABLE - USING SYSTEM DEFAULT", true);
                    running_ = true;
                    return true;
                }
            }
        }

        // Cross-platform priority fallback (Windows: ASIO -> WASAPI Excl -> WASAPI Shared;
        // macOS: CoreAudio; Linux: JACK -> ALSA)
        for (HostApiKind api : availApis) {
            AudioStreamConfig cand = desiredConfig_;
            cand.hostApi = api;
            if (TryStart(cand)) {
                running_ = true;
                return true;
            }
            if (!cand.inputDeviceName.empty() || !cand.outputDeviceName.empty()) {
                cand.inputDeviceName.clear();
                cand.outputDeviceName.clear();
                if (TryStart(cand)) {
                    desiredConfig_.inputDeviceName.clear();
                    desiredConfig_.outputDeviceName.clear();
                    SetNotice("SAVED AUDIO DEVICE UNAVAILABLE - USING SYSTEM DEFAULT", true);
                    running_ = true;
                    return true;
                }
            }
        }

        SetNotice("NO DUPLEX AUDIO ENDPOINT AVAILABLE", true);
        return false;
    }

    bool Start(bool preferExclusive) {
        if (preferExclusive) {
            desiredConfig_.hostApi = HostApiKind::WasapiExclusive;
        }
        return Start();
    }

    bool RestartStream() {
        Stop();
        return Start();
    }

    std::vector<HostApiKind> AvailableHostApis() const {
        return backend_ ? backend_->availableHostApis() : std::vector<HostApiKind>{};
    }

    std::vector<AudioDeviceInfo> EnumerateDevices(HostApiKind api = HostApiKind::Auto) {
        if (!backend_) return {};
        const HostApiKind target = (api == HostApiKind::Auto) ? ActiveHostApi() : api;
        return backend_->enumerateDevices(target);
    }

    bool SetHostApi(HostApiKind api) {
        if (desiredConfig_.hostApi == api && running_) return true;
        desiredConfig_.hostApi = api;
        desiredConfig_.inputDeviceName.clear();
        desiredConfig_.outputDeviceName.clear();
        const bool ok = RestartStream();
        if (ok) {
            char msg[160]{};
            std::snprintf(msg, sizeof(msg), "AUDIO DRIVER: %s",
                          HostApiDisplayName(metrics_.activeHostApi));
            SetNotice(msg, false);
        }
        return ok;
    }

    bool ToggleDriverMode() {
        const auto apis = AvailableHostApis();
        if (apis.empty()) return false;
        const HostApiKind cur = ActiveHostApi();
        size_t nextIdx = 0;
        for (size_t i = 0; i < apis.size(); ++i) {
            if (apis[i] == cur) {
                nextIdx = (i + 1) % apis.size();
                break;
            }
        }
        const HostApiKind target = apis[nextIdx];
        Stop();
        desiredConfig_.hostApi = target;
        if (!TryStart(desiredConfig_)) {
            desiredConfig_.inputDeviceName.clear();
            desiredConfig_.outputDeviceName.clear();
            if (!Start()) return false;
        } else {
            running_ = true;
        }
        if (metrics_.activeHostApi == target) {
            char msg[160]{};
            std::snprintf(msg, sizeof(msg), "DRIVER MODE [E]: %s", HostApiDisplayName(target));
            SetNotice(msg, false);
            return true;
        }
        char msg[160]{};
        std::snprintf(msg, sizeof(msg), "%s BUSY/UNSUPPORTED - FALLBACK TO %s",
                      HostApiDisplayName(target), HostApiDisplayName(metrics_.activeHostApi));
        SetNotice(msg, true);
        return false;
    }

    bool SetInputDeviceByName(const std::string& name) {
        desiredConfig_.inputDeviceName = name;
        if (ActiveHostApi() == HostApiKind::Asio && !name.empty()) {
            desiredConfig_.outputDeviceName = name;
        }
        return RestartStream();
    }

    bool SetOutputDeviceByName(const std::string& name) {
        desiredConfig_.outputDeviceName = name;
        if (ActiveHostApi() == HostApiKind::Asio && !name.empty()) {
            desiredConfig_.inputDeviceName = name;
        }
        return RestartStream();
    }

    bool SetPreferredSampleRate(double sr) {
        desiredConfig_.sampleRate = sr;
        return RestartStream();
    }

    bool SetBufferFrames(uint32_t frames) {
        desiredConfig_.bufferFrames = static_cast<uint32_t>(ClampBufferSize(frames));
        return RestartStream();
    }

    // Cycle capture (input) hardware endpoint: System Default -> dev 0 -> dev 1 ...
    bool CycleCaptureDevice() {
        const auto devs = EnumerateDevices(ActiveHostApi());
        std::vector<std::string> names;
        for (const auto& d : devs) {
            if (d.maxInputChannels > 0) names.push_back(d.name);
        }
        std::string nextName;
        if (!names.empty()) {
            if (desiredConfig_.inputDeviceName.empty()) {
                nextName = names.front();
            } else {
                for (size_t i = 0; i < names.size(); ++i) {
                    if (names[i] == desiredConfig_.inputDeviceName) {
                        if (i + 1 < names.size()) nextName = names[i + 1];
                        break;
                    }
                }
            }
        }
        const bool ok = SetInputDeviceByName(nextName);
        if (ok) {
            char msg[160]{};
            std::snprintf(msg, sizeof(msg), "INPUT DEVICE [D]: %.110s", CaptureName());
            SetNotice(msg, false);
        }
        return ok;
    }

    // Cycle playback (output) hardware endpoint: System Default -> dev 0 -> dev 1 ...
    bool CyclePlaybackDevice() {
        const auto devs = EnumerateDevices(ActiveHostApi());
        std::vector<std::string> names;
        for (const auto& d : devs) {
            if (d.maxOutputChannels > 0) names.push_back(d.name);
        }
        std::string nextName;
        if (!names.empty()) {
            if (desiredConfig_.outputDeviceName.empty()) {
                nextName = names.front();
            } else {
                for (size_t i = 0; i < names.size(); ++i) {
                    if (names[i] == desiredConfig_.outputDeviceName) {
                        if (i + 1 < names.size()) nextName = names[i + 1];
                        break;
                    }
                }
            }
        }
        const bool ok = SetOutputDeviceByName(nextName);
        if (ok) {
            char msg[160]{};
            std::snprintf(msg, sizeof(msg), "OUTPUT DEVICE [F2]: %.110s", PlaybackName());
            SetNotice(msg, false);
        }
        return ok;
    }

    void Stop() noexcept {
        if (backend_) backend_->stop();
        running_ = false;
    }

    // Real-time processing. Called from the backend AudioCallback; public for offline tests.
    void ProcessInterleaved(float* output, const float* input, uint32_t frameCount) noexcept {
        ScopedDenormalGuard denormalGuard;
        callbackCount_.fetch_add(1, std::memory_order_relaxed);

        const int      select     = inputSelect_.load(std::memory_order_relaxed);
        const float    trim       = trim_.load(std::memory_order_relaxed);
        const float    muteTarget = muted_.load(std::memory_order_relaxed) ? 0.0f : 1.0f;
        const uint32_t ord        = packedOrder_.load(std::memory_order_relaxed);
        const float    sr         = sampleRate_;

        float inPeak     = 0.0f;
        float outPeak    = 0.0f;
        bool  limited    = false;
        bool  adcClipped = false;

        uint32_t done = 0;
        while (done < frameCount) {
            const uint32_t n = std::min<uint32_t>(frameCount - done, kScratchFrames);
            size_t lowCount = 0;

            for (uint32_t i = 0; i < n; ++i) {
                const uint32_t frame = done + i;

                float rawX = 0.0f;
                if (input != nullptr) {
                    const float l = input[frame * cfg::kChannelsIn];
                    const float r = input[frame * cfg::kChannelsIn + 1];
                    rawX = (select == 0) ? l : (select == 1) ? r : 0.5f * (l + r);
                }
                if (!std::isfinite(rawX)) rawX = 0.0f;

                // Measure IN peak BEFORE digital trim so hardware ADC clipping is always visible
                const float absRaw = std::fabs(rawX);
                inPeak = std::max(inPeak, absRaw);
                if (absRaw >= 0.999f) adcClipped = true;

                float x = rawX * trim;
                if (!std::isfinite(x)) x = 0.0f;

                x = dcBlocker_->process(x, sr);
                dryScratch_[i] = x;                               // Pre-FX tap (DC-blocked)

                for (int s = 0; s < cfg::kNumDspSlots; ++s) {
                    x = rackNodes_[(ord >> (s * 4)) & 0x7u]->process(x, sr);
                }
                const float y  = SoftKneeLimit(x, limited);
                wetScratch_[i] = y;                               // Post-FX tap (pre-mute)

                // 2-stage anti-aliasing LPF + dynamic decimation (~12 kHz low-band FFT)
                lowAa1_ += lowAaCoeff_ * (y - lowAa1_);
                lowAa2_ += lowAaCoeff_ * (lowAa1_ - lowAa2_);
                if (!std::isfinite(lowAa1_) || !std::isfinite(lowAa2_)) {
                    lowAa1_ = 0.0f;
                    lowAa2_ = 0.0f;
                }
                if (++lowDecimPhase_ >= lowDecimFactor_) {
                    lowDecimPhase_ = 0;
                    lowWetScratch_[lowCount++] = lowAa2_;
                }

                muteGain_ += (muteTarget - muteGain_) * muteCoeff_;
                const float o = y * muteGain_;
                outPeak = std::max(outPeak, std::fabs(o));
                if (output != nullptr) {
                    output[frame * cfg::kChannelsOut]     = o;    // dual mono
                    output[frame * cfg::kChannelsOut + 1] = o;
                }
            }
            dryBuffer_.Write(dryScratch_.data(), n);
            wetBuffer_.Write(wetScratch_.data(), n);
            if (lowCount > 0) lowWetBuffer_.Write(lowWetScratch_.data(), lowCount);
            done += n;
        }

        AtomicMax(inputPeak_, inPeak);
        AtomicMax(outputPeak_, outPeak);
        if (limited)    limitEvent_.store(true, std::memory_order_relaxed);
        if (adcClipped) adcClipEvent_.store(true, std::memory_order_relaxed);
    }

    // ---- UI controls (UI thread) ----------------------------------------------------
    void CycleInput() noexcept {
        inputSelect_.store((inputSelect_.load(std::memory_order_relaxed) + 1) % 3,
                           std::memory_order_relaxed);
    }
    void SetInputSelect(InputSelect sel) noexcept {
        inputSelect_.store(std::clamp(static_cast<int>(sel), 0, 2), std::memory_order_relaxed);
    }
    InputSelect Input() const noexcept {
        return static_cast<InputSelect>(inputSelect_.load(std::memory_order_relaxed));
    }
    void  ToggleMute() noexcept { muted_.store(!Muted(), std::memory_order_relaxed); }
    bool  Muted() const noexcept { return muted_.load(std::memory_order_relaxed); }
    void  ToggleCab() noexcept {
        cab_->SetCabEnabled(!cab_->CabEnabled());
        presetModified_ = true;
    }
    void  SetCabEnabled(bool on) noexcept {
        cab_->SetCabEnabled(on);
        presetModified_ = true;
    }
    bool  CabEnabled() const noexcept { return cab_->CabEnabled(); }
    void  ToggleGate() noexcept { gate_->SetEnabled(!gate_->Enabled()); }
    void  SetGateEnabled(bool on) noexcept { gate_->SetEnabled(on); }
    bool  GateEnabled() const noexcept { return gate_->Enabled(); }
    void  SetTrim(float g) noexcept {
        trim_.store(std::clamp(g, cfg::kTrimMin, cfg::kTrimMax), std::memory_order_relaxed);
    }
    float Trim() const noexcept { return trim_.load(std::memory_order_relaxed); }
    bool  GateOpen() const noexcept { return gate_->IsOpen(); }

    // ---- Phase 2 DSP controls & presets ---------------------------------------------
    void  ToggleOverdrive() noexcept {
        overdrive_->SetBypass(!overdrive_->Bypass());
        presetModified_ = true;
    }
    void  SetOverdriveBypass(bool bypass) noexcept {
        overdrive_->SetBypass(bypass);
        presetModified_ = true;
    }
    bool  OverdriveEnabled() const noexcept { return !overdrive_->Bypass(); }
    void  SetDrive(float d) noexcept {
        overdrive_->SetDrive(d);
        presetModified_ = true;
    }
    float Drive() const noexcept { return overdrive_->Drive(); }
    void  SetBlend(float b) noexcept {
        overdrive_->SetBlend(b);
        presetModified_ = true;
    }
    float Blend() const noexcept { return overdrive_->Blend(); }
    void  SetOverdriveOversample(int factor) noexcept {
        overdrive_->SetOversample(factor);
    }
    int   OverdriveOversample() const noexcept { return overdrive_->Oversample(); }
    void  CycleOverdriveOversample() noexcept {
        const int cur  = overdrive_->Oversample();
        const int next = (cur == 1) ? 2 : (cur == 2) ? 4 : 1;
        overdrive_->SetOversample(next);
        char msg[96]{};
        std::snprintf(msg, sizeof(msg), "OVERDRIVE OVERSAMPLING [X]: %dx (%.0f kHz)",
                      next, sampleRate_ * static_cast<float>(next) * 0.001f);
        SetNotice(msg, false);
    }

    // ---- Dynamic DSP Rack Order (lock-free atomic permutation) ----------------------
    std::array<int, cfg::kNumDspSlots> GetChainOrder() const noexcept {
        return UnpackOrder(packedOrder_.load(std::memory_order_relaxed));
    }
    bool SetChainOrder(const std::array<int, cfg::kNumDspSlots>& order) noexcept {
        if (!IsValidChainOrder(order)) return false;
        packedOrder_.store(PackOrder(order), std::memory_order_relaxed);
        presetModified_ = true;
        return true;
    }
    bool SwapChainSlots(int posA, int posB) noexcept {
        if (posA < 0 || posA >= cfg::kNumDspSlots || posB < 0 || posB >= cfg::kNumDspSlots) {
            return false;
        }
        if (posA == posB) return true;
        auto ord = GetChainOrder();
        std::swap(ord[posA], ord[posB]);
        return SetChainOrder(ord);
    }
    bool MoveChainSlot(int fromPos, int toPos) noexcept {
        if (fromPos < 0 || fromPos >= cfg::kNumDspSlots ||
            toPos   < 0 || toPos   >= cfg::kNumDspSlots) {
            return false;
        }
        if (fromPos == toPos) return true;
        auto ord = GetChainOrder();
        const int moved = ord[fromPos];
        if (fromPos < toPos) {
            for (int i = fromPos; i < toPos; ++i) ord[i] = ord[i + 1];
        } else {
            for (int i = fromPos; i > toPos; --i) ord[i] = ord[i - 1];
        }
        ord[toPos] = moved;
        return SetChainOrder(ord);
    }
    void ResetChainOrder() noexcept {
        packedOrder_.store(PackOrder(kDefaultChainOrder), std::memory_order_relaxed);
    }
    bool IsNodeActive(int slotId) const noexcept {
        switch (slotId) {
            case kSlotGate: return GateEnabled();
            case kSlotComp: return true;
            case kSlotOd:   return OverdriveEnabled();
            case kSlotEq:   return std::fabs(BassDb()) > 0.05f || std::fabs(MidDb()) > 0.05f ||
                                   std::fabs(TrebleDb()) > 0.05f;
            case kSlotCab:  return CabEnabled();
            default:        return false;
        }
    }

    void  SetBassDb(float db) noexcept {
        eq_->SetBassDb(db);
        presetModified_ = true;
    }
    float BassDb() const noexcept { return eq_->BassDb(); }
    void  SetMidDb(float db) noexcept {
        eq_->SetMidDb(db);
        presetModified_ = true;
    }
    float MidDb() const noexcept { return eq_->MidDb(); }
    void  SetTrebleDb(float db) noexcept {
        eq_->SetTrebleDb(db);
        presetModified_ = true;
    }
    float TrebleDb() const noexcept { return eq_->TrebleDb(); }

    float CompGainReductionDb() const noexcept { return comp_->GainReductionDb(); }
    float CompThresholdDb() const noexcept { return comp_->ThresholdDb(); }
    float CompMakeupDb() const noexcept { return comp_->MakeupGainDb(); }
    void  SetCompThresholdDb(float db) noexcept {
        comp_->SetThresholdDb(db);
        presetModified_ = true;
    }
    void  SetCompMakeupDb(float db) noexcept {
        comp_->SetMakeupGainDb(db);
        presetModified_ = true;
    }

    void ApplyPreset(int index) noexcept {
        presetIndex_      = ((index % static_cast<int>(kPresets.size())) +
                             static_cast<int>(kPresets.size())) %
                            static_cast<int>(kPresets.size());
        presetModified_   = false;
        customPresetName_[0] = '\0';
        const TonePreset& p = kPresets[presetIndex_];
        comp_->SetThresholdDb(p.compThreshDb);
        comp_->SetMakeupGainDb(p.compMakeupDb);
        overdrive_->SetBypass(p.odBypass);
        overdrive_->SetDrive(p.odDrive);
        overdrive_->SetBlend(p.odBlend);
        eq_->SetBassDb(p.bassDb);
        eq_->SetMidDb(p.midDb);
        eq_->SetTrebleDb(p.trebleDb);
        cab_->SetCabEnabled(p.cabEnabled);
    }
    void        CyclePreset() noexcept { ApplyPreset(presetIndex_ + 1); }
    int         PresetIndex() const noexcept { return presetIndex_; }
    const char* PresetName() const noexcept {
        return customPresetName_[0] != '\0' ? customPresetName_ : kPresets[presetIndex_].name;
    }
    bool        PresetModified() const noexcept { return presetModified_; }

    // ---- JSON Preset Export / Import ------------------------------------------------
    void ExportRigPreset(RigPreset& p, const char* customName = nullptr) const noexcept {
        std::snprintf(p.name, sizeof(p.name), "%s",
                      (customName && customName[0] != '\0') ? customName : PresetName());
        p.trim         = Trim();
        p.gateEnabled  = GateEnabled();
        p.compThreshDb = CompThresholdDb();
        p.compMakeupDb = CompMakeupDb();
        p.odBypass     = !OverdriveEnabled();
        p.odDrive      = Drive();
        p.odBlend      = Blend();
        p.odOversample = OverdriveOversample();
        p.bassDb       = BassDb();
        p.midDb        = MidDb();
        p.trebleDb     = TrebleDb();
        p.cabEnabled   = CabEnabled();
        p.chainOrder   = GetChainOrder();
    }

    void ImportRigPreset(const RigPreset& p) noexcept {
        std::snprintf(customPresetName_, sizeof(customPresetName_), "%s", p.name);
        SetTrim(p.trim);
        gate_->SetEnabled(p.gateEnabled);
        comp_->SetThresholdDb(p.compThreshDb);
        comp_->SetMakeupGainDb(p.compMakeupDb);
        overdrive_->SetBypass(p.odBypass);
        overdrive_->SetDrive(p.odDrive);
        overdrive_->SetBlend(p.odBlend);
        overdrive_->SetOversample(p.odOversample);
        eq_->SetBassDb(p.bassDb);
        eq_->SetMidDb(p.midDb);
        eq_->SetTrebleDb(p.trebleDb);
        cab_->SetCabEnabled(p.cabEnabled);
        if (IsValidChainOrder(p.chainOrder)) {
            packedOrder_.store(PackOrder(p.chainOrder), std::memory_order_relaxed);
        }
        presetModified_ = false;
    }

    bool SaveRigPresetJson(const char* path = cfg::kPresetJsonFile,
                           const char* customName = nullptr) noexcept {
        RigPreset p{};
        ExportRigPreset(p, customName);
        if (!SavePresetJson(path, p)) {
            SetNotice("FAILED TO SAVE JSON PRESET", true);
            return false;
        }
        char msg[160]{};
        std::snprintf(msg, sizeof(msg), "SAVED JSON PRESET [S]: %.100s", path);
        SetNotice(msg, false);
        return true;
    }

    bool LoadRigPresetJson(const char* path = cfg::kPresetJsonFile) noexcept {
        RigPreset p{};
        ExportRigPreset(p);
        if (!LoadPresetJson(path, p)) {
            SetNotice("JSON PRESET NOT FOUND - PRESS [S] TO SAVE FIRST", true);
            return false;
        }
        ImportRigPreset(p);
        char msg[160]{};
        std::snprintf(msg, sizeof(msg), "LOADED JSON PRESET [L]: %.100s", p.name);
        SetNotice(msg, false);
        return true;
    }

    // ---- Settings Persistence -------------------------------------------------------
    void ImportSettings(const AppSettings& s) noexcept {
        ApplyPreset(s.presetIndex);
        SetTrim(s.trim);
        SetInputSelect(static_cast<InputSelect>(s.inputSelect));
        gate_->SetEnabled(s.gateEnabled);
        cab_->SetCabEnabled(s.cabEnabled);
        overdrive_->SetBypass(s.odBypass);
        overdrive_->SetDrive(s.odDrive);
        overdrive_->SetBlend(s.odBlend);
        overdrive_->SetOversample(s.odOversample);
        eq_->SetBassDb(s.bassDb);
        eq_->SetMidDb(s.midDb);
        eq_->SetTrebleDb(s.trebleDb);
        if (IsValidChainOrder(s.chainOrder)) {
            packedOrder_.store(PackOrder(s.chainOrder), std::memory_order_relaxed);
        }

        desiredConfig_.hostApi          = HostApiFromId(s.hostApi);
        if (desiredConfig_.hostApi == HostApiKind::Auto && s.exclusive) {
            desiredConfig_.hostApi = HostApiKind::WasapiExclusive;
        }
        desiredConfig_.inputDeviceName  = s.inputDevice;
        desiredConfig_.outputDeviceName = s.outputDevice;
        desiredConfig_.sampleRate       = static_cast<double>(s.sampleRate);
        desiredConfig_.bufferFrames     = static_cast<uint32_t>(ClampBufferSize(s.bufferSize));

        const TonePreset& p = kPresets[presetIndex_];
        presetModified_ = (s.cabEnabled != p.cabEnabled || s.odBypass != p.odBypass ||
                           std::fabs(s.odDrive - p.odDrive) > 1e-3f ||
                           std::fabs(s.odBlend - p.odBlend) > 1e-3f ||
                           std::fabs(s.bassDb - p.bassDb) > 1e-3f ||
                           std::fabs(s.midDb - p.midDb) > 1e-3f ||
                           std::fabs(s.trebleDb - p.trebleDb) > 1e-3f ||
                           GetChainOrder() != kDefaultChainOrder);
    }

    void ExportSettings(AppSettings& s) const noexcept {
        std::snprintf(s.hostApi,      sizeof(s.hostApi),      "%s", HostApiToId(desiredConfig_.hostApi));
        std::snprintf(s.inputDevice,  sizeof(s.inputDevice),  "%s", desiredConfig_.inputDeviceName.c_str());
        std::snprintf(s.outputDevice, sizeof(s.outputDevice), "%s", desiredConfig_.outputDeviceName.c_str());
        s.sampleRate   = static_cast<uint32_t>(std::lround(desiredConfig_.sampleRate));
        s.bufferSize   = desiredConfig_.bufferFrames;
        s.trim         = Trim();
        s.inputSelect  = static_cast<int>(Input());
        s.presetIndex  = PresetIndex();
        s.gateEnabled  = GateEnabled();
        s.cabEnabled   = CabEnabled();
        s.odBypass     = !OverdriveEnabled();
        s.odDrive      = Drive();
        s.odBlend      = Blend();
        s.odOversample = OverdriveOversample();
        s.bassDb       = BassDb();
        s.midDb        = MidDb();
        s.trebleDb     = TrebleDb();
        s.exclusive    = Exclusive();
        s.chainOrder   = GetChainOrder();
    }

    // ---- Telemetry (UI thread consumes and resets) ----------------------------------
    float ConsumeInputPeak() noexcept    { return inputPeak_.exchange(0.0f, std::memory_order_relaxed); }
    float ConsumeOutputPeak() noexcept   { return outputPeak_.exchange(0.0f, std::memory_order_relaxed); }
    bool  ConsumeLimitEvent() noexcept   { return limitEvent_.exchange(false, std::memory_order_relaxed); }
    bool  ConsumeAdcClipEvent() noexcept { return adcClipEvent_.exchange(false, std::memory_order_relaxed); }

    const History& DryTap() const noexcept    { return dryBuffer_; }
    const History& WetTap() const noexcept    { return wetBuffer_; }
    const History& LowWetTap() const noexcept { return lowWetBuffer_; }

    // ---- Device info & loss / fallback notifications --------------------------------
    bool        Running() const noexcept   { return running_ && backend_ && backend_->isRunning(); }
    bool        Exclusive() const noexcept { return ActiveHostApi() == HostApiKind::WasapiExclusive; }
    HostApiKind ActiveHostApi() const noexcept {
        return running_ ? metrics_.activeHostApi : desiredConfig_.hostApi;
    }
    const AudioStreamConfig& DesiredConfig() const noexcept { return desiredConfig_; }
    bool        DeviceLost() const noexcept {
        return simulatedDeviceLost_.load(std::memory_order_relaxed) ||
               (backend_ && backend_->isDeviceLost());
    }
    float       SampleRate() const noexcept { return sampleRate_; }
    float       LowBandSampleRate() const noexcept {
        return sampleRate_ / static_cast<float>(lowDecimFactor_);
    }

    void PrepareDsp(double sampleRate, uint32_t maxBlockSize) noexcept {
        if (sampleRate <= 0.0) return;
        sampleRate_     = static_cast<float>(sampleRate);
        maxBlockSize_   = maxBlockSize;
        muteCoeff_      = OnePoleCoeff(cfg::kMuteRampMs, sampleRate_);
        lowDecimFactor_ = std::max<size_t>(
            1, static_cast<size_t>(std::lround(sampleRate / 12000.0)));
        const double lowRate = sampleRate / static_cast<double>(lowDecimFactor_);
        lowAaCoeff_     = static_cast<float>(
            1.0 - std::exp(-2.0 * cfg::kPi * (0.30 * lowRate) / sampleRate));
        lowDecimPhase_  = 0;
        for (const auto& node : dspChain_) {
            node->prepare(sampleRate, maxBlockSize);
        }
    }

    LatencyInfo Latency() const noexcept      { return latency_; }
    AudioStreamMetrics StreamMetrics() const { return metrics_; }
    uint64_t    XrunCount() const noexcept    { return backend_ ? backend_->xrunCount() : 0; }
    void        ResetXrunCount() noexcept     { if (backend_) backend_->resetXrunCount(); }
    const char* CaptureName() const noexcept  { return metrics_.inputDeviceName.c_str(); }
    const char* PlaybackName() const noexcept { return metrics_.outputDeviceName.c_str(); }

    // Poll on UI thread to detect rerouted devices or consume status notices
    bool ConsumeNotice(char* outBuf, size_t outSize, bool& outIsWarning) noexcept {
        if (backend_ && backend_->consumeDeviceRerouted() && running_) {
            metrics_ = backend_->metrics();
            SetNotice("AUDIO ENDPOINT REROUTED BY OS", false);
        }
        if (backend_ && backend_->isDeviceLost() && !deviceLostNotified_.exchange(true, std::memory_order_relaxed)) {
            SetNotice("AUDIO DEVICE LOST - PRESS [E] OR [D] TO RECONNECT", true);
        }
        if (!hasNotice_.exchange(false, std::memory_order_acquire)) return false;
        if (outBuf && outSize > 0) {
            std::snprintf(outBuf, outSize, "%s", noticeText_);
        }
        outIsWarning = noticeWarning_;
        return true;
    }

    // Simulate device-loss notification in offline tests
    void SimulateDeviceLossForTest() noexcept {
        simulatedDeviceLost_.store(true, std::memory_order_relaxed);
        SetNotice("AUDIO DEVICE LOST - PRESS [E] OR [D] TO RECONNECT", true);
    }

private:
    static constexpr uint32_t kScratchFrames = 512;

    static constexpr uint32_t PackOrder(const std::array<int, cfg::kNumDspSlots>& ord) noexcept {
        uint32_t p = 0;
        for (int i = 0; i < cfg::kNumDspSlots; ++i) {
            p |= (static_cast<uint32_t>(ord[i] & 0x7) << (i * 4));
        }
        return p;
    }

    static constexpr std::array<int, cfg::kNumDspSlots> UnpackOrder(uint32_t p) noexcept {
        return {
            static_cast<int>((p >> 0)  & 0x7u),
            static_cast<int>((p >> 4)  & 0x7u),
            static_cast<int>((p >> 8)  & 0x7u),
            static_cast<int>((p >> 12) & 0x7u),
            static_cast<int>((p >> 16) & 0x7u)
        };
    }

    static void AtomicMax(std::atomic<float>& target, float value) noexcept {
        float current = target.load(std::memory_order_relaxed);
        while (value > current &&
               !target.compare_exchange_weak(current, value, std::memory_order_relaxed)) {
        }
    }

    void SetNotice(const char* text, bool isWarning) noexcept {
        std::snprintf(noticeText_, sizeof(noticeText_), "%s", text ? text : "");
        noticeWarning_ = isWarning;
        hasNotice_.store(true, std::memory_order_release);
    }

    bool TryStart(const AudioStreamConfig& streamCfg) {
        if (!backend_) return false;
        if (!backend_->openStream(streamCfg, [this](const float* in, float* out, uint32_t frames, double) {
                ProcessInterleaved(out, in, frames);
            })) {
            return false;
        }
        metrics_ = backend_->metrics();
        PrepareDsp(metrics_.sampleRate, std::max<uint32_t>(metrics_.bufferFrames, 512));
        if (!backend_->start()) {
            backend_->stop();
            return false;
        }
        deviceLostNotified_.store(false, std::memory_order_relaxed);

        latency_.periodFrames = metrics_.bufferFrames;
        latency_.periods      = 1;
        latency_.sampleRate   = static_cast<uint32_t>(std::lround(metrics_.sampleRate));
        latency_.periodMs     = (metrics_.sampleRate > 0.0)
                              ? static_cast<float>(1000.0 * metrics_.bufferFrames / metrics_.sampleRate)
                              : 0.0f;
        latency_.roundTripMs  = static_cast<float>(metrics_.roundTripLatencyMs);
        return true;
    }

    // DSP chain (owned) + non-owning handles for UI control / dry tap / dynamic rack.
    std::vector<std::unique_ptr<IDspNode>>     dspChain_;
    DcBlockerNode*                             dcBlocker_ = nullptr;
    EnvelopeNoiseGateNode*                     gate_      = nullptr;
    CompressorNode*                            comp_      = nullptr;
    BassOverdriveNode*                         overdrive_ = nullptr;
    ThreeBandEqNode*                           eq_        = nullptr;
    CabSimNode*                                cab_       = nullptr;
    std::array<IDspNode*, cfg::kNumDspSlots>   rackNodes_{};
    std::atomic<uint32_t>                      packedOrder_{PackOrder(kDefaultChainOrder)};

    History dryBuffer_;      // Pre-FX tap  -> tuner
    History wetBuffer_;      // Post-FX tap -> triggered scope + high-band spectrum
    History lowWetBuffer_;   // Dynamic-decimated post-FX tap -> ~2.93 Hz low-band spectrum

    // Audio-thread-only state
    std::array<float, kScratchFrames> dryScratch_{};
    std::array<float, kScratchFrames> wetScratch_{};
    std::array<float, kScratchFrames> lowWetScratch_{};
    float    sampleRate_     = static_cast<float>(cfg::kSampleRate);
    uint32_t maxBlockSize_   = cfg::kPeriodFrames;
    float    muteCoeff_      = 1.0f;
    float    muteGain_       = 0.0f;
    float    lowAaCoeff_     = 0.2f;
    float    lowAa1_         = 0.0f;
    float    lowAa2_         = 0.0f;
    size_t   lowDecimFactor_ = cfg::kLowBandDecim;
    size_t   lowDecimPhase_  = 0;

    // Cross-thread controls & telemetry
    std::atomic<int>      inputSelect_{static_cast<int>(InputSelect::Sum)};
    std::atomic<float>    trim_{1.0f};
    std::atomic<bool>     muted_{true};   // start muted: protects against mic/speaker feedback
    std::atomic<float>    inputPeak_{0.0f};
    std::atomic<float>    outputPeak_{0.0f};
    std::atomic<bool>     limitEvent_{false};
    std::atomic<bool>     adcClipEvent_{false};
    std::atomic<uint64_t> callbackCount_{0};
    int                   presetIndex_    = 0;
    bool                  presetModified_ = false;
    char                  customPresetName_[64]{};

    // Audio backend & endpoint state
    std::unique_ptr<IAudioBackend> backend_;
    AudioStreamConfig              desiredConfig_{};
    bool                           running_             = false;
    std::atomic<bool>              simulatedDeviceLost_{false};
    std::atomic<bool>              deviceLostNotified_{false};
    AudioStreamMetrics             metrics_{};
    LatencyInfo                    latency_{};

    // Status notice banner (mode fallback / device change)
    std::atomic<bool> hasNotice_{false};
    bool              noticeWarning_ = false;
    char              noticeText_[160]{};
};
