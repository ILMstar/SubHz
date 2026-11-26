// =====================================================================================
//  subhz_portaudio_backend.cpp - Cross-platform IAudioBackend via PortAudio
// =====================================================================================
#include "subhz_backend.h"

#include <portaudio.h>
#if defined(_WIN32)
    #include <pa_win_wasapi.h>
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace {

class PaRuntimeGuard {
public:
    PaRuntimeGuard() {
        std::lock_guard<std::mutex> lock(Mutex());
        if (RefCount() == 0) {
            InitErr() = Pa_Initialize();
        }
        if (InitErr() == paNoError) {
            ++RefCount();
            ok_ = true;
        }
    }
    ~PaRuntimeGuard() {
        if (!ok_) return;
        std::lock_guard<std::mutex> lock(Mutex());
        if (--RefCount() == 0 && InitErr() == paNoError) {
            Pa_Terminate();
        }
    }
    PaRuntimeGuard(const PaRuntimeGuard&)            = delete;
    PaRuntimeGuard& operator=(const PaRuntimeGuard&) = delete;

    bool IsOk() const noexcept { return ok_; }
    PaError Error() const noexcept { return InitErr(); }

private:
    static std::mutex& Mutex() { static std::mutex m; return m; }
    static int&        RefCount() { static int c = 0; return c; }
    static PaError&    InitErr() { static PaError e = paNoError; return e; }
    bool ok_ = false;
};

static HostApiKind HostApiFromPaType(PaHostApiTypeId id, bool exclusiveWasapi = false) noexcept {
    switch (id) {
        case paASIO:      return HostApiKind::Asio;
        case paWASAPI:    return exclusiveWasapi ? HostApiKind::WasapiExclusive : HostApiKind::WasapiShared;
        case paCoreAudio: return HostApiKind::CoreAudio;
        case paJACK:      return HostApiKind::Jack;
        case paALSA:      return HostApiKind::Alsa;
        default:          return HostApiKind::Auto;
    }
}

static PaHostApiTypeId PaTypeFromHostApi(HostApiKind api) noexcept {
    switch (api) {
        case HostApiKind::Asio:            return paASIO;
        case HostApiKind::WasapiExclusive:
        case HostApiKind::WasapiShared:    return paWASAPI;
        case HostApiKind::CoreAudio:       return paCoreAudio;
        case HostApiKind::Jack:            return paJACK;
        case HostApiKind::Alsa:            return paALSA;
        case HostApiKind::Auto:            return paInDevelopment;
    }
    return paInDevelopment;
}

class PortAudioBackend final : public IAudioBackend {
public:
    ~PortAudioBackend() override { stop(); }

    std::vector<HostApiKind> availableHostApis() const override {
        std::vector<HostApiKind> apis;
        if (!pa_.IsOk()) return apis;

        auto hasPaType = [](PaHostApiTypeId typeId) {
            const PaHostApiIndex idx = Pa_HostApiTypeIdToHostApiIndex(typeId);
            if (idx < 0) return false;
            const PaHostApiInfo* info = Pa_GetHostApiInfo(idx);
            return info && info->deviceCount > 0;
        };

#if defined(_WIN32)
    #if defined(SUBHZ_HAS_ASIO)
        if (hasPaType(paASIO))   apis.push_back(HostApiKind::Asio);
    #endif
        if (hasPaType(paWASAPI)) {
            apis.push_back(HostApiKind::WasapiExclusive);
            apis.push_back(HostApiKind::WasapiShared);
        }
#elif defined(__APPLE__)
        if (hasPaType(paCoreAudio)) apis.push_back(HostApiKind::CoreAudio);
#else
        if (hasPaType(paJACK)) apis.push_back(HostApiKind::Jack);
        if (hasPaType(paALSA)) apis.push_back(HostApiKind::Alsa);
#endif
        return apis;
    }

    std::vector<AudioDeviceInfo> enumerateDevices(HostApiKind api) override {
        std::vector<AudioDeviceInfo> out;
        if (!pa_.IsOk()) return out;

        const HostApiKind targetApi = (api == HostApiKind::Auto)
                                    ? DefaultPlatformApi()
                                    : api;
        const PaHostApiTypeId targetPaType = PaTypeFromHostApi(targetApi);
        const PaHostApiIndex  hostIdx      = Pa_HostApiTypeIdToHostApiIndex(targetPaType);
        if (hostIdx < 0) return out;

        const PaHostApiInfo* hostInfo = Pa_GetHostApiInfo(hostIdx);
        if (!hostInfo) return out;

        const PaDeviceIndex total = Pa_GetDeviceCount();
        for (PaDeviceIndex i = 0; i < total; ++i) {
            const PaDeviceInfo* dev = Pa_GetDeviceInfo(i);
            if (!dev || dev->hostApi != hostIdx) continue;

            AudioDeviceInfo info;
            info.name              = dev->name ? dev->name : "Unknown";
            info.hostApi           = targetApi;
            info.maxInputChannels  = dev->maxInputChannels > 0
                                   ? static_cast<uint32_t>(dev->maxInputChannels) : 0u;
            info.maxOutputChannels = dev->maxOutputChannels > 0
                                   ? static_cast<uint32_t>(dev->maxOutputChannels) : 0u;
            info.defaultSampleRate = dev->defaultSampleRate > 0.0
                                   ? dev->defaultSampleRate : 48000.0;
            info.isDefaultInput    = (i == hostInfo->defaultInputDevice);
            info.isDefaultOutput   = (i == hostInfo->defaultOutputDevice);
            info.supportedSampleRates = ProbeSupportedRates(i, dev, targetApi);
            out.push_back(std::move(info));
        }
        return out;
    }

    bool openStream(const AudioStreamConfig& config, AudioCallback callback) override {
        stop();
        if (!pa_.IsOk()) {
            lastError_ = Pa_GetErrorText(pa_.Error());
            return false;
        }

        callback_ = std::move(callback);
        deviceLost_.store(false, std::memory_order_relaxed);
        stopping_.store(false, std::memory_order_relaxed);
        lastError_.clear();

        std::vector<HostApiKind> candidates;
        if (config.hostApi == HostApiKind::Auto) {
            candidates = availableHostApis();
        } else {
            candidates.push_back(config.hostApi);
        }

        for (HostApiKind api : candidates) {
            if (TryOpenWithHostApi(api, config)) {
                return true;
            }
        }
        if (lastError_.empty()) {
            lastError_ = "No compatible duplex audio stream found";
        }
        return false;
    }

    bool start() override {
        if (!stream_) return false;
        if (running_.load(std::memory_order_acquire)) return true;
        const PaError err = Pa_StartStream(stream_);
        if (err != paNoError) {
            lastError_ = Pa_GetErrorText(err);
            return false;
        }
        running_.store(true, std::memory_order_release);
        return true;
    }

    void stop() override {
        stopping_.store(true, std::memory_order_relaxed);
        if (stream_) {
            if (Pa_IsStreamActive(stream_) == 1) {
                Pa_StopStream(stream_);
            }
            Pa_CloseStream(stream_);
            stream_ = nullptr;
        }
        running_.store(false, std::memory_order_release);
    }

    bool isRunning() const noexcept override {
        return running_.load(std::memory_order_acquire) &&
               stream_ != nullptr &&
               !deviceLost_.load(std::memory_order_relaxed);
    }

    bool isDeviceLost() const noexcept override {
        return deviceLost_.load(std::memory_order_relaxed);
    }

    AudioStreamMetrics metrics() const override { return metrics_; }
    uint64_t           xrunCount() const noexcept override { return xruns_.load(std::memory_order_relaxed); }
    void               resetXrunCount() noexcept override { xruns_.store(0, std::memory_order_relaxed); }
    const char*        lastError() const noexcept override { return lastError_.c_str(); }

private:
    HostApiKind DefaultPlatformApi() const noexcept {
        const auto apis = availableHostApis();
        return apis.empty() ? HostApiKind::Auto : apis.front();
    }

    static std::vector<double> ProbeSupportedRates(PaDeviceIndex idx, const PaDeviceInfo* dev,
                                                   HostApiKind api) {
        static constexpr double kCandidateRates[] = { 44100.0, 48000.0, 88200.0, 96000.0 };
        std::vector<double> rates;

#if defined(_WIN32)
        PaWasapiStreamInfo wasapiExcl{};
        wasapiExcl.size           = sizeof(PaWasapiStreamInfo);
        wasapiExcl.hostApiType    = paWASAPI;
        wasapiExcl.version        = 1;
        wasapiExcl.flags          = paWinWasapiExclusive | paWinWasapiThreadPriority;
        wasapiExcl.threadPriority = eThreadPriorityProAudio;
#endif

        for (double sr : kCandidateRates) {
            PaStreamParameters inP{};
            PaStreamParameters outP{};
            PaStreamParameters* pIn  = nullptr;
            PaStreamParameters* pOut = nullptr;

            if (dev->maxInputChannels > 0) {
                inP.device                    = idx;
                inP.channelCount              = std::min(2, dev->maxInputChannels);
                inP.sampleFormat              = paFloat32;
                inP.suggestedLatency          = dev->defaultLowInputLatency;
#if defined(_WIN32)
                inP.hostApiSpecificStreamInfo = (api == HostApiKind::WasapiExclusive) ? &wasapiExcl : nullptr;
#endif
                pIn = &inP;
            }
            if (dev->maxOutputChannels > 0) {
                outP.device                    = idx;
                outP.channelCount              = std::min(2, dev->maxOutputChannels);
                outP.sampleFormat              = paFloat32;
                outP.suggestedLatency          = dev->defaultLowOutputLatency;
#if defined(_WIN32)
                outP.hostApiSpecificStreamInfo = (api == HostApiKind::WasapiExclusive) ? &wasapiExcl : nullptr;
#endif
                pOut = &outP;
            }
            if ((pIn || pOut) && Pa_IsFormatSupported(pIn, pOut, sr) == paFormatIsSupported) {
                rates.push_back(sr);
            }
        }
        if (dev->defaultSampleRate > 0.0) {
            bool hasDefault = false;
            for (double r : rates) {
                if (std::fabs(r - dev->defaultSampleRate) < 1.0) {
                    hasDefault = true;
                    break;
                }
            }
            if (!hasDefault) rates.push_back(dev->defaultSampleRate);
        }
        std::sort(rates.begin(), rates.end());
        return rates;
    }

    static PaDeviceIndex FindDevice(PaHostApiIndex hostIdx, const std::string& name,
                                    bool needInput, bool needOutput) {
        if (name.empty()) return paNoDevice;
        const PaDeviceIndex total = Pa_GetDeviceCount();
        for (PaDeviceIndex i = 0; i < total; ++i) {
            const PaDeviceInfo* dev = Pa_GetDeviceInfo(i);
            if (!dev || dev->hostApi != hostIdx || !dev->name) continue;
            if (needInput  && dev->maxInputChannels  <= 0) continue;
            if (needOutput && dev->maxOutputChannels <= 0) continue;
            if (name == dev->name) return i;
        }
        return paNoDevice;
    }

    bool TryOpenWithHostApi(HostApiKind api, const AudioStreamConfig& config) {
        const PaHostApiTypeId paType  = PaTypeFromHostApi(api);
        const PaHostApiIndex  hostIdx = Pa_HostApiTypeIdToHostApiIndex(paType);
        if (hostIdx < 0) return false;

        const PaHostApiInfo* hostInfo = Pa_GetHostApiInfo(hostIdx);
        if (!hostInfo) return false;

        PaDeviceIndex inIdx = paNoDevice;
        if (config.inputDeviceName.empty()) {
            inIdx = hostInfo->defaultInputDevice;
        } else {
            inIdx = FindDevice(hostIdx, config.inputDeviceName, true, false);
            if (inIdx == paNoDevice) {
                lastError_ = "Input device unavailable on host API";
                return false;
            }
        }

        PaDeviceIndex outIdx = paNoDevice;
        if (config.outputDeviceName.empty()) {
            outIdx = hostInfo->defaultOutputDevice;
        } else {
            outIdx = FindDevice(hostIdx, config.outputDeviceName, false, true);
            if (outIdx == paNoDevice) {
                lastError_ = "Output device unavailable on host API";
                return false;
            }
        }

        if (api == HostApiKind::Asio) {
            if (inIdx == paNoDevice)  inIdx  = outIdx;
            if (outIdx == paNoDevice) outIdx = inIdx;
            if (inIdx != outIdx) {
                // ASIO requires a single full-duplex driver for input and output.
                if (!config.outputDeviceName.empty()) inIdx = outIdx;
                else                                  outIdx = inIdx;
            }
        }

        if (inIdx == paNoDevice || outIdx == paNoDevice) return false;
        const PaDeviceInfo* inDev  = Pa_GetDeviceInfo(inIdx);
        const PaDeviceInfo* outDev = Pa_GetDeviceInfo(outIdx);
        if (!inDev || !outDev || inDev->maxInputChannels <= 0 || outDev->maxOutputChannels <= 0) {
            return false;
        }

        const uint32_t inCh  = std::min<uint32_t>(config.inputChannels,
                                                  static_cast<uint32_t>(inDev->maxInputChannels));
        const uint32_t outCh = std::min<uint32_t>(config.outputChannels,
                                                  static_cast<uint32_t>(outDev->maxOutputChannels));
        if (inCh == 0 || outCh == 0) return false;

#if defined(_WIN32)
        PaWasapiStreamInfo wasapiExcl{};
        wasapiExcl.size           = sizeof(PaWasapiStreamInfo);
        wasapiExcl.hostApiType    = paWASAPI;
        wasapiExcl.version        = 1;
        wasapiExcl.flags          = paWinWasapiExclusive | paWinWasapiThreadPriority;
        wasapiExcl.threadPriority = eThreadPriorityProAudio;
#endif

        PaStreamParameters inParams{};
        inParams.device           = inIdx;
        inParams.channelCount     = static_cast<int>(inCh);
        inParams.sampleFormat     = paFloat32;
        inParams.suggestedLatency = inDev->defaultLowInputLatency;

        PaStreamParameters outParams{};
        outParams.device           = outIdx;
        outParams.channelCount     = static_cast<int>(outCh);
        outParams.sampleFormat     = paFloat32;
        outParams.suggestedLatency = outDev->defaultLowOutputLatency;

#if defined(_WIN32)
        if (api == HostApiKind::WasapiExclusive) {
            inParams.hostApiSpecificStreamInfo  = &wasapiExcl;
            outParams.hostApiSpecificStreamInfo = &wasapiExcl;
        }
#endif

        // Build ordered sample rate candidates: explicit request -> device native defaults -> standards
        std::vector<double> rateCandidates;
        auto pushUniqueRate = [&](double r) {
            if (r <= 0.0) return;
            for (double existing : rateCandidates) {
                if (std::fabs(existing - r) < 1.0) return;
            }
            rateCandidates.push_back(r);
        };
        if (config.sampleRate > 0.0) {
            pushUniqueRate(config.sampleRate);
        }
        pushUniqueRate(outDev->defaultSampleRate);
        pushUniqueRate(inDev->defaultSampleRate);
        for (double stdRate : { 48000.0, 44100.0, 96000.0, 88200.0 }) {
            pushUniqueRate(stdRate);
        }

        double chosenRate = 0.0;
        for (double cand : rateCandidates) {
            if (Pa_IsFormatSupported(&inParams, &outParams, cand) == paFormatIsSupported) {
                chosenRate = cand;
                break;
            }
        }
        if (chosenRate <= 0.0) {
            lastError_ = "No shared duplex sample rate supported by endpoints";
            return false;
        }

        // Pre-allocate mono-to-stereo and stereo-to-mono scratch before the stream thread starts
        actualInChannels_  = inCh;
        actualOutChannels_ = outCh;
        const size_t scratchCapacityFrames = std::max<size_t>(config.bufferFrames, 16384u);
        monoExpandScratch_.assign(scratchCapacityFrames * 2, 0.0f);
        monoOutScratch_.assign(scratchCapacityFrames * 2, 0.0f);
        activeSampleRate_ = chosenRate;

        const unsigned long reqFrames = config.bufferFrames > 0
                                      ? static_cast<unsigned long>(config.bufferFrames)
                                      : paFramesPerBufferUnspecified;

        PaStream* candidateStream = nullptr;
        PaError err = Pa_OpenStream(&candidateStream,
                                    &inParams,
                                    &outParams,
                                    chosenRate,
                                    reqFrames,
                                    paNoFlag,
                                    &PortAudioBackend::PaCallback,
                                    this);
        if (err != paNoError && reqFrames != paFramesPerBufferUnspecified) {
            err = Pa_OpenStream(&candidateStream,
                                &inParams,
                                &outParams,
                                chosenRate,
                                paFramesPerBufferUnspecified,
                                paNoFlag,
                                &PortAudioBackend::PaCallback,
                                this);
        }
        if (err != paNoError || !candidateStream) {
            lastError_ = Pa_GetErrorText(err);
            return false;
        }

        stream_ = candidateStream;
        Pa_SetStreamFinishedCallback(stream_, &PortAudioBackend::StreamFinishedCallback);

        const PaStreamInfo* info = Pa_GetStreamInfo(stream_);
        metrics_.activeHostApi    = HostApiFromPaType(paType, api == HostApiKind::WasapiExclusive);
        metrics_.inputDeviceName  = inDev->name  ? inDev->name  : "Input";
        metrics_.outputDeviceName = outDev->name ? outDev->name : "Output";
        metrics_.sampleRate       = (info && info->sampleRate > 0.0) ? info->sampleRate : chosenRate;
        metrics_.bufferFrames     = config.bufferFrames > 0 ? config.bufferFrames : cfg::kPeriodFrames;
        if (info) {
            metrics_.inputLatencyMs     = info->inputLatency * 1000.0;
            metrics_.outputLatencyMs    = info->outputLatency * 1000.0;
            metrics_.roundTripLatencyMs = (info->inputLatency + info->outputLatency) * 1000.0;
        } else {
            const double bufMs = 1000.0 * metrics_.bufferFrames / metrics_.sampleRate;
            metrics_.inputLatencyMs     = bufMs;
            metrics_.outputLatencyMs    = bufMs;
            metrics_.roundTripLatencyMs = 2.0 * bufMs;
        }
        activeSampleRate_ = metrics_.sampleRate;
        return true;
    }

    static int PaCallback(const void* input, void* output, unsigned long frameCount,
                          const PaStreamCallbackTimeInfo* /*timeInfo*/,
                          PaStreamCallbackFlags statusFlags, void* userData) {
        auto* self = static_cast<PortAudioBackend*>(userData);
        if (!self) return paAbort;

        if (statusFlags & (paInputUnderflow | paInputOverflow | paOutputUnderflow | paOutputOverflow)) {
            self->xruns_.fetch_add(1, std::memory_order_relaxed);
        }

        const float* inPtr  = static_cast<const float*>(input);
        float*       outPtr = static_cast<float*>(output);

        if (self->callback_) {
            const float* cbIn = inPtr;
            if (inPtr && self->actualInChannels_ == 1) {
                if (frameCount * 2 <= self->monoExpandScratch_.size()) {
                    for (unsigned long i = 0; i < frameCount; ++i) {
                        const float s = inPtr[i];
                        self->monoExpandScratch_[2 * i]     = s;
                        self->monoExpandScratch_[2 * i + 1] = s;
                    }
                    cbIn = self->monoExpandScratch_.data();
                } else {
                    cbIn = nullptr;
                }
            }

            const bool foldMonoOut = (outPtr != nullptr && self->actualOutChannels_ == 1);
            if (foldMonoOut && frameCount * 2 <= self->monoOutScratch_.size()) {
                self->callback_(cbIn, self->monoOutScratch_.data(),
                                static_cast<uint32_t>(frameCount), self->activeSampleRate_);
                for (unsigned long i = 0; i < frameCount; ++i) {
                    outPtr[i] = self->monoOutScratch_[2 * i];
                }
            } else if (foldMonoOut) {
                std::memset(outPtr, 0, frameCount * sizeof(float));
            } else {
                self->callback_(cbIn, outPtr,
                                static_cast<uint32_t>(frameCount), self->activeSampleRate_);
            }
        } else if (outPtr) {
            std::memset(outPtr, 0, frameCount * self->actualOutChannels_ * sizeof(float));
        }
        return paContinue;
    }

    static void StreamFinishedCallback(void* userData) {
        auto* self = static_cast<PortAudioBackend*>(userData);
        if (self && !self->stopping_.load(std::memory_order_relaxed)) {
            self->deviceLost_.store(true, std::memory_order_relaxed);
        }
    }

    PaRuntimeGuard      pa_;
    PaStream*           stream_            = nullptr;
    std::atomic<bool>   running_{false};
    std::atomic<bool>   stopping_{false};
    std::atomic<bool>   deviceLost_{false};
    std::atomic<uint64_t> xruns_{0};
    AudioStreamMetrics  metrics_{};
    AudioCallback       callback_;
    std::vector<float>  monoExpandScratch_;
    std::vector<float>  monoOutScratch_;
    uint32_t            actualInChannels_  = cfg::kChannelsIn;
    uint32_t            actualOutChannels_ = cfg::kChannelsOut;
    double              activeSampleRate_  = static_cast<double>(cfg::kSampleRate);
    std::string         lastError_;
};

}  // namespace

std::unique_ptr<IAudioBackend> CreateDefaultAudioBackend() {
    return std::make_unique<PortAudioBackend>();
}
