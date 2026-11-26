// =====================================================================================
//  subhz_miniaudio_backend.cpp - Miniaudio implementation of IAudioBackend
// =====================================================================================
#if defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
#endif

#define MA_NO_DECODING
#define MA_NO_ENCODING
#define MA_NO_GENERATION
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#define MA_NO_ENGINE
#define MA_API static
#define MINIAUDIO_IMPLEMENTATION
#if defined(__GNUC__)
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "miniaudio.h"
#if defined(__GNUC__)
    #pragma GCC diagnostic pop
#endif

#include "subhz_backend.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <utility>

namespace {

class MiniaudioBackend final : public IAudioBackend {
public:
    ~MiniaudioBackend() override { stop(); }

    std::vector<HostApiKind> availableHostApis() const override {
#if defined(_WIN32)
        return { HostApiKind::WasapiShared, HostApiKind::WasapiExclusive };
#elif defined(__APPLE__)
        return { HostApiKind::CoreAudio };
#else
        return { HostApiKind::Alsa };
#endif
    }

    std::vector<AudioDeviceInfo> enumerateDevices(HostApiKind api) override {
        std::vector<AudioDeviceInfo> result;
        if (!InitTempContext()) return result;

        ma_device_info* pbInfos  = nullptr;
        ma_uint32       pbCount  = 0;
        ma_device_info* capInfos = nullptr;
        ma_uint32       capCount = 0;
        if (ma_context_get_devices(&context_, &pbInfos, &pbCount, &capInfos, &capCount) == MA_SUCCESS) {
            const HostApiKind resolvedApi = ResolveHostApi(api);
            for (ma_uint32 i = 0; i < capCount; ++i) {
                AudioDeviceInfo info;
                info.name                 = capInfos[i].name;
                info.hostApi              = resolvedApi;
                info.maxInputChannels     = cfg::kChannelsIn;
                info.defaultSampleRate    = static_cast<double>(cfg::kSampleRate);
                info.supportedSampleRates = { 44100.0, 48000.0, 96000.0 };
                info.isDefaultInput       = (capInfos[i].isDefault != 0);
                result.push_back(std::move(info));
            }
            for (ma_uint32 i = 0; i < pbCount; ++i) {
                auto it = std::find_if(result.begin(), result.end(), [&](const AudioDeviceInfo& d) {
                    return d.name == pbInfos[i].name;
                });
                if (it != result.end()) {
                    it->maxOutputChannels = cfg::kChannelsOut;
                    it->isDefaultOutput   = (pbInfos[i].isDefault != 0);
                } else {
                    AudioDeviceInfo info;
                    info.name                 = pbInfos[i].name;
                    info.hostApi              = resolvedApi;
                    info.maxOutputChannels    = cfg::kChannelsOut;
                    info.defaultSampleRate    = static_cast<double>(cfg::kSampleRate);
                    info.supportedSampleRates = { 44100.0, 48000.0, 96000.0 };
                    info.isDefaultOutput      = (pbInfos[i].isDefault != 0);
                    result.push_back(std::move(info));
                }
            }
        }
        ShutdownContext();
        return result;
    }

    bool openStream(const AudioStreamConfig& config, AudioCallback callback) override {
        stop();
        callback_ = std::move(callback);
        deviceLost_.store(false, std::memory_order_relaxed);
        deviceRerouted_.store(false, std::memory_order_relaxed);
        stopping_.store(false, std::memory_order_relaxed);
        lastError_.clear();

        if (!InitTempContext()) {
            lastError_ = "Failed to initialize audio context";
            return false;
        }

        ma_device_info* pbInfos  = nullptr;
        ma_uint32       pbCount  = 0;
        ma_device_info* capInfos = nullptr;
        ma_uint32       capCount = 0;
        ma_context_get_devices(&context_, &pbInfos, &pbCount, &capInfos, &capCount);

        ma_device_id capId{};
        ma_device_id pbId{};
        bool hasCapId = false;
        bool hasPbId  = false;
        if (!config.inputDeviceName.empty() && capInfos) {
            for (ma_uint32 i = 0; i < capCount; ++i) {
                if (config.inputDeviceName == capInfos[i].name) {
                    capId    = capInfos[i].id;
                    hasCapId = true;
                    break;
                }
            }
            if (!hasCapId) {
                lastError_ = "Saved input device not found";
                ShutdownContext();
                return false;
            }
        }
        if (!config.outputDeviceName.empty() && pbInfos) {
            for (ma_uint32 i = 0; i < pbCount; ++i) {
                if (config.outputDeviceName == pbInfos[i].name) {
                    pbId    = pbInfos[i].id;
                    hasPbId = true;
                    break;
                }
            }
            if (!hasPbId) {
                lastError_ = "Saved output device not found";
                ShutdownContext();
                return false;
            }
        }

        const HostApiKind resolvedApi = ResolveHostApi(config.hostApi);
        const ma_share_mode shareMode = (resolvedApi == HostApiKind::WasapiExclusive)
                                      ? ma_share_mode_exclusive
                                      : ma_share_mode_shared;

        ma_device_config maCfg = ma_device_config_init(ma_device_type_duplex);
        maCfg.capture.format           = ma_format_f32;
        maCfg.capture.channels         = config.inputChannels;
        maCfg.capture.shareMode        = shareMode;
        if (hasCapId) maCfg.capture.pDeviceID = &capId;
        maCfg.playback.format          = ma_format_f32;
        maCfg.playback.channels        = config.outputChannels;
        maCfg.playback.shareMode       = shareMode;
        if (hasPbId) maCfg.playback.pDeviceID = &pbId;
        maCfg.sampleRate               = config.sampleRate > 0.0
                                       ? static_cast<ma_uint32>(config.sampleRate)
                                       : cfg::kSampleRate;
        maCfg.periodSizeInFrames       = config.bufferFrames;
        maCfg.periods                  = cfg::kPeriods;
        maCfg.performanceProfile       = ma_performance_profile_low_latency;
        maCfg.wasapi.usage             = ma_wasapi_usage_pro_audio;
        maCfg.wasapi.noAutoConvertSRC  = (shareMode == ma_share_mode_exclusive) ? MA_TRUE : MA_FALSE;
        maCfg.dataCallback             = DataCallback;
        maCfg.notificationCallback     = NotificationCallback;
        maCfg.pUserData                = this;

        if (ma_device_init(&context_, &maCfg, &device_) != MA_SUCCESS) {
            lastError_ = "Failed to open duplex audio stream";
            ShutdownContext();
            return false;
        }
        deviceOpen_ = true;

        char capName[MA_MAX_DEVICE_NAME_LENGTH + 1]{};
        char pbName[MA_MAX_DEVICE_NAME_LENGTH + 1]{};
        ma_device_get_name(&device_, ma_device_type_capture,  capName, sizeof(capName), nullptr);
        ma_device_get_name(&device_, ma_device_type_playback, pbName,  sizeof(pbName),  nullptr);

        metrics_.activeHostApi    = resolvedApi;
        metrics_.inputDeviceName  = capName;
        metrics_.outputDeviceName = pbName;
        metrics_.sampleRate       = static_cast<double>(device_.sampleRate);
        metrics_.bufferFrames     = device_.playback.internalPeriodSizeInFrames;
        if (device_.playback.internalSampleRate > 0 && device_.capture.internalSampleRate > 0) {
            const double pbMs  = 1000.0 * device_.playback.internalPeriodSizeInFrames
                               / static_cast<double>(device_.playback.internalSampleRate);
            const double capMs = 1000.0 * device_.capture.internalPeriodSizeInFrames
                               / static_cast<double>(device_.capture.internalSampleRate);
            metrics_.inputLatencyMs     = capMs;
            metrics_.outputLatencyMs    = pbMs * device_.playback.internalPeriods;
            metrics_.roundTripLatencyMs = metrics_.inputLatencyMs + metrics_.outputLatencyMs;
        }
        return true;
    }

    bool start() override {
        if (!deviceOpen_) return false;
        if (running_.load(std::memory_order_relaxed)) return true;
        if (ma_device_start(&device_) != MA_SUCCESS) {
            lastError_ = "Failed to start audio device";
            return false;
        }
        running_.store(true, std::memory_order_release);
        return true;
    }

    void stop() override {
        stopping_.store(true, std::memory_order_relaxed);
        if (deviceOpen_) {
            ma_device_uninit(&device_);
            deviceOpen_ = false;
        }
        running_.store(false, std::memory_order_release);
        ShutdownContext();
    }

    bool isRunning() const noexcept override { return running_.load(std::memory_order_acquire); }
    bool isDeviceLost() const noexcept override { return deviceLost_.load(std::memory_order_relaxed); }

    bool consumeDeviceRerouted() noexcept override {
        if (!deviceRerouted_.exchange(false, std::memory_order_relaxed) || !deviceOpen_) {
            return false;
        }
        char capName[MA_MAX_DEVICE_NAME_LENGTH + 1]{};
        char pbName[MA_MAX_DEVICE_NAME_LENGTH + 1]{};
        ma_device_get_name(&device_, ma_device_type_capture,  capName, sizeof(capName), nullptr);
        ma_device_get_name(&device_, ma_device_type_playback, pbName,  sizeof(pbName),  nullptr);
        metrics_.inputDeviceName  = capName;
        metrics_.outputDeviceName = pbName;
        return true;
    }

    AudioStreamMetrics metrics() const override { return metrics_; }
    uint64_t           xrunCount() const noexcept override { return xruns_.load(std::memory_order_relaxed); }
    void               resetXrunCount() noexcept override { xruns_.store(0, std::memory_order_relaxed); }
    const char*        lastError() const noexcept override { return lastError_.c_str(); }

private:
    static HostApiKind ResolveHostApi(HostApiKind api) noexcept {
        if (api != HostApiKind::Auto) return api;
#if defined(_WIN32)
        return HostApiKind::WasapiShared;
#elif defined(__APPLE__)
        return HostApiKind::CoreAudio;
#else
        return HostApiKind::Alsa;
#endif
    }

    bool InitTempContext() noexcept {
        if (contextOk_) return true;
#if defined(_WIN32)
        const ma_backend backends[] = { ma_backend_wasapi };
        contextOk_ = (ma_context_init(backends, 1, nullptr, &context_) == MA_SUCCESS);
#else
        contextOk_ = (ma_context_init(nullptr, 0, nullptr, &context_) == MA_SUCCESS);
#endif
        return contextOk_;
    }

    void ShutdownContext() noexcept {
        if (contextOk_) {
            ma_context_uninit(&context_);
            contextOk_ = false;
        }
    }

    static void DataCallback(ma_device* device, void* output, const void* input,
                             ma_uint32 frameCount) {
        auto* self = static_cast<MiniaudioBackend*>(device->pUserData);
        if (self && self->callback_) {
            self->callback_(static_cast<const float*>(input),
                            static_cast<float*>(output),
                            frameCount,
                            self->metrics_.sampleRate);
        }
    }

    static void NotificationCallback(const ma_device_notification* n) {
        if (!n || !n->pDevice) return;
        auto* self = static_cast<MiniaudioBackend*>(n->pDevice->pUserData);
        if (!self) return;
        if (n->type == ma_device_notification_type_stopped) {
            if (!self->stopping_.load(std::memory_order_relaxed)) {
                self->deviceLost_.store(true, std::memory_order_relaxed);
            }
        } else if (n->type == ma_device_notification_type_rerouted) {
            self->deviceRerouted_.store(true, std::memory_order_relaxed);
        }
    }

    ma_context          context_{};
    ma_device           device_{};
    bool                contextOk_  = false;
    bool                deviceOpen_ = false;
    std::atomic<bool>   running_{false};
    std::atomic<bool>   stopping_{false};
    std::atomic<bool>   deviceLost_{false};
    std::atomic<bool>   deviceRerouted_{false};
    std::atomic<uint64_t> xruns_{0};
    AudioStreamMetrics  metrics_{};
    AudioCallback       callback_;
    std::string         lastError_;
};

}  // namespace

std::unique_ptr<IAudioBackend> CreateDefaultAudioBackend() {
    return std::make_unique<MiniaudioBackend>();
}
