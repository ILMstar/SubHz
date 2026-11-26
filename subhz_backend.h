// =====================================================================================
//  subhz_backend.h - Hardware-agnostic IAudioBackend interface & cross-platform types
// =====================================================================================
#pragma once

#include "subhz_config.h"
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#if defined(AudioCallback)
    #error "AudioCallback macro collision detected"
#endif

namespace subhz {
using AudioCallback = std::function<void(const float* in, float* out, uint32_t frames, double sampleRate)>;
}  // namespace subhz
using AudioCallback = subhz::AudioCallback;

enum class HostApiKind : int {
    Auto = 0,
    Asio,
    WasapiExclusive,
    WasapiShared,
    CoreAudio,
    Jack,
    Alsa
};

inline const char* HostApiToId(HostApiKind api) noexcept {
    switch (api) {
        case HostApiKind::Auto:            return "auto";
        case HostApiKind::Asio:            return "asio";
        case HostApiKind::WasapiExclusive: return "wasapi_exclusive";
        case HostApiKind::WasapiShared:    return "wasapi_shared";
        case HostApiKind::CoreAudio:       return "coreaudio";
        case HostApiKind::Jack:            return "jack";
        case HostApiKind::Alsa:            return "alsa";
    }
    return "auto";
}

inline const char* HostApiDisplayName(HostApiKind api) noexcept {
    switch (api) {
        case HostApiKind::Auto:            return "AUTO";
        case HostApiKind::Asio:            return "ASIO";
        case HostApiKind::WasapiExclusive: return "WASAPI EXCL";
        case HostApiKind::WasapiShared:    return "WASAPI";
        case HostApiKind::CoreAudio:       return "CoreAudio";
        case HostApiKind::Jack:            return "JACK";
        case HostApiKind::Alsa:            return "ALSA";
    }
    return "AUTO";
}

inline HostApiKind HostApiFromId(const char* id) noexcept {
    if (!id) return HostApiKind::Auto;
    if (std::strcmp(id, "asio") == 0)             return HostApiKind::Asio;
    if (std::strcmp(id, "wasapi_exclusive") == 0) return HostApiKind::WasapiExclusive;
    if (std::strcmp(id, "wasapi_shared") == 0)    return HostApiKind::WasapiShared;
    if (std::strcmp(id, "coreaudio") == 0)        return HostApiKind::CoreAudio;
    if (std::strcmp(id, "jack") == 0)             return HostApiKind::Jack;
    if (std::strcmp(id, "alsa") == 0)             return HostApiKind::Alsa;
    return HostApiKind::Auto;
}

struct AudioDeviceInfo {
    std::string         name;
    HostApiKind         hostApi            = HostApiKind::Auto;
    uint32_t            maxInputChannels   = 0;
    uint32_t            maxOutputChannels  = 0;
    double              defaultSampleRate  = 48000.0;
    std::vector<double> supportedSampleRates;
    bool                isDefaultInput     = false;
    bool                isDefaultOutput    = false;
};

struct AudioStreamConfig {
    HostApiKind hostApi         = HostApiKind::Auto;
    std::string inputDeviceName;
    std::string outputDeviceName;
    double      sampleRate      = 0.0;   // 0 = use device native default sample rate
    uint32_t    bufferFrames    = cfg::kPeriodFrames;
    uint32_t    inputChannels   = cfg::kChannelsIn;
    uint32_t    outputChannels  = cfg::kChannelsOut;
};

struct AudioStreamMetrics {
    HostApiKind activeHostApi      = HostApiKind::Auto;
    std::string inputDeviceName    = "none";
    std::string outputDeviceName   = "none";
    double      sampleRate         = static_cast<double>(cfg::kSampleRate);
    uint32_t    bufferFrames       = cfg::kPeriodFrames;
    double      inputLatencyMs     = 0.0;
    double      outputLatencyMs    = 0.0;
    double      roundTripLatencyMs = 0.0;
};

class IAudioBackend {
public:
    virtual ~IAudioBackend() = default;

    virtual std::vector<HostApiKind>     availableHostApis() const = 0;
    virtual std::vector<AudioDeviceInfo> enumerateDevices(HostApiKind api = HostApiKind::Auto) = 0;
    virtual bool openStream(const AudioStreamConfig& config, AudioCallback callback) = 0;
    virtual bool start() = 0;
    virtual void stop() = 0;

    virtual bool isRunning() const noexcept = 0;
    virtual bool isDeviceLost() const noexcept = 0;
    virtual bool consumeDeviceRerouted() noexcept { return false; }

    virtual AudioStreamMetrics metrics() const = 0;
    virtual uint64_t           xrunCount() const noexcept = 0;
    virtual void               resetXrunCount() noexcept = 0;
    virtual const char*        lastError() const noexcept = 0;
};

std::unique_ptr<IAudioBackend> CreateDefaultAudioBackend();
