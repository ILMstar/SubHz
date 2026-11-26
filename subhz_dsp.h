// =====================================================================================
//  subhz_dsp.h - Modular OOP DSP chain nodes, click-free parameter smoothing & presets
// =====================================================================================
#pragma once

#include "subhz_config.h"
#include <cstdint>

// -------------------------------------------------------------------------------------
//  DSP node interface
// -------------------------------------------------------------------------------------
class IDspNode {
public:
    virtual ~IDspNode() = default;
    virtual void  prepare(double sampleRate, uint32_t maxBlockSize) noexcept = 0;
    virtual float process(float sample, float sampleRate) noexcept = 0;
};

// -------------------------------------------------------------------------------------
//  DcBlockerNode: 1st-order DC-blocking HPF (10 Hz). Removes ADC DC offset and sub-5 Hz
//  rumble with < 0.45 dB loss at low B0 (30.87 Hz) and < 0.25 dB at E1 (41.20 Hz).
// -------------------------------------------------------------------------------------
class DcBlockerNode final : public IDspNode {
public:
    void prepare(double sampleRate, uint32_t /*maxBlockSize*/) noexcept override {
        if (sampleRate <= 0.0) return;
        cachedRate_ = static_cast<float>(sampleRate);
        hpR_ = std::exp(-2.0 * cfg::kPi * cfg::kDcBlockHz / sampleRate);
        if (!std::isfinite(hpX1_)) hpX1_ = 0.0;
        if (!std::isfinite(hpY1_)) hpY1_ = 0.0;
    }

    float process(float sample, float sampleRate) noexcept override {
        if (sampleRate != cachedRate_) prepare(sampleRate, 512);
        const double x  = std::isfinite(sample) ? static_cast<double>(sample) : 0.0;
        const double hp = x - hpX1_ + hpR_ * hpY1_;
        hpX1_    = x;
        hpY1_    = std::isfinite(hp) ? hp : 0.0;
        lastOut_ = static_cast<float>(hpY1_);
        return lastOut_;
    }

    float LastOutput() const noexcept { return lastOut_; }

private:
    float  cachedRate_ = 0.0f;
    double hpR_ = 0.0, hpX1_ = 0.0, hpY1_ = 0.0;
    float  lastOut_    = 0.0f;
};

// -------------------------------------------------------------------------------------
//  EnvelopeNoiseGateNode: peak envelope (1 ms attack / 80 ms release) drives a
//  hysteretic open/close decision (open > -54 dBFS, close < -62 dBFS).
// -------------------------------------------------------------------------------------
class EnvelopeNoiseGateNode final : public IDspNode {
public:
    void prepare(double sampleRate, uint32_t /*maxBlockSize*/) noexcept override {
        if (sampleRate <= 0.0) return;
        UpdateCoefficients(static_cast<float>(sampleRate));
    }

    float process(float sample, float sampleRate) noexcept override {
        if (sampleRate != cachedRate_) prepare(sampleRate, 512);

        const float level    = std::isfinite(sample) ? std::fabs(sample) : 0.0f;
        const float envCoeff = level > envelope_ ? attackCoeff_ : releaseCoeff_;
        envelope_ += (level - envelope_) * envCoeff;

        const bool wasOpen = open_;
        if (!open_ && envelope_ >= openThreshold_)      open_ = true;
        else if (open_ && envelope_ < closeThreshold_)  open_ = false;
        if (open_ != wasOpen) isOpen_.store(open_, std::memory_order_relaxed);

        const bool  enabled   = enabled_.load(std::memory_order_relaxed);
        const float target    = (!enabled || open_) ? 1.0f : 0.0f;
        const float gainCoeff = target > gain_ ? attackCoeff_ : releaseCoeff_;
        gain_ += (target - gain_) * gainCoeff;
        return sample * gain_;
    }

    void  SetEnabled(bool on) noexcept { enabled_.store(on, std::memory_order_relaxed); }
    bool  Enabled() const noexcept { return enabled_.load(std::memory_order_relaxed); }
    bool  IsOpen()  const noexcept { return isOpen_.load(std::memory_order_relaxed); }
    float Gain()    const noexcept { return gain_; }

private:
    void UpdateCoefficients(float sampleRate) noexcept {
        cachedRate_     = sampleRate;
        attackCoeff_    = OnePoleCoeff(cfg::kGateAttackMs, sampleRate);
        releaseCoeff_   = OnePoleCoeff(cfg::kGateReleaseMs, sampleRate);
        openThreshold_  = DbToLin(cfg::kGateOpenDb);
        closeThreshold_ = DbToLin(cfg::kGateCloseDb);
    }

    std::atomic<bool> enabled_{false};
    std::atomic<bool> isOpen_{false};
    float cachedRate_     = 0.0f;
    float attackCoeff_    = 1.0f;
    float releaseCoeff_   = 1.0f;
    float openThreshold_  = 1.0f;
    float closeThreshold_ = 1.0f;
    float envelope_       = 0.0f;
    float gain_           = 1.0f;
    bool  open_           = false;
};

// -------------------------------------------------------------------------------------
//  CompressorNode: Optical-style feed-forward bass compressor (10 ms attack, 120 ms
//  release to 37%, 4:1 ratio).
//  - Uses a 6.67 ms bucketed peak bridge (scaled with sampleRate) into a SINGLE dB-domain
//    ballistic stage so release is genuinely 120 ms (avoiding 245 ms double-smoother lag).
//  - Smooths thresholdDb and makeupGainDb transitions over 15 ms so preset switches
//    never click, then caches linear gains with zero trig/pow calls at steady state.
// -------------------------------------------------------------------------------------
class CompressorNode final : public IDspNode {
public:
    void prepare(double sampleRate, uint32_t /*maxBlockSize*/) noexcept override {
        if (sampleRate <= 0.0) return;
        const float sr = static_cast<float>(sampleRate);
        cachedRate_     = sr;
        attackCoeff_    = OnePoleCoeff(cfg::kCompAttackMs, sr);
        releaseCoeff_   = OnePoleCoeff(cfg::kCompFilterRelMs, sr);
        paramCoeff_     = OnePoleCoeff(cfg::kParamSmoothMs, sr);
        bucketLen_      = std::max<size_t>(
            1, static_cast<size_t>(std::lround(sampleRate * (0.320 / 48.0) / static_cast<double>(kNumBuckets))));
        bucketSamples_  = 0;
        bucketMax_      = 0.0f;
        peakRing_.fill(0.0f);
        ringIdx_        = 0;
        smoothThreshDb_ = thresholdDb_.load(std::memory_order_relaxed);
        smoothMakeupDb_ = makeupGainDb_.load(std::memory_order_relaxed);
        thresholdLin_   = DbToLin(smoothThreshDb_);
        makeupLin_      = DbToLin(smoothMakeupDb_);
    }

    float process(float sample, float sampleRate) noexcept override {
        if (sampleRate != cachedRate_) prepare(sampleRate, 512);

        const float targetThreshDb = thresholdDb_.load(std::memory_order_relaxed);
        const float targetMakeupDb = makeupGainDb_.load(std::memory_order_relaxed);

        if (smoothThreshDb_ != targetThreshDb || smoothMakeupDb_ != targetMakeupDb) {
            smoothThreshDb_ += (targetThreshDb - smoothThreshDb_) * paramCoeff_;
            smoothMakeupDb_ += (targetMakeupDb - smoothMakeupDb_) * paramCoeff_;
            if (std::fabs(targetThreshDb - smoothThreshDb_) <= 1e-4f) smoothThreshDb_ = targetThreshDb;
            if (std::fabs(targetMakeupDb - smoothMakeupDb_) <= 1e-4f) smoothMakeupDb_ = targetMakeupDb;
            thresholdLin_ = DbToLin(smoothThreshDb_);
            makeupLin_    = DbToLin(smoothMakeupDb_);
        }

        // 6.67 ms sliding peak bridge (16 buckets scaled by sample rate)
        const float absX = std::isfinite(sample) ? std::fabs(sample) : 0.0f;
        bucketMax_ = std::max(bucketMax_, absX);
        if (++bucketSamples_ >= bucketLen_) {
            peakRing_[ringIdx_] = bucketMax_;
            ringIdx_            = (ringIdx_ + 1) & (kNumBuckets - 1);
            bucketMax_          = 0.0f;
            bucketSamples_      = 0;
        }
        float env = bucketMax_;
        for (float p : peakRing_) env = std::max(env, p);

        float targetGrDb = 0.0f;
        if (env > thresholdLin_ && thresholdLin_ > 1e-6f) {
            constexpr float kSlope = 1.0f - (1.0f / cfg::kCompRatio);   // 0.75 for 4:1
            const float overDb = 20.0f * std::log10(env / thresholdLin_);
            targetGrDb = kSlope * overDb;
        }

        const float grCoeff = targetGrDb > grMeterDb_ ? attackCoeff_ : releaseCoeff_;
        grMeterDb_ += (targetGrDb - grMeterDb_) * grCoeff;
        if (!std::isfinite(grMeterDb_) || grMeterDb_ < 1e-6f) grMeterDb_ = 0.0f;
        gainReductionDb_.store(grMeterDb_, std::memory_order_relaxed);

        const float compGain = grMeterDb_ > 1e-4f ? DbToLin(-grMeterDb_) : 1.0f;
        return sample * (compGain * makeupLin_);
    }

    void  SetThresholdDb(float db) noexcept {
        thresholdDb_.store(std::clamp(db, -48.0f, 0.0f), std::memory_order_relaxed);
    }
    float ThresholdDb() const noexcept { return thresholdDb_.load(std::memory_order_relaxed); }

    void  SetMakeupGainDb(float db) noexcept {
        makeupGainDb_.store(std::clamp(db, -12.0f, 24.0f), std::memory_order_relaxed);
    }
    float MakeupGainDb() const noexcept { return makeupGainDb_.load(std::memory_order_relaxed); }

    float GainReductionDb() const noexcept {
        return gainReductionDb_.load(std::memory_order_relaxed);
    }

private:
    static constexpr size_t kNumBuckets = 16;

    std::atomic<float> thresholdDb_{cfg::kCompDefaultThreshDb};
    std::atomic<float> makeupGainDb_{cfg::kCompDefaultMakeupDb};
    std::atomic<float> gainReductionDb_{0.0f};

    std::array<float, kNumBuckets> peakRing_{};
    size_t ringIdx_        = 0;
    size_t bucketLen_      = 20;
    size_t bucketSamples_  = 0;
    float  bucketMax_      = 0.0f;

    float  cachedRate_     = 0.0f;
    float  smoothThreshDb_ = cfg::kCompDefaultThreshDb;
    float  smoothMakeupDb_ = cfg::kCompDefaultMakeupDb;
    float  attackCoeff_    = 1.0f;
    float  releaseCoeff_   = 1.0f;
    float  paramCoeff_     = 1.0f;
    float  thresholdLin_   = 1.0f;
    float  makeupLin_      = 1.0f;
    float  grMeterDb_      = 0.0f;
};

// -------------------------------------------------------------------------------------
//  BassOverdriveNode: 1st-order complementary crossover at 150 Hz splits the signal into
//  a clean tight lowBand (<150 Hz) and a highBand (>150 Hz) driven through 2x/4x
//  oversampled (up to 192 kHz) asymmetric tube-style soft clipping:
//  tanh(u * drive + 0.1) - tanh(0.1) with automatic gain compensation, 4th-order
//  Butterworth anti-aliasing low-pass filter before decimation, and a 15 Hz post-clip
//  DC blocker so asymmetric rectification never injects DC offset downstream.
// -------------------------------------------------------------------------------------
class BassOverdriveNode final : public IDspNode {
public:
    void prepare(double sampleRate, uint32_t /*maxBlockSize*/) noexcept override {
        if (sampleRate <= 0.0) return;
        const float sr       = static_cast<float>(sampleRate);
        const int   osFactor = oversample_.load(std::memory_order_relaxed);
        cachedRate_  = sr;
        cachedOs_    = osFactor;
        lpCoeff_     = static_cast<float>(
            1.0 - std::exp(-2.0 * cfg::kPi * cfg::kOverdriveCrossHz / sampleRate));
        dcR_         = std::exp(-2.0 * cfg::kPi * cfg::kOdDcBlockHz / sampleRate);
        mixCoeff_    = OnePoleCoeff(cfg::kCabToggleMs, sr);
        paramCoeff_  = OnePoleCoeff(cfg::kParamSmoothMs, sr);
        smoothDrive_ = drive_.load(std::memory_order_relaxed);
        driveComp_   = 1.0f / std::pow(std::max(smoothDrive_, 1.0f), 0.55f);
        UpdateAntiAliasFilter(sr, osFactor);
    }

    float process(float sample, float sampleRate) noexcept override {
        const float targetDrive = drive_.load(std::memory_order_relaxed);
        const int   osFactor    = oversample_.load(std::memory_order_relaxed);
        if (sampleRate != cachedRate_ || osFactor != cachedOs_) {
            prepare(sampleRate, 512);
        }

        if (smoothDrive_ != targetDrive) {
            smoothDrive_ += (targetDrive - smoothDrive_) * paramCoeff_;
            if (std::fabs(targetDrive - smoothDrive_) <= 1e-4f) smoothDrive_ = targetDrive;
            driveComp_ = 1.0f / std::pow(std::max(smoothDrive_, 1.0f), 0.55f);
        }

        const float x = std::isfinite(sample) ? sample : 0.0f;

        // Complementary 1st-order crossover at 150 Hz (lowBand + highBand == x)
        lowBand_ += lpCoeff_ * (x - lowBand_);
        if (!std::isfinite(lowBand_)) lowBand_ = 0.0f;
        const float lowBand  = lowBand_;
        const float highBand = x - lowBand;

        // Asymmetric tube-style saturation on highBand (>150 Hz) + auto gain compensation
        constexpr float kBias     = 0.1f;
        const float     kBiasTanh = std::tanh(kBias);
        float           rawHi     = 0.0f;

        if (osFactor <= 1) {
            rawHi = (std::tanh(highBand * smoothDrive_ + kBias) - kBiasTanh) * driveComp_;
        } else {
            // Upsample to 96 kHz (2x) or 192 kHz (4x), saturate, anti-alias LPF, decimate
            const float prev = prevHigh_;
            const float step = (highBand - prev) / static_cast<float>(osFactor);
            double decimated = 0.0;
            for (int k = 1; k <= osFactor; ++k) {
                const float  u = prev + step * static_cast<float>(k);
                const double s = static_cast<double>(
                    (std::tanh(u * smoothDrive_ + kBias) - kBiasTanh) * driveComp_);
                decimated = RunAntiAlias(s);
            }
            rawHi = static_cast<float>(decimated);
        }
        prevHigh_ = highBand;

        // Post-saturation 15 Hz DC blocker removes rectified DC offset from asymmetric tanh
        const double dcClean = static_cast<double>(rawHi) - dcX1_ + dcR_ * dcY1_;
        dcX1_ = rawHi;
        dcY1_ = std::isfinite(dcClean) ? dcClean : 0.0;
        const float drivenHi   = static_cast<float>(dcY1_);
        const float recombined = lowBand + drivenHi;

        const bool  isBypassed  = bypass_.load(std::memory_order_relaxed);
        const float targetBlend = isBypassed ? 0.0f : blend_.load(std::memory_order_relaxed);
        smoothBlend_ += (targetBlend - smoothBlend_) * mixCoeff_;

        return x + smoothBlend_ * (recombined - x);
    }

    void  SetBypass(bool b) noexcept { bypass_.store(b, std::memory_order_relaxed); }
    bool  Bypass() const noexcept { return bypass_.load(std::memory_order_relaxed); }
    void  SetDrive(float d) noexcept {
        drive_.store(std::clamp(d, cfg::kDriveMin, cfg::kDriveMax), std::memory_order_relaxed);
    }
    float Drive() const noexcept { return drive_.load(std::memory_order_relaxed); }
    void  SetBlend(float b) noexcept {
        blend_.store(std::clamp(b, cfg::kBlendMin, cfg::kBlendMax), std::memory_order_relaxed);
    }
    float Blend() const noexcept { return blend_.load(std::memory_order_relaxed); }
    void  SetOversample(int factor) noexcept {
        oversample_.store(ClampOversample(factor), std::memory_order_relaxed);
    }
    int   Oversample() const noexcept { return oversample_.load(std::memory_order_relaxed); }

private:
    struct AaBiquad {
        double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
        double z1 = 0.0, z2 = 0.0;
    };

    static void SetupLowPass(AaBiquad& bq, double fc, double q, double osRate) noexcept {
        const double w0    = 2.0 * cfg::kPi * fc / osRate;
        const double cosw  = std::cos(w0);
        const double alpha = std::sin(w0) / (2.0 * q);
        const double a0    = 1.0 + alpha;
        bq.b0 = (1.0 - cosw) * 0.5 / a0;
        bq.b1 = (1.0 - cosw) / a0;
        bq.b2 = bq.b0;
        bq.a1 = -2.0 * cosw / a0;
        bq.a2 = (1.0 - alpha) / a0;
    }

    void UpdateAntiAliasFilter(float sampleRate, int osFactor) noexcept {
        if (osFactor <= 1) return;
        const double osRate = static_cast<double>(sampleRate) * static_cast<double>(osFactor);
        const double fc     = 0.40 * static_cast<double>(sampleRate); // 19.2 kHz @ 48 kHz base
        // 4th-order Butterworth cascade (Q1 = 0.54119610, Q2 = 1.30656296)
        SetupLowPass(aa_[0], fc, 0.541196100146197, osRate);
        SetupLowPass(aa_[1], fc, 1.306562964876376, osRate);
        for (AaBiquad& bq : aa_) {
            bq.z1 = 0.0;
            bq.z2 = 0.0;
        }
    }

    double RunAntiAlias(double x) noexcept {
        for (AaBiquad& bq : aa_) {
            const double y = bq.b0 * x + bq.z1;
            bq.z1 = bq.b1 * x - bq.a1 * y + bq.z2;
            bq.z2 = bq.b2 * x - bq.a2 * y;
            if (!std::isfinite(y) || !std::isfinite(bq.z1) || !std::isfinite(bq.z2)) {
                bq.z1 = 0.0;
                bq.z2 = 0.0;
                x     = 0.0;
            } else {
                x = y;
            }
        }
        return x;
    }

    std::atomic<bool>  bypass_{true};
    std::atomic<float> drive_{2.0f};
    std::atomic<float> blend_{0.0f};
    std::atomic<int>   oversample_{cfg::kOdOversampleDefault};

    float  cachedRate_  = 0.0f;
    int    cachedOs_    = 0;
    float  smoothDrive_ = 2.0f;
    float  lpCoeff_     = 1.0f;
    float  mixCoeff_    = 1.0f;
    float  paramCoeff_  = 1.0f;
    float  driveComp_   = 1.0f;
    float  lowBand_     = 0.0f;
    float  prevHigh_    = 0.0f;
    float  smoothBlend_ = 0.0f;
    std::array<AaBiquad, 2> aa_{};
    double dcR_ = 0.0, dcX1_ = 0.0, dcY1_ = 0.0;
};

// -------------------------------------------------------------------------------------
//  ThreeBandEqNode: 3 cascaded RBJ Audio EQ Cookbook biquad filters in Transposed
//  Direct Form II (Bass low-shelf 80 Hz Q=0.707, Mid peaking 650 Hz Q=1.0, Treble
//  high-shelf 3200 Hz Q=0.707).
//  - Smooths target dB transitions over 15 ms for click-free preset switching, then
//    snaps to exact target so zero sin/cos/pow calls occur during steady-state audio.
// -------------------------------------------------------------------------------------
class ThreeBandEqNode final : public IDspNode {
public:
    void prepare(double sampleRate, uint32_t /*maxBlockSize*/) noexcept override {
        if (sampleRate <= 0.0) return;
        const float sr = static_cast<float>(sampleRate);
        cachedRate_     = sr;
        paramCoeff_     = OnePoleCoeff(cfg::kParamSmoothMs, sr);
        smoothBassDb_   = bassDb_.load(std::memory_order_relaxed);
        smoothMidDb_    = midDb_.load(std::memory_order_relaxed);
        smoothTrebleDb_ = trebleDb_.load(std::memory_order_relaxed);
        UpdateLowShelf(bands_[0],  std::min(cfg::kEqBassHz,   0.45f * sr), cfg::kEqBassQ,   smoothBassDb_,   sr);
        UpdatePeaking(bands_[1],   std::min(cfg::kEqMidHz,    0.45f * sr), cfg::kEqMidQ,    smoothMidDb_,    sr);
        UpdateHighShelf(bands_[2], std::min(cfg::kEqTrebleHz, 0.45f * sr), cfg::kEqTrebleQ, smoothTrebleDb_, sr);
    }

    float process(float sample, float sampleRate) noexcept override {
        const float targetBass   = bassDb_.load(std::memory_order_relaxed);
        const float targetMid    = midDb_.load(std::memory_order_relaxed);
        const float targetTreble = trebleDb_.load(std::memory_order_relaxed);
        const bool  rateChanged  = (sampleRate != cachedRate_);

        if (rateChanged) {
            prepare(sampleRate, 512);
        } else {
            if (smoothBassDb_ != targetBass) {
                smoothBassDb_ += (targetBass - smoothBassDb_) * paramCoeff_;
                if (std::fabs(targetBass - smoothBassDb_) <= 1e-4f) smoothBassDb_ = targetBass;
                UpdateLowShelf(bands_[0], std::min(cfg::kEqBassHz, 0.45f * sampleRate), cfg::kEqBassQ, smoothBassDb_, sampleRate);
            }
            if (smoothMidDb_ != targetMid) {
                smoothMidDb_ += (targetMid - smoothMidDb_) * paramCoeff_;
                if (std::fabs(targetMid - smoothMidDb_) <= 1e-4f) smoothMidDb_ = targetMid;
                UpdatePeaking(bands_[1], std::min(cfg::kEqMidHz, 0.45f * sampleRate), cfg::kEqMidQ, smoothMidDb_, sampleRate);
            }
            if (smoothTrebleDb_ != targetTreble) {
                smoothTrebleDb_ += (targetTreble - smoothTrebleDb_) * paramCoeff_;
                if (std::fabs(targetTreble - smoothTrebleDb_) <= 1e-4f) smoothTrebleDb_ = targetTreble;
                UpdateHighShelf(bands_[2], std::min(cfg::kEqTrebleHz, 0.45f * sampleRate), cfg::kEqTrebleQ, smoothTrebleDb_, sampleRate);
            }
        }

        if (!std::isfinite(sample)) {
            for (Biquad& bq : bands_) {
                bq.z1 = 0.0;
                bq.z2 = 0.0;
            }
            return 0.0f;
        }

        double x = static_cast<double>(sample);
        for (Biquad& bq : bands_) {
            const double y = bq.b0 * x + bq.z1;
            bq.z1 = bq.b1 * x - bq.a1 * y + bq.z2;
            bq.z2 = bq.b2 * x - bq.a2 * y;
            if (!std::isfinite(y) || !std::isfinite(bq.z1) || !std::isfinite(bq.z2)) {
                bq.z1 = 0.0;
                bq.z2 = 0.0;
                x     = 0.0;
            } else {
                x = y;
            }
        }
        return static_cast<float>(x);
    }

    void  SetBassDb(float db) noexcept {
        bassDb_.store(std::clamp(db, cfg::kEqMinDb, cfg::kEqMaxDb), std::memory_order_relaxed);
    }
    float BassDb() const noexcept { return bassDb_.load(std::memory_order_relaxed); }

    void  SetMidDb(float db) noexcept {
        midDb_.store(std::clamp(db, cfg::kEqMinDb, cfg::kEqMaxDb), std::memory_order_relaxed);
    }
    float MidDb() const noexcept { return midDb_.load(std::memory_order_relaxed); }

    void  SetTrebleDb(float db) noexcept {
        trebleDb_.store(std::clamp(db, cfg::kEqMinDb, cfg::kEqMaxDb), std::memory_order_relaxed);
    }
    float TrebleDb() const noexcept { return trebleDb_.load(std::memory_order_relaxed); }

private:
    struct Biquad {
        double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
        double z1 = 0.0, z2 = 0.0;
    };

    static void UpdateLowShelf(Biquad& bq, float fc, float q, float gainDb, float sr) noexcept {
        const double A     = std::pow(10.0, static_cast<double>(gainDb) / 40.0);
        const double w0    = 2.0 * cfg::kPi * static_cast<double>(fc) / static_cast<double>(sr);
        const double cosw  = std::cos(w0);
        const double sinw  = std::sin(w0);
        const double alpha = sinw / (2.0 * static_cast<double>(q));
        const double beta  = 2.0 * std::sqrt(A) * alpha;

        const double a0 = (A + 1.0) + (A - 1.0) * cosw + beta;
        bq.b0 = (A * ((A + 1.0) - (A - 1.0) * cosw + beta)) / a0;
        bq.b1 = (2.0 * A * ((A - 1.0) - (A + 1.0) * cosw)) / a0;
        bq.b2 = (A * ((A + 1.0) - (A - 1.0) * cosw - beta)) / a0;
        bq.a1 = (-2.0 * ((A - 1.0) + (A + 1.0) * cosw)) / a0;
        bq.a2 = ((A + 1.0) + (A - 1.0) * cosw - beta) / a0;
    }

    static void UpdatePeaking(Biquad& bq, float fc, float q, float gainDb, float sr) noexcept {
        const double A     = std::pow(10.0, static_cast<double>(gainDb) / 40.0);
        const double w0    = 2.0 * cfg::kPi * static_cast<double>(fc) / static_cast<double>(sr);
        const double cosw  = std::cos(w0);
        const double sinw  = std::sin(w0);
        const double alpha = sinw / (2.0 * static_cast<double>(q));

        const double a0 = 1.0 + alpha / A;
        bq.b0 = (1.0 + alpha * A) / a0;
        bq.b1 = (-2.0 * cosw) / a0;
        bq.b2 = (1.0 - alpha * A) / a0;
        bq.a1 = bq.b1;
        bq.a2 = (1.0 - alpha / A) / a0;
    }

    static void UpdateHighShelf(Biquad& bq, float fc, float q, float gainDb, float sr) noexcept {
        const double A     = std::pow(10.0, static_cast<double>(gainDb) / 40.0);
        const double w0    = 2.0 * cfg::kPi * static_cast<double>(fc) / static_cast<double>(sr);
        const double cosw  = std::cos(w0);
        const double sinw  = std::sin(w0);
        const double alpha = sinw / (2.0 * static_cast<double>(q));
        const double beta  = 2.0 * std::sqrt(A) * alpha;

        const double a0 = (A + 1.0) - (A - 1.0) * cosw + beta;
        bq.b0 = (A * ((A + 1.0) + (A - 1.0) * cosw + beta)) / a0;
        bq.b1 = (-2.0 * A * ((A - 1.0) + (A + 1.0) * cosw)) / a0;
        bq.b2 = (A * ((A + 1.0) + (A - 1.0) * cosw - beta)) / a0;
        bq.a1 = (2.0 * ((A - 1.0) - (A + 1.0) * cosw)) / a0;
        bq.a2 = ((A + 1.0) - (A - 1.0) * cosw - beta) / a0;
    }

    std::atomic<float> bassDb_{0.0f};
    std::atomic<float> midDb_{0.0f};
    std::atomic<float> trebleDb_{0.0f};

    float  cachedRate_     = 0.0f;
    float  paramCoeff_     = 1.0f;
    float  smoothBassDb_   = 0.0f;
    float  smoothMidDb_    = 0.0f;
    float  smoothTrebleDb_ = 0.0f;
    std::array<Biquad, 3> bands_{};
};

// -------------------------------------------------------------------------------------
//  CabSimNode: toggleable 2nd-order Butterworth LPF "cab sim" (4.5 kHz) with 10 ms
//  click-free crossfade.
// -------------------------------------------------------------------------------------
class CabSimNode final : public IDspNode {
public:
    void prepare(double sampleRate, uint32_t /*maxBlockSize*/) noexcept override {
        if (sampleRate <= 0.0) return;
        UpdateCoefficients(static_cast<float>(sampleRate));
    }

    float process(float sample, float sampleRate) noexcept override {
        if (sampleRate != cachedRate_) prepare(sampleRate, 512);

        const double x  = std::isfinite(sample) ? static_cast<double>(sample) : 0.0;
        const double lp = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * lp + z2_;
        z2_ = b2_ * x - a2_ * lp;

        const float target = cabEnabled_.load(std::memory_order_relaxed) ? 1.0f : 0.0f;
        cabMix_ += (target - cabMix_) * mixCoeff_;
        return static_cast<float>(x + cabMix_ * (lp - x));
    }

    void SetCabEnabled(bool on) noexcept { cabEnabled_.store(on, std::memory_order_relaxed); }
    bool CabEnabled() const noexcept { return cabEnabled_.load(std::memory_order_relaxed); }

private:
    void UpdateCoefficients(float sampleRate) noexcept {
        cachedRate_ = sampleRate;
        const double fc    = std::min<double>(cfg::kCabLpfHz, 0.45 * static_cast<double>(sampleRate));
        const double w0    = 2.0 * cfg::kPi * fc / sampleRate;
        const double cosw  = std::cos(w0);
        const double alpha = std::sin(w0) / (2.0 * 0.70710678118654752);
        const double a0    = 1.0 + alpha;
        b0_ = (1.0 - cosw) * 0.5 / a0;
        b1_ = (1.0 - cosw) / a0;
        b2_ = b0_;
        a1_ = -2.0 * cosw / a0;
        a2_ = (1.0 - alpha) / a0;

        mixCoeff_ = OnePoleCoeff(cfg::kCabToggleMs, sampleRate);
    }

    std::atomic<bool> cabEnabled_{false};
    float  cachedRate_ = 0.0f;
    double b0_ = 0.0, b1_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0, z1_ = 0.0, z2_ = 0.0;
    float  cabMix_     = 0.0f;
    float  mixCoeff_   = 1.0f;
};

// -------------------------------------------------------------------------------------
//  Soft-knee safety limiter: linear below the knee, tanh saturation above it,
//  asymptotically approaching +/-0.98. C1-continuous at the knee (slope 1).
// -------------------------------------------------------------------------------------
inline float SoftKneeLimit(float x, bool& engaged) noexcept {
    if (!std::isfinite(x)) return 0.0f;
    constexpr float kRange = cfg::kLimiterCeiling - cfg::kLimiterKnee;
    const float ax = std::fabs(x);
    if (ax <= cfg::kLimiterKnee) return x;
    engaged = true;
    return std::copysign(cfg::kLimiterKnee + kRange * std::tanh((ax - cfg::kLimiterKnee) / kRange), x);
}

// -------------------------------------------------------------------------------------
//  Built-In Bass Tone Presets
// -------------------------------------------------------------------------------------
struct TonePreset {
    const char* name;
    float       compThreshDb;
    float       compMakeupDb;
    bool        odBypass;
    float       odDrive;
    float       odBlend;
    float       bassDb;
    float       midDb;
    float       trebleDb;
    bool        cabEnabled;
};

static constexpr std::array<TonePreset, 4> kPresets = {{
    { "Clean Studio DI",        -18.0f, 1.5f, true,   2.0f, 0.00f,  0.0f,  0.0f,  0.0f, false },
    { "Warm Motown Vintage",    -20.0f, 2.5f, true,   3.0f, 0.25f,  4.0f,  2.0f, -6.0f, true  },
    { "Modern Slap Scoop",      -26.0f, 5.0f, true,   4.0f, 0.30f,  5.0f, -6.0f,  6.0f, false },
    { "Darkglass Clank / Grit", -22.0f, 3.5f, false, 12.0f, 0.65f,  4.0f,  3.0f,  4.0f, true  },
}};
