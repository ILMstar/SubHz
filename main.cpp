// =====================================================================================
//  SubHz - Full-Duplex Audio & Bass DSP Rig, Visualizer & Tuner (C++17, raylib, miniaudio)
//
//  Audio thread (WASAPI duplex, shared mode default for mic APOs, exclusive [E] toggle):
//    IN (1+2 / 1 / 2) -> Pre-Trim IN Meter -> Trim -> [DcBlocker: HPF 10 Hz]
//                                                        |  (DC-blocked, pre-FX) -> dryBuffer -> Tuner
//                                                        v
//                                      [Reorderable Rack: GATE <-> COMP <-> OD (4x OS) <-> EQ <-> CAB]
//                                                        v
//                                                  Soft-knee tanh limiter
//                                                        | -> wetBuffer (48 kHz) + lowWetBuffer (12 kHz, 2.93 Hz bins)
//                                                        v
//                                                  Mute ramp -> OUT (dual mono L/R)
//
//  UI thread (raylib, VSync / 180 FPS, resizable HighDPI): AmpliTube-style studio rig layout.
// =====================================================================================

#define AudioCallback Raylib_AudioCallback
#include "raylib.h"
#undef AudioCallback

// Compatibility fallback for Raylib < 5.0 (where IsKeyPressedRepeat was introduced)
#if !defined(RAYLIB_VERSION_MAJOR) || (RAYLIB_VERSION_MAJOR < 5)
static inline bool IsKeyPressedRepeat(int) { return false; }
#endif

#include "subhz_config.h"
#include "subhz_dsp.h"
#include "subhz_tuner.h"
#include "subhz_audio.h"

#include <cmath>

namespace ui_col {
const Color kBackground  = { 0x10, 0x10, 0x12, 0xFF };
const Color kTopBarBg    = { 0x18, 0x18, 0x1C, 0xFF };
const Color kSidebarBg   = { 0x14, 0x14, 0x18, 0xFF };
const Color kStageBg     = { 0x0B, 0x0B, 0x0E, 0xFF };
const Color kTolex       = { 0x16, 0x16, 0x19, 0xFF };
const Color kOledBg      = { 0x07, 0x0A, 0x0D, 0xFF };
const Color kPanelBg     = { 0x1C, 0x1C, 0x21, 0xFF };
const Color kBrassHi     = { 0xD8, 0xB4, 0x67, 0xFF };
const Color kBrassMid    = { 0xB5, 0x8E, 0x3E, 0xFF };
const Color kBrassDark   = { 0x78, 0x5A, 0x22, 0xFF };
const Color kPiping      = { 0xDF, 0xCA, 0x92, 0xFF };
const Color kCableActive = { 0xE6, 0x8A, 0x2E, 0xFF };
const Color kCableDim    = { 0x3A, 0x3A, 0x42, 0xFF };
const Color kNeon        = { 0x00, 0xFF, 0xC8, 0xFF };
const Color kNeonLow     = { 0x00, 0xD2, 0xFF, 0xFF };
const Color kNeonHot     = { 0xAD, 0xFF, 0x2F, 0xFF };
const Color kTuneGreen   = { 0x00, 0xE6, 0x64, 0xFF };
const Color kTuneOrange  = { 0xFF, 0x9F, 0x1C, 0xFF };
const Color kTuneRed     = { 0xFF, 0x3B, 0x30, 0xFF };
const Color kGrid        = { 0x28, 0x28, 0x30, 0xFF };
}  // namespace ui_col

// -------------------------------------------------------------------------------------
//  UI helpers & interactive widgets
// -------------------------------------------------------------------------------------
static float FreqToNormLogX(float freqHz) {
    const float logMin = std::log10(cfg::kMinFreq);
    const float logMax = std::log10(cfg::kMaxFreq);
    return (std::log10(freqHz) - logMin) / (logMax - logMin);
}

static Color BlendColor(Color a, Color b, float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    auto mix = [t](unsigned char ca, unsigned char cb) {
        return static_cast<unsigned char>(std::round(
            Lerp(static_cast<float>(ca), static_cast<float>(cb), t)));
    };
    return Color{ mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), mix(a.a, b.a) };
}

static void UpdatePeakMeter(float& displayDb, float peakLin, float dt) {
    const float db     = 20.0f * std::log10(std::max(peakLin, 1e-6f));
    const float fallen = displayDb - cfg::kMeterFallDbPerSec * dt;
    displayDb = std::max(db, std::max(fallen, cfg::kMeterFloorDb));
}

static bool PointInRect(Vector2 p, int x, int y, int w, int h) {
    return p.x >= static_cast<float>(x) && p.x <= static_cast<float>(x + w) &&
           p.y >= static_cast<float>(y) && p.y <= static_cast<float>(y + h);
}

static bool gUiBlocked = false;

static bool DrawButton(int x, int y, int w, int h, const char* text, int fontSize,
                       Color fg, Color bg, Color border, bool active = false,
                       bool ignoreBlock = false) {
    const Vector2 m       = GetMousePosition();
    const bool    canHit  = ignoreBlock || !gUiBlocked;
    const bool    hovered = canHit && PointInRect(m, x, y, w, h);
    const Color   fill    = active  ? BlendColor(bg, border, 0.28f)
                          : hovered ? BlendColor(bg, RAYWHITE, 0.10f)
                                    : bg;
    DrawRectangle(x, y, w, h, fill);
    DrawRectangleLines(x, y, w, h, active || hovered ? border : ui_col::kGrid);
    const int tw = MeasureText(text, fontSize);
    DrawText(text, x + (w - tw) / 2, y + (h - fontSize) / 2, fontSize, fg);
    return hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

// Interactive hardware rotary knob (mouse vertical drag, mouse wheel, right-click reset)
static void DrawRotaryKnob(int id, int cx, int cy, int radius, const char* label,
                           const char* valText, float value, float minVal, float maxVal,
                           float defaultVal, float step, int& activeKnobId,
                           float& outNewValue, bool& outChanged) {
    outNewValue = value;
    outChanged  = false;

    const Vector2 m       = GetMousePosition();
    const float   dx      = m.x - static_cast<float>(cx);
    const float   dy      = m.y - static_cast<float>(cy);
    const bool    hovered = !gUiBlocked && ((dx * dx + dy * dy) <= static_cast<float>((radius + 8) * (radius + 8)));

    if (gUiBlocked) activeKnobId = -1;

    if (hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        activeKnobId = id;
    }
    if (activeKnobId == id) {
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            const float deltaY = GetMouseDelta().y;
            if (std::fabs(deltaY) > 0.01f) {
                const float range = maxVal - minVal;
                outNewValue = std::clamp(value - (deltaY / 110.0f) * range, minVal, maxVal);
                outChanged  = (outNewValue != value);
            }
        } else {
            activeKnobId = -1;
        }
    }
    if (hovered) {
        const float wheel = GetMouseWheelMove();
        if (std::fabs(wheel) > 0.01f) {
            outNewValue = std::clamp(value + wheel * step, minVal, maxVal);
            outChanged  = (outNewValue != value);
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            outNewValue = defaultVal;
            outChanged  = (outNewValue != value);
        }
    }

    const float norm     = std::clamp((outNewValue - minVal) / (maxVal - minVal), 0.0f, 1.0f);
    // Sweep from -135 deg (7 o'clock) to +135 deg (5 o'clock), where 0 deg is 12 o'clock (up)
    constexpr float kMinDeg = -135.0f;
    constexpr float kMaxDeg =  135.0f;

    // Surrounding scale ticks (0..10)
    for (int t = 0; t <= 10; ++t) {
        const float tf  = static_cast<float>(t) / 10.0f;
        const float deg = kMinDeg + tf * (kMaxDeg - kMinDeg);
        const float rad = (deg - 90.0f) * static_cast<float>(cfg::kPi) / 180.0f;
        const float r0  = static_cast<float>(radius + 3);
        const float r1  = static_cast<float>(radius + ((t % 5 == 0) ? 7 : 5));
        const Color tc  = (tf <= norm + 0.01f) ? Color{ 0x1A, 0x14, 0x08, 0xFF }
                                               : Color{ 0x58, 0x45, 0x1E, 0xFF };
        DrawLineEx({ cx + std::cos(rad) * r0, cy + std::sin(rad) * r0 },
                   { cx + std::cos(rad) * r1, cy + std::sin(rad) * r1 },
                   (t % 5 == 0) ? 2.0f : 1.2f, tc);
    }

    // Outer shadow + knurled skirt + brushed gold cap
    DrawCircle(cx + 1, cy + 2, static_cast<float>(radius + 1), Color{ 0x18, 0x12, 0x06, 0xAA });
    DrawCircle(cx, cy, static_cast<float>(radius), Color{ 0x22, 0x20, 0x1C, 0xFF });
    DrawCircleLines(cx, cy, static_cast<float>(radius),
                    (activeKnobId == id || hovered) ? ui_col::kNeon : Color{ 0x10, 0x0E, 0x0A, 0xFF });
    DrawCircle(cx, cy, static_cast<float>(radius - 4), ui_col::kBrassMid);
    DrawCircle(cx - 1, cy - 1, static_cast<float>(radius - 6), Color{ 0xEB, 0xCE, 0x86, 0xFF });
    DrawCircleLines(cx, cy, static_cast<float>(radius - 4), Color{ 0x55, 0x40, 0x18, 0xFF });

    // Indicator pointer line
    const float curDeg = kMinDeg + norm * (kMaxDeg - kMinDeg);
    const float curRad = (curDeg - 90.0f) * static_cast<float>(cfg::kPi) / 180.0f;
    DrawLineEx({ static_cast<float>(cx), static_cast<float>(cy) },
               { cx + std::cos(curRad) * static_cast<float>(radius - 2),
                 cy + std::sin(curRad) * static_cast<float>(radius - 2) },
               2.6f, Color{ 0x14, 0x10, 0x08, 0xFF });

    // Label above knob (engraved dark text on brass plate)
    const int lw = MeasureText(label, 11);
    DrawText(label, cx - lw / 2, cy - radius - 17, 11, Color{ 0x18, 0x12, 0x06, 0xFF });

    // Value pill below knob
    const int vw = std::max(44, MeasureText(valText, 10) + 10);
    DrawRectangle(cx - vw / 2, cy + radius + 5, vw, 13, Color{ 0x14, 0x12, 0x0E, 0xE8 });
    const int tw = MeasureText(valText, 10);
    DrawText(valText, cx - tw / 2, cy + radius + 7, 10, ui_col::kPiping);
}

// -------------------------------------------------------------------------------------
//  1. Top Studio Toolbar (Preset switcher, Save/Load JSON, Telemetry/RTL/XRUN, Quick Status)
// -------------------------------------------------------------------------------------
static void DrawTopToolbar(AudioEngine& engine, int screenW, bool& vsyncOn,
                           bool& settingsModalOpen, float xrunFlashTimer) {
    constexpr int kBarH = 38;
    DrawRectangle(0, 0, screenW, kBarH, ui_col::kTopBarBg);
    DrawLine(0, kBarH - 1, screenW, kBarH - 1, ui_col::kGrid);

    int x = 12;
    constexpr int kBtnY = 6;
    constexpr int kBtnH = 26;

    // Preset selector box (AmpliTube style)
    if (DrawButton(x, kBtnY, 24, kBtnH, "<", 14, LIGHTGRAY, ui_col::kPanelBg, ui_col::kBrassHi)) {
        engine.ApplyPreset(engine.PresetIndex() - 1);
    }
    x += 26;

    constexpr int kPresetBoxW = 186;
    DrawRectangle(x, kBtnY, kPresetBoxW, kBtnH, Color{ 0x10, 0x10, 0x14, 0xFF });
    DrawRectangleLines(x, kBtnY, kPresetBoxW, kBtnH, ui_col::kBrassMid);
    const char* presetLabel = TextFormat("%s%s", engine.PresetModified() ? "*" : "", engine.PresetName());
    DrawText(presetLabel, x + 8, kBtnY + 6, 13, ui_col::kBrassHi);
    x += kPresetBoxW + 2;

    if (DrawButton(x, kBtnY, 24, kBtnH, ">", 14, LIGHTGRAY, ui_col::kPanelBg, ui_col::kBrassHi)) {
        engine.CyclePreset();
    }
    x += 30;

    if (DrawButton(x, kBtnY, 62, kBtnH, "SAVE [S]", 10, RAYWHITE, ui_col::kPanelBg, ui_col::kNeon)) {
        engine.SaveRigPresetJson(cfg::kPresetJsonFile);
    }
    x += 66;

    if (DrawButton(x, kBtnY, 62, kBtnH, "LOAD [L]", 10, RAYWHITE, ui_col::kPanelBg, ui_col::kNeonLow)) {
        engine.LoadRigPresetJson(cfg::kPresetJsonFile);
    }
    x += 72;

    // Center Brand Title (only if wide enough not to collide with telemetry)
    const char* brand = "SubHz";
    const int   bw    = MeasureText(brand, 20);
    const int   bx    = screenW / 2 - bw / 2;

    // Right status controls: [Telemetry | RTL] [XRUN] [VSYNC] [MUTED/LIVE]
    int rx = screenW - 12;

    const bool muted = engine.Muted();
    rx -= 96;
    if (DrawButton(rx, kBtnY, 96, kBtnH, muted ? "MUTED [SPC]" : "LIVE [SPC]", 11,
                   muted ? RAYWHITE : ui_col::kBackground,
                   muted ? ui_col::kTuneRed : ui_col::kTuneGreen,
                   muted ? ui_col::kTuneRed : ui_col::kTuneGreen, true)) {
        engine.ToggleMute();
    }

    rx -= 80;
    if (DrawButton(rx, kBtnY, 74, kBtnH,
                   TextFormat("%s %d", vsyncOn ? "VSYNC" : "180Hz", GetFPS()), 10,
                   LIGHTGRAY, ui_col::kPanelBg, ui_col::kGrid)) {
        vsyncOn = !vsyncOn;
        if (vsyncOn) {
            SetWindowState(FLAG_VSYNC_HINT);
            SetTargetFPS(0);
        } else {
            ClearWindowState(FLAG_VSYNC_HINT);
            SetTargetFPS(cfg::kTargetFps);
        }
    }

    const uint64_t xruns   = engine.XrunCount();
    const bool     xrunHot = (xruns > 0) || (xrunFlashTimer > 0.0f);
    const char*    xrunTxt = (xruns > 0)
                           ? TextFormat("XRUN:%llu", static_cast<unsigned long long>(xruns))
                           : "XRUN";
    const int      xrunW   = std::max(50, MeasureText(xrunTxt, 10) + 14);
    rx -= (xrunW + 6);
    if (DrawButton(rx, kBtnY, xrunW, kBtnH, xrunTxt, 10,
                   xrunHot ? RAYWHITE : DARKGRAY,
                   xrunHot ? ui_col::kTuneRed : ui_col::kPanelBg,
                   xrunHot ? ui_col::kTuneRed : ui_col::kGrid, xrunHot)) {
        engine.ResetXrunCount();
    }

    const AudioStreamMetrics m = engine.StreamMetrics();
    const char* telTxt = (!engine.Running() || engine.DeviceLost())
                       ? "AUDIO LOST - CLICK [F3]"
                       : TextFormat("%s | %u smp | %.1f kHz | RTL: %.1f ms",
                                    HostApiDisplayName(m.activeHostApi), m.bufferFrames,
                                    m.sampleRate / 1000.0, m.roundTripLatencyMs);
    const int telW = std::clamp(MeasureText(telTxt, 11) + 20, 210, 310);
    rx -= (telW + 6);
    const bool telWarn = (!engine.Running() || engine.DeviceLost());
    if (DrawButton(rx, kBtnY, telW, kBtnH, telTxt, 11,
                   telWarn ? RAYWHITE : (m.activeHostApi == HostApiKind::Asio ? ui_col::kNeon : ui_col::kTuneGreen),
                   telWarn ? ui_col::kTuneRed : ui_col::kPanelBg,
                   telWarn ? ui_col::kTuneRed : ui_col::kBrassMid, settingsModalOpen || telWarn)) {
        settingsModalOpen = !settingsModalOpen;
    }

    if (bx > x + 8 && (bx + bw + 8) < rx) {
        DrawText(brand, bx + 1, 9, 20, Color{ 0x00, 0x00, 0x00, 0xAA });
        DrawText(brand, bx,     8, 20, ui_col::kBrassHi);
    }
}

// -------------------------------------------------------------------------------------
//  2. Upper Amp-Head Visualizer Cabinet (OLED Scope + Spectrum + Brass Faceplate Knobs)
// -------------------------------------------------------------------------------------
static void DrawAmpVisualizerCabinet(
    AudioEngine& engine, int x, int y, int w, int h,
    const std::array<float, cfg::kFftSize>& wetSamples,
    const std::array<float, cfg::kNumBars>& barHeights,
    const TunerReading& tuner, float smoothedHz, float smoothedCents,
    std::array<Vector2, cfg::kScopeSamples>& wavePoints,
    int& activeKnobId, const char* bannerText, bool bannerWarn, float bannerTimer) {

    // Outer Tolex Amp Shell
    DrawRectangle(x, y, w, h, ui_col::kTolex);
    DrawRectangleLinesEx({ static_cast<float>(x), static_cast<float>(y),
                           static_cast<float>(w), static_cast<float>(h) },
                         2.0f, Color{ 0x2C, 0x2C, 0x32, 0xFF });

    // Corner protectors (Marshall style)
    constexpr int kCorner = 14;
    for (int cx : { x, x + w - kCorner }) {
        for (int cy : { y, y + h - kCorner }) {
            DrawRectangle(cx, cy, kCorner, kCorner, Color{ 0x0A, 0x0A, 0x0C, 0xFF });
            DrawRectangleLines(cx, cy, kCorner, kCorner, Color{ 0x38, 0x38, 0x40, 0xFF });
        }
    }

    // Inner piping frame
    const int inX = x + 12;
    const int inY = y + 10;
    const int inW = w - 24;
    const int inH = h - 20;
    const int faceplateH = std::clamp(static_cast<int>(inH * 0.27f), 82, 102);
    const int oledH      = inH - faceplateH - 4;

    // ---- A. Studio OLED Visualizer Screen (replaces speaker cloth grille) -----------
    DrawRectangle(inX, inY, inW, oledH, ui_col::kOledBg);
    DrawRectangleLinesEx({ static_cast<float>(inX - 2), static_cast<float>(inY - 2),
                           static_cast<float>(inW + 4), static_cast<float>(oledH + 4) },
                         2.0f, ui_col::kPiping);

    const float padX     = static_cast<float>(inX + 10);
    const float plotW    = static_cast<float>(inW - 20);
    const float scopeTop = static_cast<float>(inY + 6);
    const float scopeH   = std::max(44.0f, static_cast<float>(oledH) * 0.23f);
    const float specTop  = scopeTop + scopeH + 6.0f;
    const float specBot  = static_cast<float>(inY + oledH - 20);
    const float specMaxH = std::max(60.0f, specBot - specTop);

    // 1) Triggered Oscilloscope strip (top of OLED)
    DrawRectangle(static_cast<int>(padX), static_cast<int>(scopeTop),
                  static_cast<int>(plotW), static_cast<int>(scopeH), Color{ 0x05, 0x08, 0x0B, 0xFF });
    DrawRectangleLines(static_cast<int>(padX), static_cast<int>(scopeTop),
                       static_cast<int>(plotW), static_cast<int>(scopeH), Color{ 0x1A, 0x24, 0x2C, 0xFF });

    float        subSampleFrac = 0.0f;
    const size_t trigIdx = FindScopeTriggerIndex(wetSamples, cfg::kScopeSamples, &subSampleFrac);
    const float  waveCenterY = scopeTop + scopeH * 0.5f;
    const float  waveAmpPx   = scopeH * 0.44f;
    const float  waveDx      = plotW / static_cast<float>(cfg::kScopeSamples - 1);
    for (size_t i = 0; i < cfg::kScopeSamples; ++i) {
        const float v    = std::clamp(wetSamples[trigIdx + i], -1.1f, 1.1f);
        const float xPos = padX + (static_cast<float>(i) - subSampleFrac) * waveDx;
        wavePoints[i] = { std::clamp(xPos, padX, padX + plotW), waveCenterY - v * waveAmpPx };
    }
    DrawLine(static_cast<int>(padX), static_cast<int>(waveCenterY),
             static_cast<int>(padX + plotW), static_cast<int>(waveCenterY), Color{ 0x18, 0x28, 0x30, 0xFF });
    DrawLineStrip(wavePoints.data(), static_cast<int>(cfg::kScopeSamples), Fade(ui_col::kNeon, 0.90f));
    DrawText("WET SCOPE (TRIGGERED 0-CROSS)", static_cast<int>(padX) + 6,
             static_cast<int>(scopeTop) + 4, 10, Fade(ui_col::kNeon, 0.55f));

    // 2) Dual-Band FFT Spectrum Analyzer (main OLED area)
    const float bassZoneW = FreqToNormLogX(2000.0f) * plotW;
    DrawRectangle(static_cast<int>(padX), static_cast<int>(specTop),
                  static_cast<int>(bassZoneW), static_cast<int>(specMaxH),
                  Color{ 0x00, 0xFF, 0xC8, 0x07 });
    DrawRectangleLines(static_cast<int>(padX), static_cast<int>(specTop),
                       static_cast<int>(plotW), static_cast<int>(specMaxH), Color{ 0x1A, 0x24, 0x2C, 0xFF });

    for (int dbTick : { -15, -30, -45 }) {
        const float norm = (static_cast<float>(dbTick) - cfg::kMinDb) / (cfg::kMaxDb - cfg::kMinDb);
        const int   ty   = static_cast<int>(specBot - norm * specMaxH);
        DrawLine(static_cast<int>(padX), ty, static_cast<int>(padX + plotW), ty,
                 Color{ 0x16, 0x20, 0x26, 0xFF });
        DrawText(TextFormat("%ddB", dbTick), static_cast<int>(padX) + 4, ty + 2, 10, DARKGRAY);
    }

    struct FreqTick { float hz; const char* label; };
    constexpr FreqTick kTicks[] = {
        { 20.0f, "20" },   { 30.87f, "B0" }, { 41.20f, "E1" }, { 55.0f, "A1" },
        { 73.42f, "D2" },  { 98.0f, "G2" },  { 200.0f, "200" }, { 500.0f, "500" },
        { 1000.0f, "1k" }, { 2000.0f, "2k" }, { 5000.0f, "5k" }, { 10000.0f, "10k" },
    };
    for (const auto& tick : kTicks) {
        const int  tx     = static_cast<int>(std::round(padX + FreqToNormLogX(tick.hz) * plotW));
        const bool isNote = (tick.hz > 25.0f && tick.hz < 110.0f);
        DrawLine(tx, static_cast<int>(specTop), tx, static_cast<int>(specBot),
                 isNote ? Color{ 0x00, 0xFF, 0xC8, 0x22 } : Color{ 0x18, 0x20, 0x26, 0xFF });
        DrawText(tick.label, tx - 7, static_cast<int>(specBot) + 4, 11,
                 isNote ? ui_col::kNeon : GRAY);
    }
    DrawText(TextFormat("BASS SPECTRUM (20 Hz - 2 kHz, %.2f Hz low-band FFT)",
                        engine.LowBandSampleRate() / static_cast<float>(cfg::kFftSize)),
             static_cast<int>(padX) + 6, static_cast<int>(specTop) + 4, 10, Fade(ui_col::kNeon, 0.65f));
    DrawText("HARMONICS (2k - 10k)",
             static_cast<int>(padX + bassZoneW) + 6, static_cast<int>(specTop) + 4, 10, GRAY);

    const float slotW = plotW / static_cast<float>(cfg::kNumBars);
    const int   barW  = std::max(1, static_cast<int>(std::floor(slotW)) - 2);
    for (int b = 0; b < cfg::kNumBars; ++b) {
        const float normH = std::clamp(barHeights[b], 0.0f, 1.0f);
        const int   barH  = static_cast<int>(std::round(normH * specMaxH));
        if (barH <= 0) continue;

        const int bx = static_cast<int>(std::round(padX + b * slotW)) + 1;
        const int by = static_cast<int>(specBot) - barH;

        const float freqFrac = static_cast<float>(b) / (cfg::kNumBars - 1);
        const Color baseCol  = BlendColor(ui_col::kNeonLow, ui_col::kNeon, std::min(freqFrac * 1.4f, 1.0f));
        DrawRectangle(bx, by, barW, barH, BlendColor(baseCol, ui_col::kNeonHot, normH * 0.45f));
    }

    if (tuner.active) {
        const int  peakX  = static_cast<int>(std::round(padX + FreqToNormLogX(smoothedHz) * plotW));
        const bool inTune = std::fabs(smoothedCents) <= cfg::kInTuneCents;
        DrawLine(peakX, static_cast<int>(specTop), peakX, static_cast<int>(specBot),
                 Fade(inTune ? ui_col::kTuneGreen : ui_col::kTuneOrange, 0.70f));
    }

    // Toast Banner inside OLED if active
    if (bannerTimer > 0.0f && bannerText && bannerText[0] != '\0') {
        const int bw = MeasureText(bannerText, 14) + 24;
        const int bx = inX + (inW - bw) / 2;
        const int by = inY + 12;
        DrawRectangle(bx, by, bw, 24, bannerWarn ? ui_col::kTuneRed : Color{ 0x14, 0x34, 0x2E, 0xF2 });
        DrawRectangleLines(bx, by, bw, 24, bannerWarn ? ui_col::kTuneOrange : ui_col::kNeon);
        DrawText(bannerText, bx + 12, by + 5, 14, RAYWHITE);
    }

    // ---- B. Brushed Gold/Brass Amp Control Faceplate --------------------------------
    const int fpY = inY + oledH + 4;
    DrawRectangleGradientV(inX, fpY, inW, faceplateH, ui_col::kBrassHi, ui_col::kBrassMid);
    DrawRectangleLinesEx({ static_cast<float>(inX - 1), static_cast<float>(fpY),
                           static_cast<float>(inW + 2), static_cast<float>(faceplateH) },
                         2.0f, ui_col::kBrassDark);

    // Left Rocker Switches (POWER/MONITOR + OVERDRIVE)
    const int swY = fpY + (faceplateH - 42) / 2;
    const bool live = !engine.Muted();
    DrawText("MONITOR", inX + 18, swY - 13, 10, Color{ 0x1A, 0x12, 0x06, 0xFF });
    if (DrawButton(inX + 18, swY, 42, 42, live ? "ON" : "MUTE", 10,
                   RAYWHITE, live ? Color{ 0xD8, 0x22, 0x18, 0xFF } : Color{ 0x48, 0x14, 0x12, 0xFF },
                   Color{ 0x18, 0x12, 0x08, 0xFF }, live)) {
        engine.ToggleMute();
    }

    const bool odOn = engine.OverdriveEnabled();
    DrawText("DRIVE", inX + 72, swY - 13, 10, Color{ 0x1A, 0x12, 0x06, 0xFF });
    if (DrawButton(inX + 68, swY, 42, 42, odOn ? "OD ON" : "BYP", 10,
                   odOn ? ui_col::kBrassHi : GRAY,
                   Color{ 0x1C, 0x1A, 0x16, 0xFF }, Color{ 0x10, 0x0E, 0x08, 0xFF }, odOn)) {
        engine.ToggleOverdrive();
    }

    // 6 Rotary Hardware Knobs (DRIVE, BLEND, BASS, MIDDLE, TREBLE, TRIM)
    const int knobStartX = inX + 148;
    const int knobEndX   = inX + inW - 96;
    const int knobSpan   = std::max(240, knobEndX - knobStartX);
    const int knobStep   = knobSpan / 5;
    const int knobCy     = fpY + faceplateH / 2 - 1;
    const int knobRadius = std::clamp(faceplateH / 4, 18, 23);

    float newVal = 0.0f;
    bool  changed = false;

    // 1. DRIVE
    DrawRotaryKnob(0, knobStartX + 0 * knobStep, knobCy, knobRadius, "DRIVE",
                   TextFormat("%.1fx", engine.Drive()), engine.Drive(),
                   cfg::kDriveMin, cfg::kDriveMax, 2.0f, cfg::kDriveStep,
                   activeKnobId, newVal, changed);
    if (changed) engine.SetDrive(newVal);

    // 2. BLEND
    DrawRotaryKnob(1, knobStartX + 1 * knobStep, knobCy, knobRadius, "BLEND",
                   TextFormat("%d%%", static_cast<int>(std::round(engine.Blend() * 100.0f))),
                   engine.Blend(), cfg::kBlendMin, cfg::kBlendMax, 0.0f, cfg::kBlendStep,
                   activeKnobId, newVal, changed);
    if (changed) engine.SetBlend(newVal);

    // 3. BASS (80 Hz)
    DrawRotaryKnob(2, knobStartX + 2 * knobStep, knobCy, knobRadius, "BASS",
                   TextFormat("%+.1fdB", engine.BassDb()), engine.BassDb(),
                   cfg::kEqMinDb, cfg::kEqMaxDb, 0.0f, cfg::kEqStepDb,
                   activeKnobId, newVal, changed);
    if (changed) engine.SetBassDb(newVal);

    // 4. MIDDLE (650 Hz)
    DrawRotaryKnob(3, knobStartX + 3 * knobStep, knobCy, knobRadius, "MIDDLE",
                   TextFormat("%+.1fdB", engine.MidDb()), engine.MidDb(),
                   cfg::kEqMinDb, cfg::kEqMaxDb, 0.0f, cfg::kEqStepDb,
                   activeKnobId, newVal, changed);
    if (changed) engine.SetMidDb(newVal);

    // 5. TREBLE (3.2 kHz)
    DrawRotaryKnob(4, knobStartX + 4 * knobStep, knobCy, knobRadius, "TREBLE",
                   TextFormat("%+.1fdB", engine.TrebleDb()), engine.TrebleDb(),
                   cfg::kEqMinDb, cfg::kEqMaxDb, 0.0f, cfg::kEqStepDb,
                   activeKnobId, newVal, changed);
    if (changed) engine.SetTrebleDb(newVal);

    // 6. INPUT TRIM (dB domain -20..+40 dB)
    const float trimDb = 20.0f * std::log10(std::max(engine.Trim(), cfg::kTrimMin));
    DrawRotaryKnob(5, knobStartX + 5 * knobStep, knobCy, knobRadius, "PRE TRIM",
                   TextFormat("%+.1fdB", trimDb), trimDb,
                   -20.0f, 40.0f, 0.0f, cfg::kTrimStepDb,
                   activeKnobId, newVal, changed);
    if (changed) engine.SetTrim(DbToLin(newVal));

    // Right 1/4" Input Jack Graphic (clickable to cycle IN 1+2 / IN 1 / IN 2)
    const int jackX = inX + inW - 38;
    const int jackY = knobCy;
    DrawText("INPUT", jackX - 16, swY - 13, 10, Color{ 0x1A, 0x12, 0x06, 0xFF });
    DrawCircle(jackX, jackY, 14.0f, Color{ 0x28, 0x26, 0x22, 0xFF });
    DrawCircle(jackX, jackY, 10.0f, Color{ 0x88, 0x84, 0x78, 0xFF });
    DrawCircle(jackX, jackY, 5.0f,  Color{ 0x08, 0x08, 0x0A, 0xFF });
    // Instrument cable curving down
    DrawLineEx({ static_cast<float>(jackX), static_cast<float>(jackY + 4) },
               { static_cast<float>(jackX + 8), static_cast<float>(fpY + faceplateH) },
               5.0f, Color{ 0x12, 0x12, 0x16, 0xFF });
    const char* inCh = engine.Input() == InputSelect::In1 ? "IN 1"
                     : engine.Input() == InputSelect::In2 ? "IN 2" : "1+2";
    if (DrawButton(jackX - 20, knobCy + knobRadius + 4, 40, 14, inCh, 10,
                   ui_col::kPiping, Color{ 0x18, 0x14, 0x0E, 0xF0 }, ui_col::kBrassDark)) {
        engine.CycleInput();
    }
}

// -------------------------------------------------------------------------------------
//  3. Lower Signal Chain / Pedalboard Stage (AmpliTube-style routing + draggable pedals)
// -------------------------------------------------------------------------------------
static void DrawSignalChainStage(AudioEngine& engine, int x, int y, int w, int h,
                                 int& dragSlot, float& dragStartX, bool& dragMoved) {
    // Divider header strip (like AmpliTube's "Brit 8000" model bar)
    constexpr int kStripH = 28;
    DrawRectangle(x, y, w, kStripH, Color{ 0x1A, 0x1A, 0x1F, 0xFF });
    DrawLine(x, y, x + w, y, ui_col::kGrid);
    DrawLine(x, y + kStripH - 1, x + w, y + kStripH - 1, ui_col::kGrid);

    const int badgeW = 240;
    const int badgeX = x + (w - badgeW) / 2;
    DrawRectangle(badgeX, y + 3, badgeW, kStripH - 6, Color{ 0x11, 0x11, 0x15, 0xFF });
    DrawRectangleLines(badgeX, y + 3, badgeW, kStripH - 6, ui_col::kBrassMid);
    DrawCircle(badgeX + 13, y + kStripH / 2, 4.5f, ui_col::kBrassHi);
    DrawText(engine.PresetName(), badgeX + 26, y + 8, 12, LIGHTGRAY);

    // Oversampling & Reset Order buttons on the divider strip
    if (DrawButton(x + 12, y + 4, 118, kStripH - 8,
                   TextFormat("OD OS [X]: %dx (%dk)", engine.OverdriveOversample(),
                              static_cast<int>(engine.SampleRate() * engine.OverdriveOversample() / 1000.0f)),
                   10, ui_col::kBrassHi, ui_col::kPanelBg, ui_col::kBrassMid)) {
        engine.CycleOverdriveOversample();
    }
    if (engine.GetChainOrder() != kDefaultChainOrder) {
        if (DrawButton(x + 138, y + 4, 96, kStripH - 8, "RESET CHAIN", 10,
                       LIGHTGRAY, ui_col::kPanelBg, ui_col::kGrid)) {
            engine.ResetChainOrder();
        }
    }
    DrawText("DRAG PEDALS TO REORDER  |  CLICK PEDAL TO BYPASS",
             x + w - 295, y + 9, 10, GRAY);

    // Main Routing Graph Stage
    const int stageY = y + kStripH;
    const int stageH = h - kStripH;
    DrawRectangle(x, stageY, w, stageH, ui_col::kStageBg);

    const int busY = stageY + stageH / 2 + 4;

    // Left routing decorative icons (AmpliTube style)
    for (int i = 0; i < 3; ++i) {
        const int iy = stageY + 18 + i * 28;
        DrawRectangle(x + 12, iy, 24, 22, (i == 0) ? Color{ 0x26, 0x22, 0x18, 0xFF } : ui_col::kPanelBg);
        DrawRectangleLines(x + 12, iy, 24, 22, (i == 0) ? ui_col::kBrassHi : ui_col::kGrid);
        DrawLine(x + 16, iy + 11, x + 32, iy + 11, (i == 0) ? ui_col::kBrassHi : GRAY);
    }

    // Signal Cable Bus Line across the stage
    const int busStartX = x + 52;
    const int busEndX   = x + w - 24;
    DrawLineEx({ static_cast<float>(busStartX), static_cast<float>(busY - 2) },
               { static_cast<float>(busEndX),   static_cast<float>(busY - 2) },
               2.5f, ui_col::kCableActive);
    DrawLineEx({ static_cast<float>(busStartX), static_cast<float>(busY + 2) },
               { static_cast<float>(busEndX),   static_cast<float>(busY + 2) },
               1.5f, Fade(ui_col::kBrassHi, 0.45f));

    // Fixed Input HPF node (left) & Fixed Safety Limiter node (right)
    DrawRectangle(busStartX, busY - 18, 52, 36, ui_col::kPanelBg);
    DrawRectangleLines(busStartX, busY - 18, 52, 36, ui_col::kNeon);
    DrawText("HPF", busStartX + 15, busY - 11, 10, ui_col::kNeon);
    DrawText("10 Hz", busStartX + 12, busY + 2, 10, GRAY);

    const int limX = busEndX - 56;
    DrawRectangle(limX, busY - 18, 52, 36, ui_col::kPanelBg);
    DrawRectangleLines(limX, busY - 18, 52, 36, ui_col::kTuneOrange);
    DrawText("LIM", limX + 16, busY - 11, 10, ui_col::kTuneOrange);
    DrawText("tanh", limX + 14, busY + 2, 10, GRAY);

    // 5 Reorderable Pedal Stompboxes along the signal bus
    const int rackLeft  = busStartX + 70;
    const int rackRight = limX - 18;
    const int rackW     = std::max(320, rackRight - rackLeft);
    const int slotStep  = rackW / cfg::kNumDspSlots;
    const int pedalW    = std::clamp(slotStep - 18, 68, 108);
    const int pedalH    = std::clamp(stageH - 28, 86, 126);
    const int pedalY    = busY - pedalH / 2;

    const Vector2 mouse = GetMousePosition();
    int hoverSlot = -1;
    if (!gUiBlocked) {
        for (int s = 0; s < cfg::kNumDspSlots; ++s) {
            const int px = rackLeft + s * slotStep + (slotStep - pedalW) / 2;
            if (PointInRect(mouse, px, pedalY, pedalW, pedalH)) {
                hoverSlot = s;
            }
        }
    }
    if (gUiBlocked) {
        dragSlot  = -1;
        dragMoved = false;
    }

    if (hoverSlot >= 0 && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        dragSlot   = hoverSlot;
        dragStartX = mouse.x;
        dragMoved  = false;
    }
    if (dragSlot >= 0) {
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            if (std::fabs(mouse.x - dragStartX) > 6.0f) dragMoved = true;
            if (hoverSlot >= 0 && hoverSlot != dragSlot) {
                engine.MoveChainSlot(dragSlot, hoverSlot);
                dragSlot  = hoverSlot;
                dragMoved = true;
            }
        } else {
            // Simple click without dragging toggles the pedal's bypass state
            if (!dragMoved && hoverSlot == dragSlot) {
                const int clickedNode = engine.GetChainOrder()[dragSlot];
                if (clickedNode == kSlotGate)     engine.ToggleGate();
                else if (clickedNode == kSlotOd)  engine.ToggleOverdrive();
                else if (clickedNode == kSlotCab) engine.ToggleCab();
            }
            dragSlot  = -1;
            dragMoved = false;
        }
    }

    const auto order = engine.GetChainOrder();
    for (int s = 0; s < cfg::kNumDspSlots; ++s) {
        const int  nodeId   = order[s];
        const bool active   = engine.IsNodeActive(nodeId);
        const bool dragging = (dragSlot == s);
        const bool hovered  = (hoverSlot == s);
        const int  px       = rackLeft + s * slotStep + (slotStep - pedalW) / 2;
        const int  py       = dragging ? (pedalY - 5) : pedalY;

        // Distinct hardware stompbox palette per effect type
        Color bodyCol   = { 0x20, 0x22, 0x28, 0xFF };
        Color accentCol = ui_col::kNeon;
        const char* title = DspSlotName(nodeId);
        char sub1[32]{};
        char sub2[32]{};

        switch (nodeId) {
            case kSlotGate:
                bodyCol   = { 0x14, 0x2A, 0x22, 0xFF };
                accentCol = ui_col::kTuneGreen;
                title     = "NOISE GATE";
                std::snprintf(sub1, sizeof(sub1), "%s [G]", engine.GateEnabled() ? "ACTIVE" : "BYPASS");
                std::snprintf(sub2, sizeof(sub2), "-54 / -62 dB");
                break;
            case kSlotComp:
                bodyCol   = { 0x16, 0x24, 0x38, 0xFF };
                accentCol = ui_col::kNeonLow;
                title     = "OPTICAL COMP";
                std::snprintf(sub1, sizeof(sub1), "4:1  %.0f dB", engine.CompThresholdDb());
                std::snprintf(sub2, sizeof(sub2), "GR -%.1f dB", engine.CompGainReductionDb());
                break;
            case kSlotOd:
                bodyCol   = { 0x38, 0x20, 0x12, 0xFF };
                accentCol = ui_col::kTuneOrange;
                title     = "TUBE DRIVE";
                std::snprintf(sub1, sizeof(sub1), "%.1fx  %d%% [O]",
                              engine.Drive(), static_cast<int>(std::round(engine.Blend() * 100.0f)));
                std::snprintf(sub2, sizeof(sub2), "OS %dx (%.0fk)",
                              engine.OverdriveOversample(),
                              engine.SampleRate() * engine.OverdriveOversample() / 1000.0f);
                break;
            case kSlotEq:
                bodyCol   = { 0x1E, 0x20, 0x2C, 0xFF };
                accentCol = ui_col::kNeon;
                title     = "3-BAND EQ";
                std::snprintf(sub1, sizeof(sub1), "B:%+.0f M:%+.0f", engine.BassDb(), engine.MidDb());
                std::snprintf(sub2, sizeof(sub2), "T:%+.0f dB", engine.TrebleDb());
                break;
            case kSlotCab:
                bodyCol   = { 0x2A, 0x22, 0x16, 0xFF };
                accentCol = ui_col::kBrassHi;
                title     = "CAB SIM";
                std::snprintf(sub1, sizeof(sub1), "%s [C]", engine.CabEnabled() ? "4.5 kHz" : "BYPASS");
                std::snprintf(sub2, sizeof(sub2), "Butterworth");
                break;
        }

        if (!active) bodyCol = BlendColor(bodyCol, Color{ 0x12, 0x12, 0x15, 0xFF }, 0.65f);

        // Pedal shadow & chassis
        DrawRectangle(px + 2, py + 3, pedalW, pedalH, Color{ 0x04, 0x04, 0x06, 0xAA });
        DrawRectangle(px, py, pedalW, pedalH, bodyCol);
        DrawRectangleLinesEx({ static_cast<float>(px), static_cast<float>(py),
                               static_cast<float>(pedalW), static_cast<float>(pedalH) },
                             dragging ? 2.5f : 1.5f,
                             dragging ? ui_col::kBrassHi : (active || hovered ? accentCol : ui_col::kGrid));

        // Status LED at top center of stompbox
        DrawCircle(px + pedalW / 2, py + 9, 3.5f, active ? accentCol : Color{ 0x30, 0x30, 0x35, 0xFF });

        // Pedal title & telemetry
        const int tw = MeasureText(title, 10);
        DrawText(title, px + (pedalW - tw) / 2, py + 16, 10, active ? RAYWHITE : GRAY);

        DrawRectangle(px + 6, py + 30, pedalW - 12, pedalH - 54, Color{ 0x0E, 0x0E, 0x12, 0xCC });
        const int s1w = MeasureText(sub1, 10);
        const int s2w = MeasureText(sub2, 10);
        DrawText(sub1, px + (pedalW - s1w) / 2, py + 35, 10, active ? accentCol : DARKGRAY);
        DrawText(sub2, px + (pedalW - s2w) / 2, py + 49, 10, GRAY);

        // Footswitch plate at bottom of stompbox
        DrawRectangle(px + 8, py + pedalH - 20, pedalW - 16, 14, Color{ 0x14, 0x14, 0x18, 0xFF });
        DrawCircle(px + pedalW / 2, py + pedalH - 13, 4.5f, Color{ 0x90, 0x90, 0x98, 0xFF });
        DrawCircleLines(px + pedalW / 2, py + pedalH - 13, 4.5f, Color{ 0x20, 0x20, 0x24, 0xFF });
    }
}

// -------------------------------------------------------------------------------------
//  4. Right Sidebar (Chromatic Tuner + Preset Collection Browser + Audio Endpoints)
// -------------------------------------------------------------------------------------
static void DrawRightSidebar(AudioEngine& engine, TunerTracker& tunerTracker,
                             const TunerReading& tuner, float smoothedCents,
                             float smoothedHz, int x, int y, int w, int h,
                             bool& settingsModalOpen) {
    DrawRectangle(x, y, w, h, ui_col::kSidebarBg);
    DrawLine(x, y, x, y + h, ui_col::kGrid);

    const int pad   = 10;
    const int cardX = x + pad;
    const int cardW = w - 2 * pad;
    int       curY  = y + pad;

    // ---- Card 1: Precision Chromatic Tuner -----------------------------------------
    constexpr int kTunerH = 148;
    Color statusCol = DARKGRAY;
    if (tuner.active) {
        const float absCents = std::fabs(smoothedCents);
        if (absCents <= cfg::kInTuneCents) {
            statusCol = ui_col::kTuneGreen;
        } else {
            const float sev = std::clamp((absCents - cfg::kInTuneCents) / 20.0f, 0.0f, 1.0f);
            statusCol = BlendColor(ui_col::kTuneOrange, ui_col::kTuneRed, sev);
        }
    }

    DrawRectangle(cardX, curY, cardW, kTunerH, ui_col::kPanelBg);
    DrawRectangleLines(cardX, curY, cardW, kTunerH,
                       tuner.active ? Fade(statusCol, 0.85f) : ui_col::kGrid);
    DrawText("CHROMATIC TUNER (YIN+FFT)", cardX + 10, curY + 8, 11, ui_col::kBrassHi);

    const char* noteText = tuner.active ? TextFormat("%s%d", tuner.noteName, tuner.octave) : "--";
    constexpr int kNoteFont = 40;
    const int noteW = MeasureText(noteText, kNoteFont);
    DrawText(noteText, cardX + (cardW - noteW) / 2, curY + 26, kNoteFont,
             tuner.active ? statusCol : GRAY);

    if (tuner.active) {
        DrawText(TextFormat("%.1f Hz", smoothedHz), cardX + 12, curY + 34, 14, LIGHTGRAY);
        const bool inTune = std::fabs(smoothedCents) <= cfg::kInTuneCents;
        const char* ctTxt = inTune ? TextFormat("%+.1f ct OK", smoothedCents)
                                   : TextFormat("%+.1f ct", smoothedCents);
        DrawText(ctTxt, cardX + cardW - MeasureText(ctTxt, 14) - 12, curY + 34, 14, statusCol);
    } else {
        DrawText("30-1200 Hz", cardX + 12, curY + 36, 12, DARKGRAY);
        const char* idle = "PLAY A NOTE";
        DrawText(idle, cardX + cardW - MeasureText(idle, 12) - 12, curY + 36, 12, DARKGRAY);
    }

    // Needle gauge
    const int   gaugeW    = cardW - 36;
    const int   gaugeX    = cardX + 18;
    const int   gaugeY    = curY + 78;
    constexpr int kGaugeH = 14;
    const int   centerX   = gaugeX + gaugeW / 2;
    const float pxPerCent = gaugeW / 100.0f;

    DrawRectangle(gaugeX, gaugeY, gaugeW, kGaugeH, Color{ 0x0E, 0x0E, 0x12, 0xFF });
    const int inTuneHalfW = static_cast<int>(std::round(cfg::kInTuneCents * pxPerCent));
    DrawRectangle(centerX - inTuneHalfW, gaugeY, inTuneHalfW * 2, kGaugeH,
                  Fade(ui_col::kTuneGreen, tuner.active ? 0.28f : 0.10f));
    DrawRectangleLines(gaugeX, gaugeY, gaugeW, kGaugeH, ui_col::kGrid);

    for (int ct : { -50, -25, 0, 25, 50 }) {
        const int tx = centerX + static_cast<int>(std::round(ct * pxPerCent));
        DrawLine(tx, gaugeY - 3, tx, gaugeY + kGaugeH + 3, (ct == 0) ? RAYWHITE : GRAY);
    }
    if (tuner.active) {
        const float clamped = std::clamp(smoothedCents, -50.0f, 50.0f);
        const int   needleX = centerX + static_cast<int>(std::round(clamped * pxPerCent));
        const int   barLeft = std::min(centerX, needleX);
        const int   barW    = std::abs(needleX - centerX);
        if (barW > 0) DrawRectangle(barLeft, gaugeY + 3, barW, kGaugeH - 6, Fade(statusCol, 0.55f));
        DrawRectangle(needleX - 2, gaugeY - 4, 5, kGaugeH + 8, statusCol);
    }

    // Tuner gate buttons
    DrawText(TextFormat("Tuner Gate: %.0f dB", tunerTracker.GateDb()),
             cardX + 12, curY + 118, 12, GRAY);
    if (DrawButton(cardX + cardW - 68, curY + 114, 26, 22, "[-]", 11,
                   LIGHTGRAY, ui_col::kSidebarBg, ui_col::kGrid)) {
        tunerTracker.SetGateDb(tunerTracker.GateDb() - cfg::kTunerGateStepDb);
    }
    if (DrawButton(cardX + cardW - 38, curY + 114, 26, 22, "[+]", 11,
                   LIGHTGRAY, ui_col::kSidebarBg, ui_col::kGrid)) {
        tunerTracker.SetGateDb(tunerTracker.GateDb() + cfg::kTunerGateStepDb);
    }

    curY += kTunerH + 10;

    // ---- Card 2: Tone Preset Browser (AmpliTube Collection Style) -------------------
    constexpr int kPresetsH = 198;
    DrawRectangle(cardX, curY, cardW, kPresetsH, ui_col::kPanelBg);
    DrawRectangleLines(cardX, curY, cardW, kPresetsH, ui_col::kGrid);
    DrawText("RIG PRESETS [P]", cardX + 10, curY + 8, 11, ui_col::kBrassHi);

    for (int i = 0; i < static_cast<int>(kPresets.size()); ++i) {
        const bool selected = (engine.PresetIndex() == i);
        const int  py       = curY + 28 + i * 32;
        if (DrawButton(cardX + 8, py, cardW - 16, 28, kPresets[i].name, 12,
                       selected ? ui_col::kBrassHi : LIGHTGRAY,
                       Color{ 0x14, 0x14, 0x18, 0xFF },
                       selected ? ui_col::kBrassHi : ui_col::kGrid, selected)) {
            engine.ApplyPreset(i);
        }
    }

    const int jsonBtnY = curY + 28 + 4 * 32 + 4;
    const int halfW    = (cardW - 22) / 2;
    if (DrawButton(cardX + 8, jsonBtnY, halfW, 26, "EXPORT JSON [S]", 10,
                   RAYWHITE, Color{ 0x14, 0x24, 0x22, 0xFF }, ui_col::kNeon)) {
        engine.SaveRigPresetJson(cfg::kPresetJsonFile);
    }
    if (DrawButton(cardX + 14 + halfW, jsonBtnY, halfW, 26, "IMPORT JSON [L]", 10,
                   RAYWHITE, Color{ 0x14, 0x1E, 0x28, 0xFF }, ui_col::kNeonLow)) {
        engine.LoadRigPresetJson(cfg::kPresetJsonFile);
    }

    curY += kPresetsH + 10;

    // ---- Card 3: Audio Endpoints & Hardware Routing --------------------------------
    const int ioH = std::max(132, y + h - curY - pad);
    DrawRectangle(cardX, curY, cardW, ioH, ui_col::kPanelBg);
    DrawRectangleLines(cardX, curY, cardW, ioH, ui_col::kGrid);
    DrawText("AUDIO I/O ENDPOINTS", cardX + 10, curY + 8, 11, ui_col::kBrassHi);

    if (DrawButton(cardX + cardW - 96, curY + 5, 88, 18, "SETTINGS [F3]", 10,
                   ui_col::kBrassHi, Color{ 0x14, 0x14, 0x18, 0xFF }, ui_col::kBrassMid)) {
        settingsModalOpen = !settingsModalOpen;
    }

    if (DrawButton(cardX + 8, curY + 28, cardW - 16, 24,
                   TextFormat("IN [D]: %.28s", engine.CaptureName()), 11,
                   LIGHTGRAY, Color{ 0x14, 0x14, 0x18, 0xFF }, ui_col::kNeon)) {
        engine.CycleCaptureDevice();
    }
    if (DrawButton(cardX + 8, curY + 56, cardW - 16, 24,
                   TextFormat("OUT [F2]: %.26s", engine.PlaybackName()), 11,
                   LIGHTGRAY, Color{ 0x14, 0x14, 0x18, 0xFF }, ui_col::kNeonLow)) {
        engine.CyclePlaybackDevice();
    }

    const AudioStreamMetrics m = engine.StreamMetrics();
    DrawText(TextFormat("%s | %u smp | %.1f kHz | RTL: %.1f ms",
                        HostApiDisplayName(m.activeHostApi), m.bufferFrames,
                        m.sampleRate / 1000.0, m.roundTripLatencyMs),
             cardX + 10, curY + 86, 10, ui_col::kNeon);
    DrawText(TextFormat("In: %.1f ms + Out: %.1f ms  |  XRuns: %llu",
                        m.inputLatencyMs, m.outputLatencyMs,
                        static_cast<unsigned long long>(engine.XrunCount())),
             cardX + 10, curY + 102, 10, engine.XrunCount() > 0 ? ui_col::kTuneRed : GRAY);
}

// -------------------------------------------------------------------------------------
//  4b. Audio Settings Modal Overlay ([F3] or Top Telemetry Bar)
// -------------------------------------------------------------------------------------
static void DrawAudioSettingsModal(AudioEngine& engine, int screenW, int screenH, bool& open) {
    if (!open) return;

    DrawRectangle(0, 0, screenW, screenH, Fade(BLACK, 0.68f));

    const int mw = std::min(580, screenW - 40);
    const int mh = std::min(400, screenH - 40);
    const int mx = (screenW - mw) / 2;
    const int my = (screenH - mh) / 2;

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !PointInRect(GetMousePosition(), mx, my, mw, mh)) {
        open = false;
        return;
    }

    DrawRectangle(mx, my, mw, mh, ui_col::kTopBarBg);
    DrawRectangleLinesEx({ static_cast<float>(mx), static_cast<float>(my),
                           static_cast<float>(mw), static_cast<float>(mh) },
                         2.0f, ui_col::kBrassHi);

    DrawText("AUDIO I/O & DRIVER SETTINGS", mx + 16, my + 14, 15, ui_col::kBrassHi);
    if (DrawButton(mx + mw - 78, my + 10, 64, 24, "CLOSE [ESC]", 10,
                   LIGHTGRAY, ui_col::kPanelBg, ui_col::kGrid, false, true)) {
        open = false;
        return;
    }
    DrawLine(mx + 12, my + 42, mx + mw - 12, my + 42, ui_col::kGrid);

    const AudioStreamConfig& desired = engine.DesiredConfig();
    const AudioStreamMetrics m       = engine.StreamMetrics();
    const HostApiKind        curApi  = engine.ActiveHostApi();
    int cy = my + 54;

    // 1. Driver / Host API pills
    DrawText("DRIVER / HOST API", mx + 16, cy, 11, GRAY);
    cy += 18;
    const auto apis = engine.AvailableHostApis();
    int ax = mx + 16;
    if (DrawButton(ax, cy, 62, 26, "AUTO", 10,
                   desired.hostApi == HostApiKind::Auto ? ui_col::kBrassHi : LIGHTGRAY,
                   ui_col::kPanelBg,
                   desired.hostApi == HostApiKind::Auto ? ui_col::kBrassHi : ui_col::kGrid,
                   desired.hostApi == HostApiKind::Auto, true)) {
        engine.SetHostApi(HostApiKind::Auto);
    }
    ax += 68;
    for (HostApiKind api : apis) {
        const char* label = HostApiDisplayName(api);
        const int   bw    = std::max(68, MeasureText(label, 10) + 18);
        const bool  sel   = (desired.hostApi == api) || (desired.hostApi == HostApiKind::Auto && m.activeHostApi == api);
        if (DrawButton(ax, cy, bw, 26, label, 10,
                       sel ? ui_col::kNeon : LIGHTGRAY,
                       ui_col::kPanelBg, sel ? ui_col::kNeon : ui_col::kGrid, sel, true)) {
            engine.SetHostApi(api);
        }
        ax += bw + 6;
    }
    cy += 40;

    // Enumerate devices for the active API
    const auto devs = engine.EnumerateDevices(curApi);
    std::vector<AudioDeviceInfo> inDevs;
    std::vector<AudioDeviceInfo> outDevs;
    for (const auto& d : devs) {
        if (d.maxInputChannels > 0)  inDevs.push_back(d);
        if (d.maxOutputChannels > 0) outDevs.push_back(d);
    }

    auto cycleNamedDevice = [&](const std::vector<AudioDeviceInfo>& list,
                                const std::string& current, int delta) -> std::string {
        const int count = static_cast<int>(list.size()) + 1; // index 0 = System Default ("")
        int idx = 0;
        if (!current.empty()) {
            for (int i = 0; i < static_cast<int>(list.size()); ++i) {
                if (list[i].name == current) {
                    idx = i + 1;
                    break;
                }
            }
        }
        idx = ((idx + delta) % count + count) % count;
        return (idx == 0) ? std::string{} : list[idx - 1].name;
    };

    // 2. Input Device
    const bool isAsio = (curApi == HostApiKind::Asio);
    DrawText(isAsio ? "ASIO DRIVER (DUPLEX)" : "INPUT DEVICE (ADC)", mx + 16, cy, 11, GRAY);
    cy += 18;
    const std::string inLabel = desired.inputDeviceName.empty()
                              ? std::string("Default (") + m.inputDeviceName + ")"
                              : desired.inputDeviceName;
    if (DrawButton(mx + 16, cy, 28, 26, "<", 14, LIGHTGRAY, ui_col::kPanelBg, ui_col::kBrassHi, false, true)) {
        engine.SetInputDeviceByName(cycleNamedDevice(inDevs, desired.inputDeviceName, -1));
    }
    DrawRectangle(mx + 48, cy, mw - 128, 26, Color{ 0x10, 0x10, 0x14, 0xFF });
    DrawRectangleLines(mx + 48, cy, mw - 128, 26, ui_col::kNeon);
    DrawText(TextFormat("%.56s", inLabel.c_str()), mx + 56, cy + 7, 11, RAYWHITE);
    if (DrawButton(mx + mw - 74, cy, 28, 26, ">", 14, LIGHTGRAY, ui_col::kPanelBg, ui_col::kBrassHi, false, true)) {
        engine.SetInputDeviceByName(cycleNamedDevice(inDevs, desired.inputDeviceName, +1));
    }
    cy += 38;

    // 3. Output Device
    DrawText("OUTPUT DEVICE (DAC)", mx + 16, cy, 11, GRAY);
    cy += 18;
    const std::string outLabel = desired.outputDeviceName.empty()
                               ? std::string("Default (") + m.outputDeviceName + ")"
                               : desired.outputDeviceName;
    if (DrawButton(mx + 16, cy, 28, 26, "<", 14, LIGHTGRAY, ui_col::kPanelBg, ui_col::kBrassHi, false, true)) {
        engine.SetOutputDeviceByName(cycleNamedDevice(outDevs, desired.outputDeviceName, -1));
    }
    DrawRectangle(mx + 48, cy, mw - 128, 26, Color{ 0x10, 0x10, 0x14, 0xFF });
    DrawRectangleLines(mx + 48, cy, mw - 128, 26, ui_col::kNeonLow);
    DrawText(TextFormat("%.56s", outLabel.c_str()), mx + 56, cy + 7, 11, RAYWHITE);
    if (DrawButton(mx + mw - 74, cy, 28, 26, ">", 14, LIGHTGRAY, ui_col::kPanelBg, ui_col::kBrassHi, false, true)) {
        engine.SetOutputDeviceByName(cycleNamedDevice(outDevs, desired.outputDeviceName, +1));
    }
    cy += 40;

    // 4. Sample Rate (populated dynamically from device capabilities)
    DrawText("SAMPLE RATE (DYNAMIC NEGOTIATION)", mx + 16, cy, 11, GRAY);
    cy += 18;
    std::vector<double> availRates;
    for (const auto& d : outDevs) {
        if ((desired.outputDeviceName.empty() && d.isDefaultOutput) || d.name == desired.outputDeviceName) {
            availRates = d.supportedSampleRates;
            break;
        }
    }
    if (availRates.empty()) availRates = { 44100.0, 48000.0, 88200.0, 96000.0 };

    int sx = mx + 16;
    if (DrawButton(sx, cy, 90, 26, "AUTO (NATIVE)", 10,
                   desired.sampleRate <= 0.0 ? ui_col::kBrassHi : LIGHTGRAY,
                   ui_col::kPanelBg,
                   desired.sampleRate <= 0.0 ? ui_col::kBrassHi : ui_col::kGrid,
                   desired.sampleRate <= 0.0, true)) {
        engine.SetPreferredSampleRate(0.0);
    }
    sx += 96;
    for (double sr : availRates) {
        if (sx + 76 > mx + mw - 16) break;
        const bool sel = desired.sampleRate > 0.0 && std::fabs(desired.sampleRate - sr) < 1.0;
        const char* srTxt = TextFormat("%.1f kHz", sr / 1000.0);
        if (DrawButton(sx, cy, 72, 26, srTxt, 10,
                       sel ? ui_col::kNeon : LIGHTGRAY,
                       ui_col::kPanelBg, sel ? ui_col::kNeon : ui_col::kGrid, sel, true)) {
            engine.SetPreferredSampleRate(sr);
        }
        sx += 78;
    }
    cy += 40;

    // 5. Buffer Size selector
    DrawText("BUFFER SIZE (SAMPLES)", mx + 16, cy, 11, GRAY);
    cy += 18;
    int bx = mx + 16;
    for (uint32_t buf : { 32u, 64u, 128u, 256u, 512u, 1024u }) {
        const bool sel = (desired.bufferFrames == buf);
        if (DrawButton(bx, cy, 66, 26, TextFormat("%u smp", buf), 10,
                       sel ? ui_col::kNeonLow : LIGHTGRAY,
                       ui_col::kPanelBg, sel ? ui_col::kNeonLow : ui_col::kGrid, sel, true)) {
            engine.SetBufferFrames(buf);
        }
        bx += 72;
    }

    // 6. Live Hardware Telemetry Footer
    const int fy = my + mh - 42;
    DrawLine(mx + 12, fy - 6, mx + mw - 12, fy - 6, ui_col::kGrid);
    DrawText(TextFormat("Active: %s | %u smp | %.1f kHz | In: %.2f ms + Out: %.2f ms = RTL: %.2f ms",
                        HostApiDisplayName(m.activeHostApi), m.bufferFrames,
                        m.sampleRate / 1000.0, m.inputLatencyMs, m.outputLatencyMs, m.roundTripLatencyMs),
             mx + 16, fy + 6, 11, ui_col::kNeon);
    const uint64_t xr = engine.XrunCount();
    if (DrawButton(mx + mw - 124, fy + 2, 108, 22,
                   TextFormat("XRUNS: %llu (RST)", static_cast<unsigned long long>(xr)), 10,
                   xr > 0 ? RAYWHITE : GRAY,
                   xr > 0 ? ui_col::kTuneRed : ui_col::kPanelBg,
                   xr > 0 ? ui_col::kTuneRed : ui_col::kGrid, xr > 0, true)) {
        engine.ResetXrunCount();
    }
}

// -------------------------------------------------------------------------------------
//  5. Bottom Transport & Telemetry Bar (Input Meter | Comp GR & Gate | Output Meter)
// -------------------------------------------------------------------------------------
static void DrawSegmentedMeter(int x, int y, int w, int h, const char* label, float db,
                               bool clipOrLimit, const char* ledLabel) {
    DrawText(label, x, y - 14, 11, LIGHTGRAY);
    const char* valTxt = (db <= cfg::kMeterFloorDb + 0.05f) ? "-inf dB" : TextFormat("%.1f dB", db);
    DrawText(valTxt, x + w - MeasureText(valTxt, 11) - 52, y - 14, 11, GRAY);

    const int barW = w - 50;
    DrawRectangle(x, y, barW, h, Color{ 0x0C, 0x0C, 0x0F, 0xFF });

    auto dbToX = [&](float d) {
        const float t = (d - cfg::kMeterFloorDb) / (0.0f - cfg::kMeterFloorDb);
        return x + static_cast<int>(std::round(std::clamp(t, 0.0f, 1.0f) * barW));
    };

    struct Zone { float lo, hi; Color c; };
    const Zone zones[] = {
        { cfg::kMeterFloorDb, -12.0f, ui_col::kTuneGreen },
        { -12.0f, -3.0f,              ui_col::kTuneOrange },
        { -3.0f,   0.0f,              ui_col::kTuneRed }
    };
    for (const auto& z : zones) {
        if (db <= z.lo) break;
        const int x0 = dbToX(z.lo);
        const int x1 = dbToX(std::min(db, z.hi));
        if (x1 > x0) DrawRectangle(x0, y + 1, x1 - x0, h - 2, z.c);
    }
    for (float tick : { -48.0f, -36.0f, -24.0f, -12.0f, -6.0f, -3.0f }) {
        const int tx = dbToX(tick);
        DrawLine(tx, y, tx, y + h, ui_col::kTopBarBg);
    }
    DrawRectangleLines(x, y, barW, h, ui_col::kGrid);

    // Clip / Limit LED pill
    const int ledX = x + barW + 6;
    DrawRectangle(ledX, y - 1, 44, h + 2,
                  clipOrLimit ? ui_col::kTuneRed : Color{ 0x26, 0x12, 0x12, 0xFF });
    DrawRectangleLines(ledX, y - 1, 44, h + 2, ui_col::kGrid);
    const int lw = MeasureText(ledLabel, 10);
    DrawText(ledLabel, ledX + (44 - lw) / 2, y + (h - 10) / 2, 10,
             clipOrLimit ? RAYWHITE : DARKGRAY);
}

static void DrawBottomMeterBar(const AudioEngine& engine, int screenW, int screenH,
                               float inDb, float outDb, bool limitLed, bool adcClipLed) {
    constexpr int kBarH = 46;
    const int     y     = screenH - kBarH;

    DrawRectangle(0, y, screenW, kBarH, ui_col::kTopBarBg);
    DrawLine(0, y, screenW, y, ui_col::kGrid);

    const int meterW = std::clamp(screenW / 4, 240, 340);
    DrawSegmentedMeter(14, y + 22, meterW, 14, "INPUT (PRE-TRIM ADC)", inDb, adcClipLed, "CLIP");
    DrawSegmentedMeter(screenW - meterW - 14, y + 22, meterW, 14, "MASTER OUTPUT", outDb, limitLed, "LIMIT");

    // Center section: Compressor Gain Reduction + Gate LED
    const int centerW = 280;
    const int centerX = (screenW - centerW) / 2;
    const float grDb  = std::clamp(engine.CompGainReductionDb(), 0.0f, 18.0f);
    DrawText(TextFormat("COMP GR: -%.1f dB", grDb), centerX, y + 8, 11,
             grDb > 0.2f ? ui_col::kTuneOrange : GRAY);

    const int grBarW = 140;
    const int grFill = static_cast<int>(std::round((grDb / 18.0f) * grBarW));
    DrawRectangle(centerX, y + 22, grBarW, 14, Color{ 0x0C, 0x0C, 0x0F, 0xFF });
    if (grFill > 0) DrawRectangle(centerX + 1, y + 23, grFill, 12, ui_col::kTuneOrange);
    DrawRectangleLines(centerX, y + 22, grBarW, 14, ui_col::kGrid);

    const bool gateOn   = engine.GateEnabled();
    const bool gateOpen = engine.GateOpen();
    const int  gBoxX    = centerX + grBarW + 12;
    DrawRectangle(gBoxX, y + 21, 118, 16,
                  !gateOn ? Color{ 0x1A, 0x1A, 0x1E, 0xFF }
                          : (gateOpen ? Color{ 0x12, 0x38, 0x20, 0xFF } : Color{ 0x28, 0x16, 0x16, 0xFF }));
    DrawRectangleLines(gBoxX, y + 21, 118, 16, gateOn && gateOpen ? ui_col::kTuneGreen : ui_col::kGrid);
    const char* gateTxt = !gateOn ? "GATE: BYPASS [G]" : (gateOpen ? "GATE: OPEN [G]" : "GATE: CLOSED [G]");
    DrawText(gateTxt, gBoxX + 10, y + 24, 10, !gateOn ? GRAY : (gateOpen ? ui_col::kTuneGreen : LIGHTGRAY));
}

// -------------------------------------------------------------------------------------
//  main (UI thread)
// -------------------------------------------------------------------------------------
int main() {
    AppSettings settings{};
    LoadSettings(cfg::kConfigFile, settings);
    bool vsyncOn = settings.vsync;

    unsigned int winFlags = FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI;
    if (vsyncOn) winFlags |= FLAG_VSYNC_HINT;
    SetConfigFlags(winFlags);
    InitWindow(cfg::kWidth, cfg::kHeight, "SubHz - Studio Bass DSP Rig & Visualizer");
    SetExitKey(KEY_NULL);
    SetWindowMinSize(cfg::kMinWidth, cfg::kMinHeight);
    SetTargetFPS(vsyncOn ? 0 : cfg::kTargetFps);

    // ---- Audio engine ---------------------------------------------------------------
    auto engine = std::make_unique<AudioEngine>();
    engine->ImportSettings(settings);
    if (engine->Start()) {
        const AudioStreamMetrics m = engine->StreamMetrics();
        TraceLog(LOG_INFO, "SubHz: %s | in: %s | out: %s | %u smp @ %.0f Hz | RTL %.2f ms",
                 HostApiDisplayName(m.activeHostApi), m.inputDeviceName.c_str(),
                 m.outputDeviceName.c_str(), m.bufferFrames, m.sampleRate, m.roundTripLatencyMs);
    } else {
        TraceLog(LOG_WARNING, "SubHz: failed to open full-duplex audio stream");
    }

    // ---- Analysis buffers -----------------------------------------------------------
    std::vector<float> hannWindow(cfg::kFftSize);
    for (size_t i = 0; i < cfg::kFftSize; ++i) {
        hannWindow[i] = static_cast<float>(
            0.5 * (1.0 - std::cos(2.0 * cfg::kPi * static_cast<double>(i) /
                                  static_cast<double>(cfg::kFftSize - 1))));
    }

    std::vector<std::complex<float>> fftBuffer(cfg::kFftSize);
    std::vector<float>               dryMagnitudes(cfg::kHalfBins + 1, 0.0f);
    std::vector<float>               wetMagnitudes(cfg::kHalfBins + 1, 0.0f);
    std::vector<float>               lowWetMagnitudes(cfg::kHalfBins + 1, 0.0f);
    std::array<float, cfg::kNumBars> smoothedNormBars{};

    static std::array<float, cfg::kFftSize>        drySamples{};
    static std::array<float, cfg::kFftSize>        wetSamples{};
    static std::array<float, cfg::kFftSize>        lowWetSamples{};
    static std::array<Vector2, cfg::kScopeSamples> wavePoints{};

    TunerTracker tunerTracker{};
    tunerTracker.SetGateDb(settings.tunerGateDb);
    TunerReading lastTuner{};
    int   lastMidiNote  = -1;
    float smoothedCents = 0.0f;
    float smoothedHz    = 0.0f;

    float inMeterDb     = cfg::kMeterFloorDb;
    float outMeterDb    = cfg::kMeterFloorDb;
    float limitLedTime  = 0.0f;
    float adcClipTime   = 0.0f;

    char  bannerText[160]{};
    bool  bannerWarning = false;
    float bannerTimer   = 0.0f;

    int   activeKnobId      = -1;
    int   dragRackSlot      = -1;
    float dragStartX        = 0.0f;
    bool  dragMoved         = false;
    bool  settingsModalOpen = false;
    bool  shouldExit        = false;
    uint64_t prevXruns      = engine->XrunCount();
    float xrunFlashTimer    = 0.0f;

    struct BarBinSpec {
        bool   useLowBand;
        bool   subBin;
        size_t k0;
        size_t k1;
        float  frac;
    };
    std::array<BarBinSpec, cfg::kNumBars> barSpecs{};
    float cachedSpecRate = 0.0f;

    auto rebuildBarSpecs = [&](float fullRate, float lowRate) {
        cachedSpecRate        = fullRate;
        const float fullBinHz = fullRate / static_cast<float>(cfg::kFftSize);
        const float lowBinHz  = lowRate  / static_cast<float>(cfg::kFftSize);
        const float logMin    = std::log10(cfg::kMinFreq);
        const float logMax    = std::log10(cfg::kMaxFreq);

        for (int b = 0; b < cfg::kNumBars; ++b) {
            const float t0 = static_cast<float>(b) / cfg::kNumBars;
            const float t1 = static_cast<float>(b + 1) / cfg::kNumBars;
            const float f0 = std::pow(10.0f, logMin + t0 * (logMax - logMin));
            const float f1 = std::pow(10.0f, logMin + t1 * (logMax - logMin));
            const float fc = 0.5f * (f0 + f1);

            const bool  useLow = (f1 <= cfg::kLowBandCrossHz);
            const float bw     = useLow ? lowBinHz : fullBinHz;
            const float maxBin = std::min(static_cast<float>(cfg::kHalfBins), cfg::kMaxFreq / bw);
            const float bin0   = std::clamp(f0 / bw, 1.0f, maxBin);
            const float bin1   = std::clamp(f1 / bw, 1.0f, maxBin);

            if (bin1 - bin0 <= 1.0f) {
                const float  binCenter = std::clamp(fc / bw, 1.0f, maxBin);
                const size_t k0        = static_cast<size_t>(std::floor(binCenter));
                const size_t k1        = std::min(k0 + 1, cfg::kHalfBins);
                barSpecs[b] = { useLow, true, k0, k1, binCenter - static_cast<float>(k0) };
            } else {
                const size_t kStart = static_cast<size_t>(std::floor(bin0));
                const size_t kEnd   = std::min(static_cast<size_t>(std::ceil(bin1)), cfg::kHalfBins);
                barSpecs[b] = { useLow, false, kStart, kEnd, 0.0f };
            }
        }
    };
    rebuildBarSpecs(engine->SampleRate(), engine->LowBandSampleRate());

    size_t lastDryWrite    = 0;
    size_t lastWetWrite    = 0;
    size_t lastLowWetWrite = 0;

    // ---- Main loop ------------------------------------------------------------------
    while (!WindowShouldClose() && !shouldExit) {
        const float dt      = GetFrameTime();
        const int   screenW = std::max(GetScreenWidth(),  cfg::kMinWidth);
        const int   screenH = std::max(GetScreenHeight(), cfg::kMinHeight);
        if (engine->SampleRate() != cachedSpecRate) {
            rebuildBarSpecs(engine->SampleRate(), engine->LowBandSampleRate());
        }

        if (IsKeyPressed(KEY_F3)) {
            settingsModalOpen = !settingsModalOpen;
        }
        if (IsKeyPressed(KEY_ESCAPE)) {
            if (settingsModalOpen) settingsModalOpen = false;
            else                   shouldExit = true;
        }
        gUiBlocked = settingsModalOpen;

        // 1. Keyboard Controls (skip global hotkeys while Settings modal is open)
        if (!settingsModalOpen) {
        auto KeyStep = [](int k) { return IsKeyPressed(k) || IsKeyPressedRepeat(k); };
        const float step = std::pow(10.0f, cfg::kTrimStepDb / 20.0f);
        if (KeyStep(KEY_UP))           engine->SetTrim(engine->Trim() * step);
        if (KeyStep(KEY_DOWN))         engine->SetTrim(engine->Trim() / step);
        if (IsKeyPressed(KEY_R))       engine->SetTrim(1.0f);
        if (IsKeyPressed(KEY_G))       engine->ToggleGate();
        if (IsKeyPressed(KEY_C))       engine->ToggleCab();
        if (IsKeyPressed(KEY_I))       engine->CycleInput();
        if (IsKeyPressed(KEY_SPACE))   engine->ToggleMute();
        if (IsKeyPressed(KEY_E))       engine->ToggleDriverMode();
        if (IsKeyPressed(KEY_D))       engine->CycleCaptureDevice();
        if (IsKeyPressed(KEY_F2))      engine->CyclePlaybackDevice();
        if (IsKeyPressed(KEY_P))       engine->CyclePreset();
        if (IsKeyPressed(KEY_O))       engine->ToggleOverdrive();
        if (IsKeyPressed(KEY_X))       engine->CycleOverdriveOversample();
        if (IsKeyPressed(KEY_S))       engine->SaveRigPresetJson(cfg::kPresetJsonFile);
        if (IsKeyPressed(KEY_L))       engine->LoadRigPresetJson(cfg::kPresetJsonFile);
        if (KeyStep(KEY_ONE))          engine->SetDrive(engine->Drive() - cfg::kDriveStep);
        if (KeyStep(KEY_TWO))          engine->SetDrive(engine->Drive() + cfg::kDriveStep);
        if (KeyStep(KEY_THREE))        engine->SetBlend(engine->Blend() - cfg::kBlendStep);
        if (KeyStep(KEY_FOUR))         engine->SetBlend(engine->Blend() + cfg::kBlendStep);
        if (KeyStep(KEY_FIVE))         engine->SetBassDb(engine->BassDb() - cfg::kEqStepDb);
        if (KeyStep(KEY_SIX))          engine->SetBassDb(engine->BassDb() + cfg::kEqStepDb);
        if (KeyStep(KEY_SEVEN))        engine->SetMidDb(engine->MidDb() - cfg::kEqStepDb);
        if (KeyStep(KEY_EIGHT))        engine->SetMidDb(engine->MidDb() + cfg::kEqStepDb);
        if (KeyStep(KEY_NINE))         engine->SetTrebleDb(engine->TrebleDb() - cfg::kEqStepDb);
        if (KeyStep(KEY_ZERO))         engine->SetTrebleDb(engine->TrebleDb() + cfg::kEqStepDb);
        if (KeyStep(KEY_LEFT_BRACKET)) {
            tunerTracker.SetGateDb(tunerTracker.GateDb() - cfg::kTunerGateStepDb);
        }
        if (KeyStep(KEY_RIGHT_BRACKET)) {
            tunerTracker.SetGateDb(tunerTracker.GateDb() + cfg::kTunerGateStepDb);
        }
        if (IsKeyPressed(KEY_V)) {
            vsyncOn = !vsyncOn;
            if (vsyncOn) {
                SetWindowState(FLAG_VSYNC_HINT);
                SetTargetFPS(0);
            } else {
                ClearWindowState(FLAG_VSYNC_HINT);
                SetTargetFPS(cfg::kTargetFps);
            }
        }
        }

        // Poll engine status notices
        bool noticeWarn = false;
        if (engine->ConsumeNotice(bannerText, sizeof(bannerText), noticeWarn)) {
            bannerWarning = noticeWarn;
            bannerTimer   = noticeWarn ? 4.0f : 2.5f;
        } else if (bannerTimer > 0.0f) {
            bannerTimer = std::max(0.0f, bannerTimer - dt);
        }

        // 2. Telemetry
        UpdatePeakMeter(inMeterDb,  engine->ConsumeInputPeak(),  dt);
        UpdatePeakMeter(outMeterDb, engine->ConsumeOutputPeak(), dt);
        limitLedTime = engine->ConsumeLimitEvent()   ? cfg::kLimitLedHoldSec
                                                     : std::max(0.0f, limitLedTime - dt);
        adcClipTime  = engine->ConsumeAdcClipEvent() ? cfg::kLimitLedHoldSec
                                                     : std::max(0.0f, adcClipTime - dt);
        const uint64_t curXruns = engine->XrunCount();
        if (curXruns > prevXruns) {
            xrunFlashTimer = 1.5f;
        } else {
            xrunFlashTimer = std::max(0.0f, xrunFlashTimer - dt);
        }
        prevXruns = curXruns;

        // 3. DRY tap -> tuner
        const float binWidthHz = engine->SampleRate() / static_cast<float>(cfg::kFftSize);
        TunerReading tuner     = lastTuner;
        const size_t curDryWrite = engine->DryTap().TotalWritten();
        if (curDryWrite != lastDryWrite && engine->DryTap().Snapshot(drySamples)) {
            lastDryWrite = curDryWrite;
            ComputeMagnitudes(drySamples, hannWindow, fftBuffer, dryMagnitudes);
            tuner = tunerTracker.Update(drySamples, dryMagnitudes, binWidthHz);
        }
        lastTuner = tuner;
        if (tuner.active) {
            if (tuner.midiNote != lastMidiNote) {
                smoothedCents = tuner.cents;
                smoothedHz    = tuner.frequencyHz;
                lastMidiNote  = tuner.midiNote;
            } else {
                smoothedCents = TimeConstantLerp(smoothedCents, tuner.cents, cfg::kTunerSmoothRate, dt);
                smoothedHz    = TimeConstantLerp(smoothedHz, tuner.frequencyHz, cfg::kTunerSmoothRate, dt);
            }
        } else {
            lastMidiNote = -1;
        }

        // 4. WET tap -> triggered scope + dual-resolution spectrum
        const size_t curWetWrite = engine->WetTap().TotalWritten();
        if (curWetWrite != lastWetWrite) {
            lastWetWrite = curWetWrite;
            engine->WetTap().Snapshot(wetSamples);
            ComputeMagnitudes(wetSamples, hannWindow, fftBuffer, wetMagnitudes);
        }
        const size_t curLowWetWrite = engine->LowWetTap().TotalWritten();
        if (curLowWetWrite != lastLowWetWrite) {
            lastLowWetWrite = curLowWetWrite;
            engine->LowWetTap().Snapshot(lowWetSamples);
            ComputeMagnitudes(lowWetSamples, hannWindow, fftBuffer, lowWetMagnitudes);
        }

        const bool hasLowBandHistory = (curLowWetWrite >= cfg::kFftSize / 4);
        for (int b = 0; b < cfg::kNumBars; ++b) {
            const BarBinSpec& spec = barSpecs[b];
            const auto& mags = (spec.useLowBand && hasLowBandHistory) ? lowWetMagnitudes : wetMagnitudes;
            float bandMag = 0.0f;
            if (spec.subBin) {
                bandMag = Lerp(mags[spec.k0], mags[spec.k1], spec.frac);
            } else {
                for (size_t k = spec.k0; k <= spec.k1; ++k) {
                    bandMag = std::max(bandMag, mags[k]);
                }
            }
            const float db   = 20.0f * std::log10(std::max(bandMag, 1e-9f));
            const float norm = std::clamp((db - cfg::kMinDb) / (cfg::kMaxDb - cfg::kMinDb), 0.0f, 1.0f);
            smoothedNormBars[b] = TimeConstantLerp(smoothedNormBars[b], norm, cfg::kSpectrumSmoothRate, dt);
        }

        // ---- Layout Geometry (AmpliTube-inspired 4-zone studio workspace) -----------
        constexpr int kTopBarH = 38;
        constexpr int kBotBarH = 46;
        const int     sideW    = std::clamp(static_cast<int>(screenW * 0.24f), 276, 330);
        const int     stageW   = screenW - sideW;
        const int     bodyY    = kTopBarH;
        const int     bodyH    = screenH - kTopBarH - kBotBarH;
        const int     ampH     = std::clamp(static_cast<int>(bodyH * 0.64f), 260, bodyH - 150);
        const int     chainY   = bodyY + ampH;
        const int     chainH   = bodyH - ampH;

        // ---- Draw -------------------------------------------------------------------
        BeginDrawing();
        ClearBackground(ui_col::kBackground);

        DrawAmpVisualizerCabinet(*engine, 8, bodyY + 6, stageW - 16, ampH - 8,
                                 wetSamples, smoothedNormBars, tuner, smoothedHz, smoothedCents,
                                 wavePoints, activeKnobId, bannerText, bannerWarning, bannerTimer);

        DrawSignalChainStage(*engine, 0, chainY, stageW, chainH,
                             dragRackSlot, dragStartX, dragMoved);

        DrawRightSidebar(*engine, tunerTracker, tuner, smoothedCents, smoothedHz,
                         stageW, bodyY, sideW, bodyH, settingsModalOpen);

        DrawTopToolbar(*engine, screenW, vsyncOn, settingsModalOpen, xrunFlashTimer);
        DrawBottomMeterBar(*engine, screenW, screenH, inMeterDb, outMeterDb,
                           limitLedTime > 0.0f, adcClipTime > 0.0f);
        DrawAudioSettingsModal(*engine, screenW, screenH, settingsModalOpen);

        EndDrawing();
    }

    // ---- Persist settings & Shutdown ------------------------------------------------
    engine->ExportSettings(settings);
    settings.tunerGateDb = tunerTracker.GateDb();
    settings.vsync       = vsyncOn;
    SaveSettings(cfg::kConfigFile, settings);

    engine->Stop();
    engine.reset();
    CloseWindow();
    return 0;
}
