#include "ui/hud.hpp"

#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_sdl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <stdexcept>

namespace {

constexpr float kFontSize   = 18.0f; // [px] body text
constexpr float kSpeedScale = 2.6f;  // the speed is this many times bigger
constexpr float kBarWidth   = 240.0f;
constexpr float kMargin     = 12.0f; // [px] panel distance from the window corner

constexpr ImVec4 kDimText{0.70f, 0.72f, 0.75f, 1.0f};
constexpr ImVec4 kWarnText{1.00f, 0.45f, 0.35f, 1.0f};
constexpr ImU32 kSteerColor   = IM_COL32(239, 138, 36, 255); // the car's orange
constexpr ImU32 kRequestColor = IM_COL32(255, 255, 255, 255);
constexpr ImU32 kCentreColor  = IM_COL32(150, 150, 150, 255);
constexpr ImVec4 kThrottleColor{0.30f, 0.75f, 0.35f, 1.0f};
constexpr ImVec4 kBrakeColor{0.90f, 0.30f, 0.25f, 1.0f};
constexpr ImVec4 kCanColor{0.40f, 0.75f, 1.00f, 1.0f};

double degrees(double radians)
{
    return radians * 180.0 / std::numbers::pi;
}

constexpr float kLabelWidth = 80.0f; // [px] label column before the pedal bars

// "12.3° left" / "4.0° right" / "0.0°" (positive angles are to the left).
// \xC2\xB0 is "°" in UTF-8.
void formatSteer(char (&out)[32], double angle)
{
    const double deg = degrees(angle);
    if (std::abs(deg) < 0.05) {
        std::snprintf(out, sizeof out, "0.0\xC2\xB0");
    } else {
        std::snprintf(out, sizeof out, "%.1f\xC2\xB0 %s", std::abs(deg),
                      deg > 0 ? "left" : "right");
    }
}

// A horizontal bar centred on "straight ahead": the orange fill is the actual
// wheel angle, the white tick the requested one. Left steering fills to the
// left, like the wheels on screen when the car points up.
void steeringBar(double actual, double requested, double fullLock)
{
    const ImVec2 size{kBarWidth, ImGui::GetFrameHeight() * 0.8f};
    const ImVec2 min = ImGui::GetCursorScreenPos();
    const ImVec2 max{min.x + size.x, min.y + size.y};
    ImGui::Dummy(size); // reserve the space in the layout; we draw it ourselves

    const float mid = 0.5f * (min.x + max.x);
    auto xOf        = [&](double angle) {
        const auto fraction = static_cast<float>(std::clamp(angle / fullLock, -1.0, 1.0));
        return mid - fraction * 0.5f * size.x;
    };

    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(min, max, ImGui::GetColorU32(ImGuiCol_FrameBg));
    const float actualX = xOf(actual);
    draw->AddRectFilled({std::min(mid, actualX), min.y}, {std::max(mid, actualX), max.y},
                        kSteerColor);
    draw->AddLine({mid, min.y}, {mid, max.y}, kCentreColor);
    const float requestX = xOf(requested);
    draw->AddLine({requestX, min.y - 2.0f}, {requestX, max.y + 2.0f}, kRequestColor, 2.0f);
}

void pedalBar(const char* label, double value, const ImVec4& color)
{
    ImGui::AlignTextToFramePadding(); // centre the label on the bar's height
    ImGui::TextUnformatted(label);
    ImGui::SameLine(kLabelWidth);
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, color);
    char overlay[16];
    std::snprintf(overlay, sizeof overlay, "%.0f%%", value * 100.0);
    ImGui::ProgressBar(static_cast<float>(value), {kBarWidth - kLabelWidth + 8.0f, 0.0f}, overlay);
    ImGui::PopStyleColor();
}

void trackSection(const HudData& d)
{
    const double offset = d.onTrack.lateralOffset;
    const char* where   = std::abs(offset) > 0.5 * d.trackWidth ? "off the road"
                          : offset < 0.0                        ? "right lane"
                                                                : "left lane";
    ImGui::Text("Offset  %+.2f m", offset);
    ImGui::SameLine();
    ImGui::TextColored(std::abs(offset) > 0.5 * d.trackWidth ? kWarnText : kDimText, "(%s)", where);

    char heading[32];
    formatSteer(heading, d.headingError); // same "x.x° left/right" wording
    ImGui::Text("Heading %s", heading);
    ImGui::SameLine();
    ImGui::TextColored(kDimText, "vs road");

    ImGui::Text("Lap     %.0f / %.0f m", d.onTrack.distance, d.trackLength);
    ImGui::ProgressBar(static_cast<float>(d.onTrack.distance / d.trackLength),
                       {kBarWidth, ImGui::GetFrameHeight() * 0.4f}, "");
}

// "KEYBOARD" or "CAN" as a coloured tag, with the key that switches.
void modeLine(const HudBus& bus)
{
    const ImVec4 color = bus.canMode ? kCanColor : kDimText;
    ImGui::TextColored(color, "%s", bus.canMode ? "CAN" : "KEYBOARD");
    ImGui::SameLine();
    ImGui::TextColored(kDimText, "drives   [C] switch");
}

// One command frame: how old it is, or why it isn't used.
void commandLine(const char* name, FrameState state, double age, bool ok)
{
    ImGui::TextUnformatted(name);
    ImGui::SameLine(kLabelWidth + 24.0f);
    switch (state) {
    case FrameState::NeverSeen:
        ImGui::TextColored(kDimText, "none yet");
        break;
    case FrameState::Invalid:
        ImGui::TextColored(kWarnText, "invalid");
        break;
    case FrameState::Valid:
        if (ok) {
            ImGui::Text("%.0f ms ago", age * 1000.0);
        } else {
            ImGui::TextColored(kWarnText, "timeout (%.1f s)", age);
        }
        break;
    }
}

void busSection(const HudBus& bus)
{
    if (bus.connected) {
        ImGui::Text("%s", bus.interface.c_str());
        ImGui::SameLine();
        ImGui::TextColored(kDimText, "tx %.0f/s  rx %.0f/s", bus.txPerSecond, bus.rxPerSecond);
    } else {
        ImGui::TextColored(kWarnText, "%s",
                           bus.error.empty() ? "CAN not connected" : bus.error.c_str());
        ImGui::TextColored(kDimText, "retrying; run scripts/vcan-up.sh");
    }

    commandLine("STEER_CMD", bus.commands.steer.state, bus.commands.steer.age, bus.steerOk);
    commandLine("DRIVE_CMD", bus.commands.drive.state, bus.commands.drive.age, bus.driveOk);

    // Only in CAN mode do the commands drive the car, so only then is a bad one an alarm.
    if (bus.canMode && !(bus.steerOk && bus.driveOk)) {
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.2f);
        ImGui::TextColored(kWarnText, "CAN TIMEOUT");
        ImGui::PopFont();
        ImGui::TextColored(kWarnText, "%s",
                           !bus.driveOk && !bus.steerOk ? "braking, steering held"
                           : !bus.driveOk               ? "braking"
                                                        : "steering held");
    }
}

} // namespace

Hud::Context::Context()
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io    = ImGui::GetIO();
    io.IniFilename = nullptr; // don't write imgui.ini: nothing here needs saving
    io.ConfigFlags |= ImGuiConfigFlags_NoMouseCursorChange;
}

Hud::Context::~Context()
{
    ImGui::DestroyContext();
}

Hud::PlatformBackend::PlatformBackend(SDL_Window* window, SDL_GLContext context)
{
    if (!ImGui_ImplSDL3_InitForOpenGL(window, context)) {
        throw std::runtime_error("ImGui: SDL3 backend failed to initialise");
    }
}

Hud::PlatformBackend::~PlatformBackend()
{
    ImGui_ImplSDL3_Shutdown();
}

Hud::RendererBackend::RendererBackend()
{
    if (!ImGui_ImplOpenGL3_Init("#version 450")) {
        throw std::runtime_error("ImGui: OpenGL 3 backend failed to initialise");
    }
}

Hud::RendererBackend::~RendererBackend()
{
    ImGui_ImplOpenGL3_Shutdown();
}

Hud::Hud(SDL_Window* window, SDL_GLContext context) : platform_(window, context)
{
    ImGuiStyle& style    = ImGui::GetStyle();
    style.FontSizeBase   = kFontSize;
    style.WindowRounding = 6.0f;
    style.FrameRounding  = 3.0f;

    // Roboto from ImGui's own repo (path set by CMake); ImGui's built-in
    // pixel font is the fallback, e.g. if the build folder has moved.
    if (std::filesystem::exists(HUD_FONT_PATH)) {
        ImGui::GetIO().Fonts->AddFontFromFileTTF(HUD_FONT_PATH, kFontSize);
    }
}

void Hud::processEvent(const SDL_Event& event)
{
    ImGui_ImplSDL3_ProcessEvent(&event);
}

void Hud::draw(const HudData& d)
{
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();

    // One borderless, click-through panel pinned to the top-left corner.
    constexpr ImGuiWindowFlags kFlags =
        ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoNav |
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoFocusOnAppearing;
    ImGui::SetNextWindowPos({kMargin, kMargin});
    ImGui::SetNextWindowBgAlpha(0.65f);
    ImGui::Begin("HUD", nullptr, kFlags);

    modeLine(d.bus);
    ImGui::Separator();

    // Speed: big number, km/h for the driver; m/s (the sim's unit) beside it.
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * kSpeedScale);
    ImGui::Text("%3.0f", d.car.speed * 3.6);
    ImGui::PopFont();
    ImGui::SameLine();
    ImGui::BeginGroup();
    ImGui::Dummy({0.0f, ImGui::GetFontSize() * 0.6f}); // line the units up with the digits
    ImGui::Text("km/h");
    ImGui::TextColored(kDimText, "%.1f m/s", d.car.speed);
    ImGui::EndGroup();

    ImGui::Separator();
    char actual[32];
    char requested[32];
    formatSteer(actual, d.car.steerAngle);
    formatSteer(requested, d.command.steerAngle);
    ImGui::Text("Steering  %s", actual);
    ImGui::TextColored(kDimText, "requested %s", requested);
    steeringBar(d.car.steerAngle, d.command.steerAngle, d.maxSteerAngle);

    ImGui::Separator();
    pedalBar("Throttle", d.command.throttle, kThrottleColor);
    pedalBar("Brake", d.command.brake, kBrakeColor);

    ImGui::Separator();
    trackSection(d);

    ImGui::Separator();
    busSection(d.bus);

    ImGui::End();
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}
