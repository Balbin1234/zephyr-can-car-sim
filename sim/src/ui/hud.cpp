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
#include <vector>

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
constexpr ImU32 kSetpointColor = IM_COL32(255, 255, 255, 230);
constexpr ImU32 kGridColor     = IM_COL32(255, 255, 255, 40);

constexpr float kPlotWidth       = 520.0f; // [px]
constexpr float kSpeedPlotHeight = 110.0f;
constexpr float kPedalPlotHeight = 50.0f;
constexpr float kLanePlotHeight  = 80.0f;
constexpr float kSteerPlotHeight = 80.0f;
constexpr ImU32 kRoadColor       = IM_COL32(150, 150, 150, 255);
constexpr float kAxisWidth       = 34.0f; // [px] room for the y labels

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

    // How well the right lane is kept: past laneMargin a wheel is on the line.
    const LapTracker::Stats& laps = d.laps;
    ImGui::Text("Lane    %+.2f m", laps.laneError);
    ImGui::SameLine();
    ImGui::TextColored(std::abs(laps.laneError) > d.laneMargin ? kWarnText : kDimText,
                       "from its centre");

    if (laps.lap == 0) {
        ImGui::Text("Lap     -");
        ImGui::SameLine();
        ImGui::TextColored(kDimText, "starts at the line");
    } else {
        ImGui::Text("Lap %-3u %5.1f s", laps.lap, laps.lapTime);
        ImGui::SameLine();
        ImGui::TextColored(laps.maxLaneError > d.laneMargin ? kWarnText : kDimText, "worst %.2f m",
                           laps.maxLaneError);
    }
    if (laps.last) {
        ImGui::TextColored(kDimText, "last    %5.1f s, worst %.2f m, rms %.2f m", laps.last->time,
                           laps.last->maxLaneError, laps.last->rmsLaneError);
    }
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

// The set speed: ours (+/- keys) or the one another node sends.
void cruiseSection(const HudCruise& c)
{
    ImGui::TextUnformatted("Set");
    ImGui::SameLine(kLabelWidth * 0.6f);
    if (c.setpoint) {
        ImGui::Text("%3.0f km/h", *c.setpoint * 3.6);
        ImGui::SameLine();
        ImGui::TextColored(kDimText, "%.1f m/s", *c.setpoint);
    } else {
        ImGui::TextColored(kDimText, "--");
    }

    if (c.hmi) {
        ImGui::TextColored(kDimText, "[+/-] change, [0] zero");
        // CRUISE_SET must have one sender; a second one would fight ours.
        if (c.bus.state != FrameState::NeverSeen && c.bus.age < 1.0) {
            ImGui::TextColored(kWarnText, "another node sends CRUISE_SET too");
        }
        return;
    }
    switch (c.bus.state) {
    case FrameState::NeverSeen:
        ImGui::TextColored(kDimText, "--no-hmi: no CRUISE_SET yet");
        break;
    case FrameState::Invalid:
        ImGui::TextColored(kWarnText, "CRUISE_SET invalid");
        break;
    case FrameState::Valid:
        if (c.setpoint) {
            ImGui::TextColored(kCanColor, "from the bus, %.0f ms ago", c.bus.age * 1000.0);
        } else {
            ImGui::TextColored(kWarnText, "CRUISE_SET stale (%.1f s)", c.bus.age);
        }
        break;
    }
}

// A y-axis step that gives 3 to 6 grid lines between 0 and top.
double niceStep(double top)
{
    for (double step : {5.0, 10.0, 20.0, 25.0, 50.0}) {
        if (top / step <= 6.0) {
            return step;
        }
    }
    return 100.0;
}

// One pane of a plot: a canvas with a y axis from yMin to yMax, labelled
// every yStep, and vertical lines every 5 s. line() draws one series on it.
struct Pane {
    ImVec2 min, max; // the plotting area, right of the labels
    double tStart, tEnd, yMin, yMax;

    ImVec2 at(double t, double y) const
    {
        const auto fx = static_cast<float>((t - tStart) / (tEnd - tStart));
        const auto fy = static_cast<float>(std::clamp((y - yMin) / (yMax - yMin), 0.0, 1.0));
        return {min.x + fx * (max.x - min.x), max.y - fy * (max.y - min.y)};
    }

    // A horizontal reference line at y, e.g. a limit.
    void level(double y, ImU32 color) const
    {
        const float py = at(tStart, y).y;
        ImGui::GetWindowDrawList()->AddLine({min.x, py}, {max.x, py}, color, 1.5f);
    }
};

// labelScale converts the data's unit to the label's (e.g. m/s -> km/h).
Pane beginPane(float height, double tStart, double tEnd, double yMin, double yMax, double yStep,
               const char* unit, double labelScale)
{
    // Half a line of room above and below, so the top and bottom labels fit.
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float pad     = 0.5f * ImGui::GetFontSize();
    ImGui::Dummy({kPlotWidth, height + 2.0f * pad});
    const Pane pane{{origin.x + kAxisWidth, origin.y + pad},
                    {origin.x + kPlotWidth, origin.y + pad + height},
                    tStart,
                    tEnd,
                    yMin,
                    yMax};

    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(pane.min, pane.max, ImGui::GetColorU32(ImGuiCol_FrameBg));
    char label[16];
    const char* format = yStep * labelScale < 0.999 ? "%.1f" : "%.0f";
    for (double y = yMin; y <= yMax + 1e-9; y += yStep) {
        const ImVec2 p = pane.at(tStart, y);
        draw->AddLine({pane.min.x, p.y}, {pane.max.x, p.y}, kGridColor);
        // +0.0: "-0" would otherwise show up for a rounding error below zero.
        std::snprintf(label, sizeof label, format, std::abs(y) < 1e-9 ? 0.0 : y * labelScale);
        const float w = ImGui::CalcTextSize(label).x;
        draw->AddText({pane.min.x - w - 4.0f, p.y - pad}, ImGui::GetColorU32(kDimText), label);
    }
    draw->AddText({pane.min.x + 4.0f, pane.min.y + 2.0f}, ImGui::GetColorU32(kDimText), unit);
    // Every 5 s, counted back from now so the lines scroll with the data.
    for (double t = tEnd; t >= tStart; t -= 5.0) {
        const float x = pane.at(t, 0.0).x;
        draw->AddLine({x, pane.min.y}, {x, pane.max.y}, kGridColor);
    }
    return pane;
}

template <typename Value>
void line(const Pane& pane, const ResponseHistory& h, Value value, ImU32 color, float thickness)
{
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->PushClipRect(pane.min, pane.max, true);
    std::vector<ImVec2> points;
    auto flush = [&] {
        if (points.size() > 1) {
            draw->AddPolyline(points.data(), static_cast<int>(points.size()), color,
                              ImDrawFlags_None, thickness);
        }
        points.clear();
    };
    for (const ResponseHistory::Sample& s : h.samples()) {
        const double y = value(s);
        if (std::isnan(y)) {
            flush(); // no setpoint here: leave a gap
        } else {
            points.push_back(pane.at(s.time, y));
        }
    }
    flush();
    draw->PopClipRect();
}

void legendItem(const char* label, ImU32 color)
{
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float h  = ImGui::GetFontSize();
    ImGui::GetWindowDrawList()->AddRectFilled({p.x, p.y + 0.3f * h}, {p.x + 14.0f, p.y + 0.7f * h},
                                              color);
    ImGui::Dummy({18.0f, h});
    ImGui::SameLine(0.0f, 0.0f);
    ImGui::TextUnformatted(label);
    ImGui::SameLine(0.0f, 14.0f);
}

// Set speed and speed on top (km/h), throttle and brake below (%), over the
// history's window; the newest sample is at the right edge.
void responsePlot(const ResponseHistory& h)
{
    const auto& samples = h.samples();
    const double tEnd   = samples.empty() ? 0.0 : samples.back().time;
    const double tStart = tEnd - h.window();

    double top = 0.0; // [m/s]
    for (const auto& s : samples) {
        top = std::max({top, s.speed, std::isnan(s.setpoint) ? 0.0 : s.setpoint});
    }
    const double stepKmh = niceStep(std::max(top * 3.6 * 1.1, 20.0));
    const double yMax    = std::ceil(std::max(top * 3.6 * 1.1, 20.0) / stepKmh) * stepKmh / 3.6;

    legendItem("set", kSetpointColor);
    legendItem("speed", kSteerColor);
    legendItem("throttle", ImGui::ColorConvertFloat4ToU32(kThrottleColor));
    legendItem("brake", ImGui::ColorConvertFloat4ToU32(kBrakeColor));
    ImGui::TextColored(kDimText, "last %.0f s", h.window());

    const Pane speed =
        beginPane(kSpeedPlotHeight, tStart, tEnd, 0.0, yMax, stepKmh / 3.6, "km/h", 3.6);
    line(speed, h, [](const auto& s) { return s.setpoint; }, kSetpointColor, 1.5f);
    line(speed, h, [](const auto& s) { return s.speed; }, kSteerColor, 2.0f);

    const Pane pedals = beginPane(kPedalPlotHeight, tStart, tEnd, 0.0, 1.0, 0.5, "%", 100.0);
    line(
        pedals, h, [](const auto& s) { return s.throttle; },
        ImGui::ColorConvertFloat4ToU32(kThrottleColor), 1.5f);
    line(
        pedals, h, [](const auto& s) { return s.brake; },
        ImGui::ColorConvertFloat4ToU32(kBrakeColor), 1.5f);
}

// Lane keeping: the lane error with the lane-line limits on top, the
// steering below in degrees. "road" is atan(wheelbase * curvature), the angle
// that follows the curve exactly, i.e. what a perfect feedforward would ask.
void lanePlot(const ResponseHistory& h, double laneMargin)
{
    const auto& samples = h.samples();
    const double tEnd   = samples.empty() ? 0.0 : samples.back().time;
    const double tStart = tEnd - h.window();

    legendItem("lane error", kSteerColor);
    legendItem("wheel on the line", ImGui::ColorConvertFloat4ToU32(kWarnText));
    ImGui::NewLine();
    const Pane lane = beginPane(kLanePlotHeight, tStart, tEnd, -1.0, 1.0, 0.5, "m", 1.0);
    lane.level(+laneMargin, ImGui::ColorConvertFloat4ToU32(kWarnText));
    lane.level(-laneMargin, ImGui::ColorConvertFloat4ToU32(kWarnText));
    line(lane, h, [](const auto& s) { return s.laneError; }, kSteerColor, 2.0f);

    legendItem("requested", kRequestColor);
    legendItem("actual", kSteerColor);
    legendItem("road", kRoadColor);
    legendItem("heading err", ImGui::ColorConvertFloat4ToU32(kCanColor));
    ImGui::NewLine();
    constexpr double kDeg = std::numbers::pi / 180.0;
    const Pane steer      = beginPane(kSteerPlotHeight, tStart, tEnd, -40.0 * kDeg, 40.0 * kDeg,
                                      20.0 * kDeg, "deg", 1.0 / kDeg);
    line(steer, h, [](const auto& s) { return s.steerRoad; }, kRoadColor, 1.5f);
    line(
        steer, h, [](const auto& s) { return s.headingError; },
        ImGui::ColorConvertFloat4ToU32(kCanColor), 1.5f);
    line(steer, h, [](const auto& s) { return s.steerRequest; }, kRequestColor, 1.5f);
    line(steer, h, [](const auto& s) { return s.steerActual; }, kSteerColor, 2.0f);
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
    cruiseSection(d.cruise);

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

    if (d.history != nullptr) {
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        ImGui::SetNextWindowPos({display.x - kMargin, display.y - kMargin}, ImGuiCond_Always,
                                {1.0f, 1.0f}); // bottom-right, clear of the panel
        ImGui::SetNextWindowBgAlpha(0.65f);
        ImGui::Begin("Response", nullptr, kFlags);
        lanePlot(*d.history, d.laneMargin);
        ImGui::Separator();
        responsePlot(*d.history);
        ImGui::End();
    }
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}
