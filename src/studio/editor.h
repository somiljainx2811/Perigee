// studio/editor.h - what every editor receives, and the editor entry points.
#pragma once
#include <atomic>
#include <deque>
#include <mutex>
#include <thread>

#include "ground/mission.h"
#include "studio/layout.h"
#include "validation/validation.h"

namespace nt::studio {

struct SiteDef { const char* name; double lat, lon, alt; };
inline const SiteDef kSites[6] = {{"Svalbard", 78.23, 15.39, 450}, {"Fairbanks", 64.84, -147.72, 136}, {"Kourou", 5.25, -52.80, 10}, {"Alice Springs", -23.70, 133.88, 570}, {"Santiago", -33.15, -70.67, 700}, {"Perth", -31.80, 115.89, 20}};

struct ValidationState {
    std::mutex mu;
    std::vector<sc::validation::Result> results;
    std::atomic<bool> running{false}, cancel{false};
    std::atomic<int> done{0}, total{0};
    std::string current;
    std::thread worker;
    int mc_runs = 20;
    ~ValidationState() { cancel = true; if (worker.joinable()) worker.join(); }
};

// State shared by all editors (assets, history, background jobs).
struct Shared {
    UiRenderer* r = nullptr;
    int earth_img = -1;
    std::vector<uint8_t> land;                 // 512x256 land mask (0/1)
    struct TrailPt { double t, jd; sc::Vec3d r; };
    std::deque<TrailPt> trail;                 // spacecraft positions (ECI) sampled every few sim seconds
    double trail_t = -1e9;
    ValidationState val;
    float fps = 60;
    int cursor = 0;                            // requested mouse cursor: 0 arrow, 1 h-resize, 2 v-resize, 3 hand, 4 grab
    std::function<void(const std::string&)> copy;
    std::vector<std::string> toasts;
};

struct EditorCtx {
    Ui& ui;
    sc::Mission& m;
    Area& area;
    AreaState& st;
    Rect body;
    Shared& sh;
};

void DrawViewport(EditorCtx&);
void DrawGraph(EditorCtx&);
void DrawAttitude(EditorCtx&);
void DrawGroundTrack(EditorCtx&);
void DrawConsole(EditorCtx&);
void DrawFaults(EditorCtx&);
void DrawCommand(EditorCtx&);
void DrawPlanner(EditorCtx&);
void DrawProperties(EditorCtx&);
void DrawInjection(EditorCtx&);
void DrawLink(EditorCtx&);
void DrawValidation(EditorCtx&);
void DrawTimeline(EditorCtx&);
void DrawDiagnostics(EditorCtx&);

// common helpers
std::string FormatDuration(double s);
std::string FormatUtc(double jd);
std::string RunConsoleCommand(sc::Mission& m, const std::string& line, bool* ok);
inline UiColor SevColor(const theme::Palette& P, int sev) { return sev >= 2 ? P.danger : (sev == 1 ? P.warning : P.text_muted); }
inline UiColor ModeColor(int mode) {
    static const UiColor c[] = {{0.5f, 0.5f, 0.55f, 1}, {0.95f, 0.35f, 0.35f, 1}, {0.95f, 0.65f, 0.25f, 1}, {0.95f, 0.85f, 0.3f, 1}, {0.3f, 0.8f, 0.55f, 1}, {0.4f, 0.6f, 1.0f, 1}, {0.75f, 0.5f, 0.98f, 1}};
    return c[mode >= 0 && mode < 7 ? mode : 0];
}

}  // namespace nt::studio
