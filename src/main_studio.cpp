#include <cstdlib>
#include <cstdio>
// main.cpp - window, GPU and input plumbing. Everything the app does
// lives in notes/app.*; this file only feeds it a window, a renderer and
// input events.

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

#include <GLFW/glfw3.h>

#include <algorithm>
#include <vector>
#include <cstdio>
#include <filesystem>
#include <string>

#include "studio/studio.h"
#include "gpu/gpu_context.h"
#include "ui/ui_renderer.h"
#include "window/window.h"

#if defined(__APPLE__)
#include <mach-o/dyld.h>
#include <unistd.h>
#elif !defined(_WIN32)
#include <unistd.h>
#endif

namespace {

// The bundled fonts are found via a relative path (src/assets/fonts/...),
// so the working directory must be the executable's. Returns that directory.
std::string ChdirToExecutableDir() {
    std::string dir;
#if defined(_WIN32)
    wchar_t path[MAX_PATH];
    DWORD len = GetModuleFileNameW(nullptr, path, MAX_PATH);
    if (len == 0 || len == MAX_PATH) return "";
    std::wstring wdir(path, len);
    size_t slash = wdir.find_last_of(L"\\/");
    if (slash == std::wstring::npos) return "";
    SetCurrentDirectoryW(wdir.substr(0, slash).c_str());
#elif defined(__APPLE__)
    char path[4096];
    uint32_t size = sizeof(path);
    if (_NSGetExecutablePath(path, &size) != 0) return "";
    dir = path;
    size_t slash = dir.find_last_of('/');
    if (slash == std::string::npos) return "";
    dir = dir.substr(0, slash);
    if (chdir(dir.c_str()) != 0) { /* best-effort */ }
#else
    char path[4096];
    ssize_t len = readlink("/proc/self/exe", path, sizeof(path) - 1);
    if (len <= 0) return "";
    path[len] = '\0';
    dir = path;
    size_t slash = dir.find_last_of('/');
    if (slash == std::string::npos) return "";
    dir = dir.substr(0, slash);
    if (chdir(dir.c_str()) != 0) { /* best-effort */ }
#endif
    return dir;
}

}  // namespace

int main(int argc, char** argv) {
    // The vault path may be relative to where the app was started; resolve it before changing directory.
    (void)argc;
    ChdirToExecutableDir();

    nt::WindowConfig window_config;
    window_config.title = "Perigee - Spacecraft Engineering Platform";
    window_config.width = 1600;
    window_config.height = 940;
    if (const char* e = std::getenv("PERIGEE_WINDOW")) { int w = 0, h = 0; if (std::sscanf(e, "%dx%d", &w, &h) == 2 && w >= 600 && h >= 400) { window_config.width = w; window_config.height = h; } }   // test hook

    nt::Window window(window_config);
    nt::GpuContext gpu;
    nt::UiRenderer ui;
    nt::studio::Studio app;
    nt::UiInput input;

    if (!window.Create()) {
        std::fprintf(stderr, "Failed to create window\n");
        return 1;
    }
    window.SetMinSize(900, 560);

    // Framebuffer pixels per logical pixel (2.0 on HiDPI). All layout is in logical pixels.
    auto display_scale = [&window]() {
        int win_w = 0, win_h = 0;
        glfwGetWindowSize(window.handle(), &win_w, &win_h);
        uint32_t fb_w = 0, fb_h = 0;
        window.GetFramebufferSize(&fb_w, &fb_h);
        if (win_w <= 0 || fb_w == 0) return 1.0f;
        return std::clamp(static_cast<float>(fb_w) / static_cast<float>(win_w), 1.0f, 3.0f);
    };

    uint32_t fb_width = 0, fb_height = 0;
    window.GetFramebufferSize(&fb_width, &fb_height);
    if (!gpu.Create(window.handle(), fb_width, fb_height)) {
        std::fprintf(stderr, "GPU setup failed: %s\n", gpu.last_error().c_str());
        return 1;
    }
    if (!ui.Create(gpu.device(), gpu.queue(), gpu.surface_format(), display_scale(), nt::FontPaths{})) {
        std::fprintf(stderr, "UI setup failed: %s\n", ui.last_error().c_str());
        return 1;
    }

    app.copy = [&window](const std::string& s) { glfwSetClipboardString(window.handle(), s.c_str()); };
    app.Init(ui, "perigee_layout.json");

    window.on_resize = [&gpu](uint32_t width, uint32_t height) { gpu.Resize(width, height); };

    window.on_mouse_move = [&input](double x, double y) {
        input.mouse_x = static_cast<float>(x);
        input.mouse_y = static_cast<float>(y);
    };

    // Double / triple click detection (same spot, within 400 ms).
    double last_click_time = -10.0;
    float last_click_x = -100.0f, last_click_y = -100.0f;
    int click_count = 0;
    window.on_mouse_button = [&](int button, int action) {
        if (button == GLFW_MOUSE_BUTTON_RIGHT) {
            if (action == GLFW_RELEASE) input.right_clicked = true;
            return;
        }
        if (button != GLFW_MOUSE_BUTTON_LEFT) return;
        if (action == GLFW_PRESS) {
            const double now = glfwGetTime();
            const bool near = std::abs(input.mouse_x - last_click_x) < 5.0f && std::abs(input.mouse_y - last_click_y) < 5.0f;
            click_count = (now - last_click_time < 0.4 && near) ? click_count % 3 + 1 : 1;
            last_click_time = now;
            last_click_x = input.mouse_x;
            last_click_y = input.mouse_y;
            input.click_count = click_count;
            input.mouse_down = true;
            input.pressed = true;
        } else if (action == GLFW_RELEASE) {
            if (input.mouse_down) input.clicked = true;
            input.mouse_down = false;
        }
    };

    double pending_wheel_dy = 0.0;
    window.on_scroll = [&pending_wheel_dy](double dx, double dy) {
        (void)dx;
        pending_wheel_dy += dy;  // several wheel events can land in one frame
    };

    window.on_char = [&app](unsigned int codepoint) { app.Char(codepoint); };
    window.on_key = [&](int key, int action, int mods) {
        if (action != GLFW_RELEASE) app.Key(key, mods);
    };

    GLFWcursor* cursors[5] = {nullptr, glfwCreateStandardCursor(GLFW_HRESIZE_CURSOR), glfwCreateStandardCursor(GLFW_VRESIZE_CURSOR),
                              glfwCreateStandardCursor(GLFW_HAND_CURSOR), glfwCreateStandardCursor(GLFW_RESIZE_ALL_CURSOR)};
    int cur_cursor = 0;
    double last_time = glfwGetTime();

    auto DrawFrame = [&]() {
        double now = glfwGetTime();
        float dt = static_cast<float>(std::min(0.05, now - last_time));
        last_time = now;

        uint32_t probe_width = 0, probe_height = 0;
        window.GetFramebufferSize(&probe_width, &probe_height);
        if (probe_width == 0 || probe_height == 0) {
            input.clicked = input.pressed = input.right_clicked = false;
            pending_wheel_dy = 0.0;
            return;  // minimized - nothing to draw this frame
        }

        GLFWwindow* w = window.handle();
        input.shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
        input.ctrl = glfwGetKey(w, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(w, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
        input.alt = glfwGetKey(w, GLFW_KEY_LEFT_ALT) == GLFW_PRESS || glfwGetKey(w, GLFW_KEY_RIGHT_ALT) == GLFW_PRESS;

        const nt::theme::Palette bg = app.theme.Current();
        const float scale = display_scale();
        gpu.RenderFrame(bg.bg.r, bg.bg.g, bg.bg.b, bg.bg.a,
                        [&](WGPURenderPassEncoder pass, uint32_t width, uint32_t height) {
                            ui.BeginFrame(width, height, scale);
                            app.Frame(ui, input, pending_wheel_dy, dt);
                            ui.EndFrame(pass);
                        });

        if (app.cursor() != cur_cursor) { cur_cursor = app.cursor(); glfwSetCursor(window.handle(), cursors[cur_cursor]); }
        input.clicked = input.pressed = input.right_clicked = false;
        input.click_count = 0;
        pending_wheel_dy = 0.0;
    };

    const int rc = window.Run(DrawFrame);
    app.Save();
    return rc;
}
