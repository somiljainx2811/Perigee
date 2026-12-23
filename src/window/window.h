// window.h - a thin, cross-platform wrapper around a single GLFW
// window (Windows + Linux; also builds on macOS since GLFW supports
// it, though this boilerplate only targets the first two).
//
// Scope on purpose: window creation, the event loop, and a handful of
// callbacks. No rendering, no layout, no widget logic here - that's
// GpuContext (gpu/gpu_context.h) and UiRenderer (ui/ui_renderer.h).
// Keeping this file small means the GPU surface and the immediate-
// mode UI can each be reasoned about independently.

#ifndef NOTES_WINDOW_WINDOW_H
#define NOTES_WINDOW_WINDOW_H

#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include <string>

struct GLFWwindow;

namespace nt {

struct WindowConfig {
    std::string title = "App";
    int width = 1100;
    int height = 700;
    bool resizable = true;
    // Frameless + manual drag/resize is a common "modern UI" look but
    // is a lot more platform-specific plumbing than a boilerplate
    // should hardcode - left as a false default. See README.md for
    // notes on adding it.
    bool decorated = true;
};

// Wraps exactly one GLFWwindow*. Not copyable - a window has a single
// identity. GLFW itself is initialized/terminated once, globally, the
// first/last time a Window is created/destroyed (see the .cpp) - safe
// for the common case of exactly one Window in the process; a
// multi-window app should extend this with explicit refcounting if
// needed.
class Window {
public:
    explicit Window(const WindowConfig& config);
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    // Creates the actual platform window. Returns false on failure
    // (GLFW error details are already printed to stderr via GLFW's
    // own error callback, installed once in the .cpp).
    bool Create();

    // Runs the event loop, calling on_frame once per iteration, until
    // the window is closed. Blocks until then. Every iteration polls
    // OS events (so callbacks below fire promptly) then invokes
    // on_frame - present-mode Fifo in GpuContext is what actually
    // paces this to the display's refresh rate, not a manual sleep
    // here.
    int Run(const std::function<void()>& on_frame);

    GLFWwindow* handle() const { return window_; }

    // Current framebuffer size in pixels (may differ from the size
    // passed to WindowConfig on HiDPI displays) - use this, not
    // WindowConfig::width/height, for anything GPU/pixel-related.
    void GetFramebufferSize(uint32_t* width, uint32_t* height) const;

    void RequestClose();

    // Smallest size the user can shrink the window to (logical px).
    void SetMinSize(int width, int height);

    // --- Frameless/custom-titlebar support -------------------------
    // Only meaningful when WindowConfig::decorated == false. The app
    // is expected to draw its own title bar (see DrawTitleBar in
    // main.cpp) and call these from the mouse callbacks to implement
    // drag-to-move, double-click-to-maximize, and the min/max/close
    // buttons - GLFW itself has no "you drew a titlebar, now move
    // the window" concept, so this is the minimum glue to wire a
    // custom titlebar up to real OS window behavior.

    // Screen-space position of the window's top-left corner.
    void GetPosition(int* x, int* y) const;
    void SetPosition(int x, int y);

    void Maximize();
    void Restore();
    void Minimize();
    bool IsMaximized() const;

    // --- Callbacks, set any time before Run() ---------------------

    // Client-area size in pixels.
    std::function<void(uint32_t, uint32_t)> on_resize;

    // GLFW key code (GLFW_KEY_*), action (GLFW_PRESS/RELEASE/REPEAT),
    // and modifier bitmask (GLFW_MOD_CONTROL etc.) - mods matter for
    // shortcuts like Ctrl+D that must not fire on every plain "D"
    // keystroke (which would otherwise hijack text input while
    // renaming a tab or mind-map node).
    std::function<void(int key, int action, int mods)> on_key;

    // Unicode codepoint text input - distinct from on_key because key
    // codes don't carry shift/layout-resolved characters (GLFW_KEY_A
    // fires the same whether or not shift is held; on_char delivers
    // 'a' or 'A' correctly). This is what actually drives typing into
    // a text field - on_key is only used here for Backspace/Enter/Esc,
    // which don't produce characters.
    std::function<void(unsigned int codepoint)> on_char;

    // Client-area pixel coordinates, top-left origin.
    std::function<void(double x, double y)> on_mouse_move;

    // GLFW_MOUSE_BUTTON_* and GLFW_PRESS/GLFW_RELEASE.
    std::function<void(int button, int action)> on_mouse_button;

    // Vertical/horizontal scroll delta.
    std::function<void(double dx, double dy)> on_scroll;

    // Files dropped onto the window (full paths).
    std::function<void(const std::vector<std::string>& paths)> on_drop;

    std::function<void()> on_close;

private:
    static void InstallGlfwCallbacksOnce();

    WindowConfig config_;
    GLFWwindow* window_ = nullptr;
};

}  // namespace nt

#endif  // NOTES_WINDOW_WINDOW_H
