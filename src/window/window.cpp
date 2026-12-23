// window.cpp - see window.h for scope notes.

#include "window/window.h"

#include <GLFW/glfw3.h>

#include <cstdio>

namespace nt {

namespace {

int g_glfw_ref_count = 0;

void OnGlfwError(int code, const char* description) {
    std::fprintf(stderr, "[glfw] error %d: %s\n", code, description);
}

Window* WindowFromGlfw(GLFWwindow* w) {
    return static_cast<Window*>(glfwGetWindowUserPointer(w));
}

}  // namespace

Window::Window(const WindowConfig& config) : config_(config) {
    if (g_glfw_ref_count == 0) {
        glfwSetErrorCallback(OnGlfwError);
        glfwInit();
    }
    ++g_glfw_ref_count;
}

Window::~Window() {
    if (window_) {
        glfwDestroyWindow(window_);
        window_ = nullptr;
    }
    --g_glfw_ref_count;
    if (g_glfw_ref_count == 0) {
        glfwTerminate();
    }
}

bool Window::Create() {
    // GpuContext creates its own device/surface via wgpu-native, so
    // GLFW must not set up a client API (GL/GLES) context on this
    // window - WGPU owns the surface entirely.
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_RESIZABLE, config_.resizable ? GLFW_TRUE : GLFW_FALSE);
    glfwWindowHint(GLFW_DECORATED, config_.decorated ? GLFW_TRUE : GLFW_FALSE);

    window_ = glfwCreateWindow(config_.width, config_.height, config_.title.c_str(),
                                nullptr, nullptr);
    if (!window_) {
        return false;
    }

    glfwSetWindowUserPointer(window_, this);

    glfwSetFramebufferSizeCallback(window_, [](GLFWwindow* w, int width, int height) {
        Window* self = WindowFromGlfw(w);
        if (self->on_resize && width > 0 && height > 0) {
            self->on_resize(static_cast<uint32_t>(width), static_cast<uint32_t>(height));
        }
    });

    glfwSetKeyCallback(window_, [](GLFWwindow* w, int key, int /*scancode*/, int action, int mods) {
        Window* self = WindowFromGlfw(w);
        if (self->on_key) {
            self->on_key(key, action, mods);
        }
    });

    glfwSetCharCallback(window_, [](GLFWwindow* w, unsigned int codepoint) {
        Window* self = WindowFromGlfw(w);
        if (self->on_char) {
            self->on_char(codepoint);
        }
    });

    glfwSetCursorPosCallback(window_, [](GLFWwindow* w, double x, double y) {
        Window* self = WindowFromGlfw(w);
        if (self->on_mouse_move) {
            self->on_mouse_move(x, y);
        }
    });

    glfwSetMouseButtonCallback(window_, [](GLFWwindow* w, int button, int action, int /*mods*/) {
        Window* self = WindowFromGlfw(w);
        if (self->on_mouse_button) {
            self->on_mouse_button(button, action);
        }
    });

    glfwSetDropCallback(window_, [](GLFWwindow* w, int count, const char** paths) {
        auto* self = static_cast<Window*>(glfwGetWindowUserPointer(w));
        if (self->on_drop && count > 0) {
            std::vector<std::string> list;
            for (int i = 0; i < count; ++i) list.emplace_back(paths[i]);
            self->on_drop(list);
        }
    });

    glfwSetScrollCallback(window_, [](GLFWwindow* w, double dx, double dy) {
        Window* self = WindowFromGlfw(w);
        if (self->on_scroll) {
            self->on_scroll(dx, dy);
        }
    });

    glfwSetWindowCloseCallback(window_, [](GLFWwindow* w) {
        Window* self = WindowFromGlfw(w);
        if (self->on_close) {
            self->on_close();
        }
    });

    return true;
}

int Window::Run(const std::function<void()>& on_frame) {
    while (!glfwWindowShouldClose(window_)) {
        glfwPollEvents();
        if (on_frame) {
            on_frame();
        }
    }
    return 0;
}

void Window::GetFramebufferSize(uint32_t* width, uint32_t* height) const {
    int w = 0, h = 0;
    glfwGetFramebufferSize(window_, &w, &h);
    *width = static_cast<uint32_t>(w);
    *height = static_cast<uint32_t>(h);
}

void Window::RequestClose() {
    glfwSetWindowShouldClose(window_, GLFW_TRUE);
}

void Window::SetMinSize(int width, int height) {
    glfwSetWindowSizeLimits(window_, width, height, GLFW_DONT_CARE, GLFW_DONT_CARE);
}

void Window::GetPosition(int* x, int* y) const {
    glfwGetWindowPos(window_, x, y);
}

void Window::SetPosition(int x, int y) {
    glfwSetWindowPos(window_, x, y);
}

void Window::Maximize() {
    glfwMaximizeWindow(window_);
}

void Window::Restore() {
    glfwRestoreWindow(window_);
}

void Window::Minimize() {
    glfwIconifyWindow(window_);
}

bool Window::IsMaximized() const {
    return glfwGetWindowAttrib(window_, GLFW_MAXIMIZED) == GLFW_TRUE;
}

}  // namespace nt
