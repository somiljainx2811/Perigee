# Perigee - autonomous spacecraft engineering platform, built on a GPU-rendered
# immediate-mode desktop application skeleton.
#
#   GLFW window  ->  wgpu-native (Vulkan / D3D12)  ->  custom UI renderer
#
# Everything is fetched automatically on first configure (GLFW, wgpu-native,
# stb, nlohmann/json, and SQLite where the system has none), so a build is:
#
#   cmake -B build -DCMAKE_BUILD_TYPE=Release
#   cmake --build build
#   ./build/perigee
#
# Offline / pinned setups: point PERIGEE_DEPS_DIR at a folder that already
# contains wgpu/ (include + lib), stb/ and json/ (see docs/ARCHITECTURE.md).

cmake_minimum_required(VERSION 3.20)
project(perigee LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(PERIGEE_BUILD_GUI       "Build the GUI (needs GLFW + wgpu-native; off = headless core only)" ON)
option(PERIGEE_BUILD_TESTS     "Build the headless unit tests and perigee_validate (ctest)"  ON)
option(PERIGEE_WITH_GPU_EXTRAS "Compile the optional 3D / instancing / compute pipelines"   ON)
set(PERIGEE_DEPS_DIR "" CACHE PATH "Optional folder with pre-downloaded wgpu/, stb/, json/, fonts/")
set(PERIGEE_FONT_DIR "" CACHE PATH "Folder with the UI fonts (default: PERIGEE_DEPS_DIR/fonts)")
if(NOT PERIGEE_FONT_DIR AND PERIGEE_DEPS_DIR)
    set(_font_dir "${PERIGEE_DEPS_DIR}/fonts")
else()
    set(_font_dir "${PERIGEE_FONT_DIR}")
endif()
set(PERIGEE_WGPU_VERSION "v25.0.2.2" CACHE STRING "wgpu-native release the sources were written against")

if(PERIGEE_BUILD_GUI)
include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

# --- GLFW ---------------------------------------------------------------
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
if(UNIX AND NOT APPLE)
    # X11 covers native X11 and XWayland. Flip on for a native Wayland surface
    # (needs wayland-scanner / wayland-protocols).
    option(PERIGEE_GLFW_WAYLAND "Build GLFW's native Wayland backend" OFF)
    set(GLFW_BUILD_WAYLAND ${PERIGEE_GLFW_WAYLAND} CACHE BOOL "" FORCE)
    set(GLFW_BUILD_X11 ON CACHE BOOL "" FORCE)
endif()
FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.4 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(glfw)

# --- wgpu-native (precompiled) ---------------------------------------------
if(PERIGEE_DEPS_DIR AND EXISTS "${PERIGEE_DEPS_DIR}/wgpu/include")
    set(WGPU_ROOT "${PERIGEE_DEPS_DIR}/wgpu")
else()
    if(WIN32)
        set(_wgpu_asset "wgpu-windows-x86_64-msvc-release.zip")
    elseif(UNIX AND NOT APPLE)
        set(_wgpu_asset "wgpu-linux-x86_64-release.zip")
    else()
        message(FATAL_ERROR "Perigee supports Windows and Linux (x86_64).")
    endif()
    FetchContent_Declare(wgpu_native
        URL "https://github.com/gfx-rs/wgpu-native/releases/download/${PERIGEE_WGPU_VERSION}/${_wgpu_asset}")
    FetchContent_MakeAvailable(wgpu_native)
    set(WGPU_ROOT "${wgpu_native_SOURCE_DIR}")
endif()
set(WGPU_INCLUDE_DIR "${WGPU_ROOT}/include/webgpu")
set(WGPU_LIB_DIR "${WGPU_ROOT}/lib")

# --- stb (header-only; implementations live in src/ui/ui_renderer.cpp) -----
if(PERIGEE_DEPS_DIR AND EXISTS "${PERIGEE_DEPS_DIR}/stb/stb_image.h")
    set(STB_DIR "${PERIGEE_DEPS_DIR}/stb")
else()
    FetchContent_Declare(stb GIT_REPOSITORY https://github.com/nothings/stb.git
        GIT_TAG 21866938dc8288aec83f31bb02e655a0d3847cd7 GIT_SHALLOW FALSE)
    FetchContent_GetProperties(stb)
    if(NOT stb_POPULATED)
        FetchContent_Populate(stb)
    endif()
    set(STB_DIR "${stb_SOURCE_DIR}")
endif()

# --- nlohmann/json ------------------------------------------------------------
if(PERIGEE_DEPS_DIR AND EXISTS "${PERIGEE_DEPS_DIR}/json/include/nlohmann/json.hpp")
    add_library(perigee_json INTERFACE)
    target_include_directories(perigee_json INTERFACE "${PERIGEE_DEPS_DIR}/json/include")
else()
    set(JSON_BuildTests OFF CACHE INTERNAL "")
    FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
    FetchContent_MakeAvailable(json)
    add_library(perigee_json INTERFACE)
    target_link_libraries(perigee_json INTERFACE nlohmann_json::nlohmann_json)
endif()

endif()

find_package(Threads REQUIRED)

# --- Headless core: flight software, simulator, link, ground, validation (no GPU needed) ---------
add_library(perigee_core STATIC src/link/link.cpp src/link/serial.cpp src/validation/validation.cpp)
target_include_directories(perigee_core PUBLIC src)
target_link_libraries(perigee_core PUBLIC Threads::Threads)
if(MSVC)
    target_compile_options(perigee_core PRIVATE /W3)
else()
    target_compile_options(perigee_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

if(PERIGEE_BUILD_TESTS)
    enable_testing()
    add_executable(perigee_tests tests/test_core.cpp)
    target_link_libraries(perigee_tests PRIVATE perigee_core)
    add_test(NAME core_unit_tests COMMAND perigee_tests)
    if(UNIX)
        add_executable(perigee_hil_pty_test tests/test_hil_pty.cpp)
        target_link_libraries(perigee_hil_pty_test PRIVATE perigee_core)
        add_test(NAME hil_serial_path_pty COMMAND perigee_hil_pty_test)
    endif()
    add_executable(perigee_fuzz_test tests/test_fuzz.cpp)
    target_link_libraries(perigee_fuzz_test PRIVATE perigee_core)
    add_test(NAME flight_computer_fuzz COMMAND perigee_fuzz_test)
    add_executable(perigee_validate tests/validate_main.cpp)
    target_link_libraries(perigee_validate PRIVATE perigee_core)
    add_test(NAME engineering_validation COMMAND perigee_validate --mc 10)
    set_tests_properties(engineering_validation PROPERTIES TIMEOUT 600)
endif()

# --- GUI ----------------------------------------------------------------------------------------
if(PERIGEE_BUILD_GUI)
    set(PERIGEE_GUI_COMMON src/window/window.cpp src/gpu/gpu_context.cpp src/ui/ui_renderer.cpp)
    set(PERIGEE_STUDIO_SRC src/main_studio.cpp ${PERIGEE_GUI_COMMON}
        src/studio/studio.cpp src/studio/editors_core.cpp src/studio/editors_view3d.cpp src/studio/editors_plots.cpp src/studio/editors_panels.cpp)

    function(perigee_gui_target name)
        target_include_directories(${name} PRIVATE src "${WGPU_INCLUDE_DIR}" "${STB_DIR}")
        target_compile_definitions(${name} PRIVATE GLFW_INCLUDE_NONE)
        target_link_libraries(${name} PRIVATE glfw perigee_json Threads::Threads ${ARGN})
        if(WIN32)
            target_compile_definitions(${name} PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
            target_link_libraries(${name} PRIVATE "${WGPU_LIB_DIR}/wgpu_native.dll.lib" userenv ws2_32 bcrypt advapi32 ntdll)
            add_custom_command(TARGET ${name} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different "${WGPU_LIB_DIR}/wgpu_native.dll" "$<TARGET_FILE_DIR:${name}>")
        else()
            target_link_libraries(${name} PRIVATE "${WGPU_LIB_DIR}/libwgpu_native.a" ${CMAKE_DL_LIBS} m X11)
        endif()
        # Fonts are not part of the repository. Copy only the files the renderer asks for.
        foreach(_font Inter-Regular Inter-SemiBold JetBrainsMono-Regular NotoSansJP-Regular NotoSansSC-Regular)
            foreach(_ext ttf otf)
                set(_file "${_font_dir}/${_font}.${_ext}")
                if(_font_dir AND EXISTS "${_file}")
                    add_custom_command(TARGET ${name} POST_BUILD
                        COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:${name}>/src/assets/fonts"
                        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${_file}" "$<TARGET_FILE_DIR:${name}>/src/assets/fonts")
                endif()
            endforeach()
        endforeach()
    endfunction()

    # Perigee (main application)
    add_executable(perigee ${PERIGEE_STUDIO_SRC})
    perigee_gui_target(perigee perigee_core)

    # the component gallery, kept as a reference / design-system playground
    add_executable(perigee_gallery src/main_gallery.cpp ${PERIGEE_GUI_COMMON})
    perigee_gui_target(perigee_gallery)
endif()
