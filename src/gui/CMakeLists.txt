cmake_minimum_required(VERSION 3.25)
project(pendulum-gui LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PENDULUM_BUILD_APP "Build the GUI application (needs glfw, assimp, libserialport)" ON)
option(PENDULUM_BUILD_TESTS "Build the unit tests" ON)

# Display-free core: protocol, parser and link logic; no GLFW, ImGui, OpenGL or libserialport.
add_library(pendulum_gui_core STATIC
    core/cart_control.cpp
    core/cart_pole_simulator.cpp
    core/command_line_options.cpp
    core/command_parser.cpp
    core/device_line.cpp
    core/gui_settings.cpp
    core/line_splitter.cpp
    core/lqr_design.cpp
    core/pendulum_link.cpp
    core/plot_export.cpp
    core/protocol.cpp
    core/reconnect_policy.cpp
    core/recording_format.cpp
    core/recordings_folder.cpp
    core/run_metrics.cpp
    core/session_log.cpp
    core/session_recorder.cpp
    core/session_replay.cpp
    core/sim_script.cpp
    core/simulated_serial_port.cpp
    core/telemetry_rate.cpp)
target_include_directories(pendulum_gui_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(pendulum_gui_core PUBLIC cxx_std_20)
if(MSVC)
    target_compile_options(pendulum_gui_core PRIVATE /W4)
else()
    target_compile_options(pendulum_gui_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PENDULUM_BUILD_TESTS)
    enable_testing()
    foreach(test_name protocol_tests line_splitter_tests pendulum_link_tests telemetry_rate_tests
            command_parser_tests lqr_design_tests cart_pole_simulator_tests simulated_serial_port_tests
            recording_tests run_metrics_tests cart_control_tests cart_control_end_to_end_tests
            reconnect_policy_tests gui_settings_tests plot_export_tests session_log_tests
            recording_source_tests command_line_and_script_tests)
        add_executable(${test_name} tests/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE pendulum_gui_core)
        if(MSVC)
            target_compile_options(${test_name} PRIVATE /W4)
        else()
            target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
endif()

if(PENDULUM_BUILD_APP)
    find_package(OpenGL REQUIRED)
    find_package(glfw3 REQUIRED)
    find_package(assimp CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LIB_SERIALPORT REQUIRED IMPORTED_TARGET libserialport)

    add_executable(pendulum-gui app/main.cpp
        app/libserialport_port.cpp
        app/stb_image.cpp
        app/stb_image_write.cpp
        libs/imgui/imgui.cpp libs/imgui/imgui_draw.cpp libs/imgui/imgui_widgets.cpp
        libs/imgui/imgui_tables.cpp libs/imgui/imgui_demo.cpp
        libs/imgui/backends/imgui_impl_glfw.cpp libs/imgui/backends/imgui_impl_opengl3.cpp
        libs/implot/implot.cpp libs/implot/implot_items.cpp libs/implot/implot_demo.cpp
        libs/glad/glad.c)

    # Strict warnings only for our own sources; the vendored libs stay as they are.
    if(NOT MSVC)
        set_source_files_properties(app/main.cpp app/libserialport_port.cpp
            PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
    endif()

    target_compile_definitions(pendulum-gui PRIVATE
        PENDULUM_SHADER_DIR="${CMAKE_CURRENT_SOURCE_DIR}/app/shaders"
        PENDULUM_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/app/assets"
        PENDULUM_DEFAULT_LAYOUT="${CMAKE_CURRENT_SOURCE_DIR}/imgui_default.ini")

    target_include_directories(pendulum-gui PRIVATE libs libs/glad libs/imgui libs/implot libs/imgui/backends libs/KHR)
    target_link_libraries(pendulum-gui PRIVATE pendulum_gui_core glfw OpenGL::GL assimp::assimp
        Threads::Threads PkgConfig::LIB_SERIALPORT)
endif()
