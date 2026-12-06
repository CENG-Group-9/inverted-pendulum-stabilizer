idf_component_register(
    SRCS
        main.cpp
        core/duty_limiter.cpp
        core/shaft_tracker.cpp
        core/pendulum_angle_tracker.cpp
        core/safety_monitor.cpp
        core/control_supervisor.cpp
        core/control_core.cpp
        controllers/state_feedback_controller.cpp
        controllers/sweep_controller.cpp
        controllers/jog_controller.cpp
        drivers/motor_driver.cpp
        drivers/quadrature_encoder.cpp
        drivers/status_led.cpp
        app/control_task.cpp
        app/operator_console.cpp
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_pcnt esp_timer esp_system)
