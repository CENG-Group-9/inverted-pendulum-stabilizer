idf_component_register(
    SRCS
        main.cpp
        motor_driver.cpp
        duty_limiter.cpp
        quadrature_encoder.cpp
        shaft_tracker.cpp
        pendulum_angle_tracker.cpp
        safety_monitor.cpp
        control_supervisor.cpp
        control_core.cpp
        state_feedback_controller.cpp
        sweep_controller.cpp
        jog_controller.cpp
        control_task.cpp
        operator_console.cpp
        status_led.cpp
    PRIV_REQUIRES esp_driver_pcnt esp_timer esp_system)
