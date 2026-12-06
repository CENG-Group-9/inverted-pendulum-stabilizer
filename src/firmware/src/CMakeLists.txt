# Kaynaklar üç ana parçaya göre klasörlenmiştir: state/, motor/, communication/
idf_component_register(
    SRCS
        main.cpp
        status_led.cpp
        # State Controller ve state stream
        state/quadrature_encoder.cpp
        state/shaft_tracker.cpp
        state/pendulum_angle_tracker.cpp
        state/safety_monitor.cpp
        state/control_supervisor.cpp
        state/control_core.cpp
        state/state_feedback_controller.cpp
        state/sweep_controller.cpp
        state/jog_controller.cpp
        state/state_stream.cpp
        state/state_controller.cpp
        # Motor Controller
        motor/motor_driver.cpp
        motor/duty_limiter.cpp
        motor/motor_command.cpp
        motor/motor_controller.cpp
        # Communication Controller
        communication/wire_protocol.cpp
        communication/communication_controller.cpp
        communication/pc_serial_link.cpp
        communication/mobile_websocket_link.cpp
        communication/operator_console.cpp
    INCLUDE_DIRS . state motor communication
    PRIV_REQUIRES esp_driver_pcnt esp_timer esp_system esp_wifi esp_netif esp_event nvs_flash esp_http_server)
