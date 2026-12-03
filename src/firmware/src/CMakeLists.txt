idf_component_register(
    SRCS main.cpp motor_driver.cpp duty_limiter.cpp quadrature_encoder.cpp shaft_tracker.cpp safety_monitor.cpp
    PRIV_REQUIRES esp_driver_pcnt esp_timer)
