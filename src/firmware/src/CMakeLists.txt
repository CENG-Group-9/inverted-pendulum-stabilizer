# Kaynaklar üç ana parçaya göre klasörlenmiştir: state/, motor/, communication/
idf_component_register(
    SRCS
        main.cpp
        # State Controller: ölçüm, güvenlik, denetleyiciler, kontrol çekirdeği, görev ve state stream
        state/state_estimation.cpp
        state/safety.cpp
        state/controllers.cpp
        state/control_core.cpp
        state/state_controller.cpp
        # Motor Controller: duty sınırlama ve bekçi, BTS7960 sürücüsü ve görev
        motor/motor_control.cpp
        motor/motor_controller.cpp
        # Communication Controller: protokol, PC/mobil bağlantıları ve görev; bench konsolu
        communication/wire_protocol.cpp
        communication/communication_controller.cpp
        communication/operator_console.cpp
    INCLUDE_DIRS . state motor communication
    PRIV_REQUIRES esp_driver_pcnt esp_timer esp_system esp_wifi esp_netif esp_event nvs_flash esp_http_server)
