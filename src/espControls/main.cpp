#include "nvs_flash.h"

#include "MotorController.hpp"
#include "TaskManager.hpp"
#include "motor.hpp"
#include "pins.hpp"
#include "server.hpp"
#include "wifi.hpp"
void initNVS();

extern "C" void app_main() {
    // hardware initialization
    initPins();
    initNVS();

    // create object instances for the encoders, motors, and motor controller
    static pcnt_unit_handle_t left_encoder = configure_encoder(hardware::ENCODER_A);
    static pcnt_unit_handle_t right_encoder = configure_encoder(hardware::ENCODER_B);
    static Motor left_motor(hardware::AIN1, hardware::AIN2, hardware::chanA, left_encoder, "motor1");
    static Motor right_motor(hardware::BIN1, hardware::BIN2, hardware::chanB, right_encoder, "motor2");
    static MotorController controller(left_motor, right_motor);

    // set the PID gains for each motor 
    // these values were optimized using the PID tuning python script
    controller.getLeftMotor().setGains(1.0f, 5.0f, 0.00f);
    controller.getRightMotor().setGains(2.0f, 2.0f, 0.00f);

    // initialize the task manager and give it access to the motor controller
    static TaskManager task_manager(controller);
    if (task_manager.begin() != ESP_OK) {
        // TODO: Report task startup failure through a device status indicator.
        return;
    }
    // WiFi initialization and web server start
    static WiFiManager wifi_manager(wifi::ssid, wifi::password, wifi::TAG);
    if (wifi_manager.wifi_init()) {
        start_webserver(&task_manager);
    }
}

void initNVS() {
    esp_err_t err = nvs_flash_init();
    // If the NVS partition was truncated or updated, erase and re-init
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}
