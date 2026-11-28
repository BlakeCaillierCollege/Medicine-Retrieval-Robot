#include "MotorController.h"
#include "motor.h"
#include "pins.h"
#include "wifi.h"
#include "server.h"
#include "esp_log.h"
#include "TaskManager.h"
void initNVS();

extern "C" void app_main() {
    // hardware initialization
    initPins();
    initNVS();
    pcnt_unit_handle_t left_encoder = configure_encoder(hardware::ENCODER_A);
    pcnt_unit_handle_t right_encoder = configure_encoder(hardware::ENCODER_B);
    static Motor left_motor(hardware::AIN1, hardware::AIN2, hardware::chanA, left_encoder, "motor1");
    static Motor right_motor(hardware::BIN1, hardware::BIN2, hardware::chanB, right_encoder, "motor2");
    static MotorController controller(left_motor, right_motor);
    controller.begin(false); // false means don't force calibration on startup
    controller.getLeftMotor().setGains(1.0f, 1.0f, 0.00f);
    controller.getRightMotor().setGains(1.0f, 5.0f, 0.00f);
    float left_ratio = controller.getLeftMotor().getSpeedRatio();
    float right_ratio = controller.getRightMotor().getSpeedRatio();
    ESP_LOGI("motor_cal", "Left motor speed ratio: %f rev/s per duty unit", left_ratio);
    ESP_LOGI("motor_cal", "Right motor speed ratio: %f rev/s per duty unit", right_ratio);
    static TaskManager task_manager(controller);
    if (task_manager.begin() != ESP_OK) {
        // TODO: Report task startup failure through a device status indicator.
        return;
    }
    // WiFi initialization and web server start
    static WiFiManager wifiManager(wifi::ssid, wifi::password, wifi::TAG);
    if (wifiManager.wifi_init()) {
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
