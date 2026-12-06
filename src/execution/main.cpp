#include "nvs_flash.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "MotorController.hpp"
#include "TaskManager.hpp"
#include "motor.hpp"
#include "pins.hpp"
#include "server.hpp"
#include "wifi.hpp"

#include <fstream>
#include "esp_spiffs.h"
#include "esp_log.h"

static const char *TAG = "CSV_EXPORT";

void write_csv_example() {
    // 1. Configure and mount SPIFFS
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,
        .max_files = 5,
        .format_if_mount_failed = true
    };
    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SPIFFS (%s)", esp_err_to_name(ret));
        return;
    }

    // 2. Write CSV using standard C++ ofstream with the /spiffs prefix
    std::ofstream file("/spiffs/data.csv");
    if (!file.is_open()) {
        ESP_LOGE(TAG, "Failed to open file for writing");
        return;
    }

    file << "Timestamp,Setpoint,Measured,Output\n";
    file << "100,150.0,148.2,0.75\n";
    file.close();

    ESP_LOGI(TAG, "CSV saved successfully");
    esp_vfs_spiffs_unregister(NULL);
}

namespace {
void initializeNvs() {
    esp_err_t err = nvs_flash_init();
    // If the NVS partition was truncated or updated, erase and re-init
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}
}  // namespace

extern "C" void app_main() {
    // hardware initialization
    initializeMotorOutputs();
    initializeNvs();
    for (;;) {
        const esp_err_t mpu_status = initializeImu();
        if (mpu_status == ESP_OK) {
            break;
        }
        ESP_LOGW("MPU6050", "Initialization failed: %s; retrying in 1 second",
                 esp_err_to_name(mpu_status));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // create object instances for the encoders, motors, and motor controller
    static pcnt_unit_handle_t left_encoder = initializeEncoder(hardware::ENCODER_A);
    static pcnt_unit_handle_t right_encoder = initializeEncoder(hardware::ENCODER_B);
    static Motor left_motor(hardware::AIN1, hardware::AIN2, hardware::chanA, left_encoder, "motor1");
    static Motor right_motor(hardware::BIN1, hardware::BIN2, hardware::chanB, right_encoder, "motor2");
    static MotorController controller(left_motor, right_motor);

    // Set the fixed PID gains for each motor.
    controller.getLeftMotor().setGains(1.0f, 5.0f, 0.00f);
    controller.getRightMotor().setGains(1.0f, 5.0f, 0.00f);

    // initialize the task manager and give it access to the motor controller
    static TaskManager task_manager(controller);
    if (task_manager.startTasks() != ESP_OK) {
        // TODO: Report task startup failure through a device status indicator.
        return;
    }
    // WiFi initialization and web server start
    static WiFiManager wifi_manager(wifi::ssid, wifi::password, wifi::TAG);
    if (wifi_manager.start()) {
        startControlServer(&task_manager);
    }
    write_csv_example(); // Call the CSV writing function
}
