#pragma once
#include <cstddef>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor.h"
#include "MotorController.h"
#include "esp_log.h"
#include "TelemetryBuffer.h"
#include "esp_timer.h"
#include <atomic>
class TaskManager {
public:

    explicit TaskManager(MotorController& controller) : controller_(controller) {}
    esp_err_t begin();
    size_t drainSamples(PIDSample* destination, size_t max_count);
    MotorController& getController();
    void PIDsend(bool enable);
private:
    std::atomic<bool> pid_send_en_{false};
    TaskHandle_t xPIDTaskHandle_ = nullptr;
    portMUX_TYPE snapshot_mux_ = portMUX_INITIALIZER_UNLOCKED;
    portMUX_TYPE pid_buffer_lock_ = portMUX_INITIALIZER_UNLOCKED;
    RingBuffer pid_buffer_;
    MotorController& controller_;
    void pidLoop();
    static void pidTaskTrampoline(void* parameter);
};
