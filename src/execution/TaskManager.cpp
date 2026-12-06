#include "TaskManager.hpp"

#include <algorithm>
#include <cmath>


// ==================================

// Data handoff helper functions

// ==================================
int16_t fixedMilli(float value) {
    if (!std::isfinite(value)) return 0;
    return static_cast<int16_t>(std::clamp(value * 1000.0f, -32768.0f, 32767.0f));
}

PIDSample makePidSample(uint32_t sequence, uint8_t motor_id, const pid_error_t& result) {
    return {sequence, motor_id, fixedMilli(result.error),
            fixedMilli(result.derivative), fixedMilli(result.integral)};
}
// ==================================

// Trampoline functions

// ==================================
void TaskManager::pidTaskTrampoline(void* parameter) {
    taskTrampoline<&TaskManager::pidLoop>(parameter);
}

void TaskManager::TelemetryTaskTrampoline(void* parameter) {
    taskTrampoline<&TaskManager::TelemetryLoop>(parameter);
}
// ==================================

// Tasks

// ==================================
void TaskManager::TelemetryLoop() {
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t frequency = pdMS_TO_TICKS(100); // 100 ms
    for (;;) {
        vTaskDelayUntil(&last_wake, frequency);
        if (telemetry_.webSendingEnabled()) {
            telemetry_.sendWebSocketPose(controller_.getPose());
        }
    }
}

void TaskManager::pidLoop() {
    // == freeRTOS task timer variables ==
    TickType_t first_tick = xTaskGetTickCount();
    TickType_t last_wake = first_tick;
    const TickType_t frequency = pdMS_TO_TICKS(20); // 20 ms
    
    // == variables to be used in calculations ==
    int64_t previous_time = esp_timer_get_time();
    float dt;
    int left_delta;
    int right_delta;

    // Calibration can reset the hardware counters after Motor construction.
    controller_.getLeftMotor().syncEncoderCount();
    controller_.getRightMotor().syncEncoderCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, frequency);

        // get the current time and encoder counts
        int64_t start_time = esp_timer_get_time();
        dt = static_cast<float>(start_time - previous_time) / 1'000'000.0f; // Convert microseconds to seconds
        left_delta = controller_.getLeftMotor().calculateEncoderDelta();
        right_delta = controller_.getRightMotor().calculateEncoderDelta();
        previous_time = start_time;
        controller_.applyVelocityCommand();

        const uint32_t sequence = static_cast<uint32_t>(last_wake - first_tick);
        const pid_error_t left = controller_.getLeftMotor().updateSpeed(dt, left_delta);
        const pid_error_t right = controller_.getRightMotor().updateSpeed(dt, right_delta);
        controller_.calculatePose(dt);

        PIDSample left_sample = makePidSample(sequence, 0, left);
        PIDSample right_sample = makePidSample(sequence, 1, right);
        if (telemetry_.pidEnabled()) {
            telemetry_.storePIDValue(left_sample);
            telemetry_.storePIDValue(right_sample);
        }
    }
}

void TaskManager::accelerometerLoop() {
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t frequency = pdMS_TO_TICKS(50);
    mpu_sample_t sample{};
    for (;;) {
        vTaskDelayUntil(&last_wake, frequency);
        const esp_err_t result = readImuSample(sample);
        if (result != ESP_OK) {
            ESP_LOGW("TaskManager", "Failed to read MPU: %s", esp_err_to_name(result));
            continue;
        }
        telemetry_.storeImuSample(sample);
    }
}

// ==================================

// Initialization

// ==================================
esp_err_t TaskManager::startTasks() {
    if (xPIDTaskHandle_ != nullptr) return ESP_OK;
    const BaseType_t result = xTaskCreate(
        pidTaskTrampoline,
        "PID_Loop",
        4096,
        this,
        3,
        &xPIDTaskHandle_
    );
    const BaseType_t web_result = xTaskCreate(
        TelemetryTaskTrampoline,
        "Web_Telemetry",
        4096,
        this,
        1,
        nullptr
    );
    const BaseType_t accel_result = xTaskCreate(
        taskTrampoline<&TaskManager::accelerometerLoop>,
        "Accelerometer_Loop",
        4096,
        this,
        2,
        nullptr
    );
    if (result != pdPASS) {
        ESP_LOGE("TaskManager", "Failed to create PID control task");
        return ESP_ERR_NO_MEM;
    }
    if (web_result != pdPASS) {
        ESP_LOGE("TaskManager", "Failed to create web telemetry task");
        return ESP_ERR_NO_MEM;
    }
    if (accel_result != pdPASS) {
        ESP_LOGE("TaskManager", "Failed to create accelerometer task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
