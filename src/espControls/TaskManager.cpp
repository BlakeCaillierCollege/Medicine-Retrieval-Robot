#include "TaskManager.h"


MotorController& TaskManager::getController() {
    return controller_;
}

void TaskManager::pidTaskTrampoline(void* parameter) {
    static_cast<TaskManager*>(parameter)->pidLoop();
}
void TaskManager::PIDsend(bool enable) {
    this->pid_send_en_.store(enable, std::memory_order_relaxed);
}
void TaskManager::pidLoop() {

    // == freeRTOS task timer variables ==
    TickType_t first_tick = xTaskGetTickCount();
    TickType_t last_wake = first_tick;
    const TickType_t frequency = pdMS_TO_TICKS(20); // 20 ms

    // == variables to be used in calculations ==
    int64_t previous_time = esp_timer_get_time();
    float dt;
    PIDSample sample;
    int left_count;
    int right_count;
    float left_pid_data[3]; // error, integral, derivative
    float right_pid_data[3]; // error, integral, derivative

    for (;;) {
        // == get and clear the encoder counts, ==
        // == as well as resetting the timer for the next reading == 
        portENTER_CRITICAL(&snapshot_mux_);
        int64_t start_time = esp_timer_get_time();
        pcnt_unit_get_count(controller_.getLeftMotor().getEncoder(), &left_count);
        pcnt_unit_get_count(controller_.getRightMotor().getEncoder(), &right_count);
        portEXIT_CRITICAL(&snapshot_mux_);
        pcnt_unit_clear_count(controller_.getLeftMotor().getEncoder());
        pcnt_unit_clear_count(controller_.getRightMotor().getEncoder());

        // == perform and apply the PID calculations ==
        dt = static_cast<float>(start_time - previous_time) / 1'000'000.0f; // Convert microseconds to seconds
        previous_time = start_time;
        controller_.getLeftMotor().update(dt, left_count, left_pid_data);
        controller_.getRightMotor().update(dt, right_count, right_pid_data);
        controller_.updateOdometry(dt);
        // == add the data into the buffer sample to be sent over wifi ==
        /// @note Only performed if the PID telemtry is enabled (done throught http request)
        if (this->pid_send_en_.load(std::memory_order_relaxed)) {
            // == add the data into the buffer sample to be sent over wifi ==
            sample.sequence = static_cast<uint32_t>(last_wake - first_tick); // ticks since task start
            sample.left_error = static_cast<int16_t>(left_pid_data[0] * 1000); // Convert to mm/s
            sample.left_derivative = static_cast<int16_t>(left_pid_data[2] * 1000); // Convert to mm/s^2
            sample.left_integral = static_cast<int16_t>(left_pid_data[1] * 1000); // Convert to mm
            sample.right_error = static_cast<int16_t>(right_pid_data[0] * 1000); // Convert to mm/s
            sample.right_derivative = static_cast<int16_t>(right_pid_data[2] * 1000); // Convert to mm/s^2
            sample.right_integral = static_cast<int16_t>(right_pid_data[1] * 1000); // Convert to mm
            // == safely push the sample to the circular buffer ==
            portENTER_CRITICAL(&pid_buffer_lock_);
            pid_buffer_.push(sample);
            portEXIT_CRITICAL(&pid_buffer_lock_);
        }

        // wait until the next task time
        vTaskDelayUntil(&last_wake, frequency);
    }
}

size_t TaskManager::drainSamples(PIDSample* destination, size_t max_count) {
    portENTER_CRITICAL(&pid_buffer_lock_);
    const size_t drained = pid_buffer_.drain(destination, max_count);
    portEXIT_CRITICAL(&pid_buffer_lock_);
    return drained;
}

esp_err_t TaskManager::begin() {
    if (xPIDTaskHandle_ != nullptr) return ESP_OK;
    const BaseType_t result = xTaskCreate(
        pidTaskTrampoline,
        "PID_Loop",
        4096,
        this,
        3,
        &xPIDTaskHandle_
    );
    if (result != pdPASS) {
        ESP_LOGE("TaskManager", "Failed to create PID control task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
