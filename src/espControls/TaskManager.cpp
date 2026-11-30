#include "TaskManager.hpp"

#include <cstdio>

#include "esp_log.h"
#include "esp_timer.h"


MotorController& TaskManager::getController() {
    return controller_;
}
// ==================================

// Trampoline functions

// ==================================
void TaskManager::pidTaskTrampoline(void* parameter) {
    taskTrampoline<&TaskManager::pidLoop>(parameter);
}

void TaskManager::webTelemetryTaskTrampoline(void* parameter) {
    taskTrampoline<&TaskManager::updateWebTelemetry>(parameter);
}

// ==================================

// Helper functions

// ==================================
void TaskManager::PIDsend(bool enable) {
    controller_.getLeftMotor().setPIDSend(enable);
    controller_.getRightMotor().setPIDSend(enable);
}

size_t TaskManager::drainSamples(PIDSample* destination, size_t max_count) {
    portENTER_CRITICAL(&pid_buffer_lock_);
    const size_t drained = pid_buffer_.drain(destination, max_count);
    portEXIT_CRITICAL(&pid_buffer_lock_);
    return drained;
}

void TaskManager::wsSendWorkCallback(void* arg) {
    auto* transfer = static_cast<WsTextTransfer*>(arg);

    int fd = transfer->fd.load(std::memory_order_relaxed);
    httpd_handle_t hd = transfer->hd.load(std::memory_order_acquire);
    if (fd >= 0 && hd != nullptr) {
        httpd_ws_frame_t ws_pkt = {};
        ws_pkt.final = true;
        ws_pkt.fragmented = false;
        ws_pkt.type = HTTPD_WS_TYPE_TEXT; // Sending JSON text
        ws_pkt.payload = reinterpret_cast<uint8_t*>(transfer->payload.data()); // Use transfer->payload if it's a raw char array
        ws_pkt.len = transfer->len;

        esp_err_t ret = httpd_ws_send_frame_async(hd, fd, &ws_pkt);
        if (ret != ESP_OK) {
            ESP_LOGW("TaskManager", "WebSocket telemetry send failed: %s", esp_err_to_name(ret));
        }
    }

    transfer->self->ws_tx_busy_.store(false, std::memory_order_release);
}
// ==================================

// Tasks

// ==================================
void TaskManager::updateWebTelemetry() {
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t frequency = pdMS_TO_TICKS(100); // 100 ms
    pose current_pose;
    ws_tx_buf_.self = this;
    if (pose_mutex_ == nullptr) {
        ESP_LOGE("TaskManager", "Pose mutex not initialized. Web telemetry task cannot run.");
        return;
    }
    for (;;) {
        vTaskDelayUntil(&last_wake, frequency);
        int fd = ws_tx_buf_.fd.load(std::memory_order_relaxed);
        httpd_handle_t hd = ws_tx_buf_.hd.load(std::memory_order_acquire);
        if (fd >= 0 && hd != nullptr && !ws_tx_busy_.exchange(true, std::memory_order_acquire)) {
            if (xSemaphoreTake(pose_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
                current_pose = controller_.getPose();
                xSemaphoreGive(pose_mutex_);
            } else {
                ws_tx_busy_.store(false, std::memory_order_release);
                continue; // Skip this iteration if we couldn't get the mutex
            }
            int written = std::snprintf(
            ws_tx_buf_.payload.data(),
            ws_tx_buf_.payload.size(),
            "{\"x\":%.2f,\"y\":%.2f,\"t\":%.2f,\"a\":%.2f,\"l\":%.2f}",
            current_pose.x,
            current_pose.y,
            current_pose.theta,
            current_pose.angular_velocity,
            current_pose.linear_velocity
            );
            if (written >= 0 && written < static_cast<int>(ws_tx_buf_.payload.size())) {
                ws_tx_buf_.len = static_cast<size_t>(written);
                const esp_err_t queued = httpd_queue_work(
                    hd, &TaskManager::wsSendWorkCallback, &ws_tx_buf_);
                if (queued != ESP_OK) {
                    ESP_LOGW("TaskManager", "Could not queue WebSocket telemetry: %s",
                             esp_err_to_name(queued));
                    ws_tx_busy_.store(false, std::memory_order_release);
                }

            } else {
                ws_tx_busy_.store(false, std::memory_order_release);
            }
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
    int left_count;
    int right_count;
    int left_delta;
    int right_delta;

    // Calibration can reset the hardware counters after Motor construction.
    pcnt_unit_get_count(controller_.getLeftMotor().getEncoder(), &left_count);
    pcnt_unit_get_count(controller_.getRightMotor().getEncoder(), &right_count);
    controller_.getLeftMotor().setLastCount(left_count);
    controller_.getRightMotor().setLastCount(right_count);

    for (;;) {
        // get the current time and encoder counts
        int64_t start_time = esp_timer_get_time();
        pcnt_unit_get_count(controller_.getLeftMotor().getEncoder(), &left_count);
        pcnt_unit_get_count(controller_.getRightMotor().getEncoder(), &right_count);

        // find the change in encoder counts since the last loop iteration
        left_delta = left_count - controller_.getLeftMotor().getLastCount();
        right_delta = right_count - controller_.getRightMotor().getLastCount();

        // store the current counts for the next iteration
        controller_.getLeftMotor().setLastCount(left_count);
        controller_.getRightMotor().setLastCount(right_count);

        // Rebase before the hardware counter reaches its +/-32767 limit.
        if (left_count > 30000 || left_count < -30000) {
            pcnt_unit_clear_count(controller_.getLeftMotor().getEncoder());
            controller_.getLeftMotor().setLastCount(0);
        }
        if (right_count > 30000 || right_count < -30000) {
            pcnt_unit_clear_count(controller_.getRightMotor().getEncoder());
            controller_.getRightMotor().setLastCount(0);
        }

        // perform and apply the PID calculations
        dt = static_cast<float>(start_time - previous_time) / 1'000'000.0f; // Convert microseconds to seconds
        previous_time = start_time;
        controller_.applyCommand();
        const uint32_t sequence = static_cast<uint32_t>(last_wake - first_tick);
        controller_.getLeftMotor().update(dt, left_delta, sequence);
        controller_.getRightMotor().update(dt, right_delta, sequence);
        if (xSemaphoreTake(pose_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
            controller_.updatePose(dt);
            xSemaphoreGive(pose_mutex_);
        }

        // wait until the next task time
        vTaskDelayUntil(&last_wake, frequency);
    }
}

esp_err_t TaskManager::begin() {
    if (xPIDTaskHandle_ != nullptr) return ESP_OK;
    if (pose_mutex_ == nullptr) {
        ESP_LOGE("TaskManager", "Failed to create pose mutex");
        return ESP_ERR_NO_MEM;
    }
    const BaseType_t result = xTaskCreate(
        pidTaskTrampoline,
        "PID_Loop",
        4096,
        this,
        3,
        &xPIDTaskHandle_
    );
    const BaseType_t web_result = xTaskCreate(
        webTelemetryTaskTrampoline,
        "Web_Telemetry",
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
    return ESP_OK;
}
