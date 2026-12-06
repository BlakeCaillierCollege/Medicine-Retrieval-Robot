#include "telemetryClass.hpp"

#include <cstdio>

#include "MotorController.hpp"


bool Telemetry::selectStream(const char* telemetry_type) {
    TelemetryStream stream;
    if (telemetry_type == nullptr) return false;
    if (std::strcmp(telemetry_type, "pid") == 0) {
        stream = TelemetryStream::Pid;
    } else if (std::strcmp(telemetry_type, "accelerometer") == 0) {
        stream = TelemetryStream::Accelerometer;
    } else if (std::strcmp(telemetry_type, "gyroscope") == 0) {
        stream = TelemetryStream::Gyroscope;
    } else {
        return false;
    }
    enabled_.store(false, std::memory_order_relaxed);
    selected_.store(stream, std::memory_order_relaxed);
    return true;
}

// =================================

// PID telemetry storage and retrieval

// =================================
esp_err_t Telemetry::storePIDValue(const PIDSample& sample) {
    if (pid_buffer_lock_ == nullptr) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(pid_buffer_lock_, 0) != pdTRUE) return ESP_ERR_TIMEOUT;
    pid_buffer_.push(sample);
    xSemaphoreGive(pid_buffer_lock_);
    return ESP_OK;
}

size_t Telemetry::drainPIDValues(PIDSample* destination, size_t max_count) {
    if (pid_buffer_lock_ == nullptr || xSemaphoreTake(pid_buffer_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return 0;
    const size_t count = pid_buffer_.drain(destination, max_count);
    xSemaphoreGive(pid_buffer_lock_);
    return count;
}


// =================================

// IMU telemetry storage and retrieval

// =================================
esp_err_t Telemetry::storeImuSample(const mpu_sample_t& sample) {
    if (accelerometerEnabled() && accel_buffer_lock_ != nullptr &&
        xSemaphoreTake(accel_buffer_lock_, 0) == pdTRUE) {
        accel_buffer_.push({sample.accel_x_g, sample.accel_y_g, sample.accel_z_g});
        xSemaphoreGive(accel_buffer_lock_);
    }
    if (gyroscopeEnabled() && gyro_buffer_lock_ != nullptr &&
        xSemaphoreTake(gyro_buffer_lock_, 0) == pdTRUE) {
        gyro_buffer_.push({sample.gyro_x_dps, sample.gyro_y_dps, sample.gyro_z_dps});
        xSemaphoreGive(gyro_buffer_lock_);
    }
    return ESP_OK;
}

size_t Telemetry::drainAccelerometerValues(accelSample* destination, size_t max_count) {
    if (accel_buffer_lock_ == nullptr || xSemaphoreTake(accel_buffer_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return 0;
    const size_t count = accel_buffer_.drain(destination, max_count);
    xSemaphoreGive(accel_buffer_lock_);
    return count;
}

size_t Telemetry::drainGyroscopeValues(gyroSample* destination, size_t max_count) {
    if (gyro_buffer_lock_ == nullptr || xSemaphoreTake(gyro_buffer_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return 0;
    const size_t count = gyro_buffer_.drain(destination, max_count);
    xSemaphoreGive(gyro_buffer_lock_);
    return count;
}

// =================================

//  Pose telemetry storage and retrieval

// =================================
void Telemetry::webSocketSendCallback(void* arg) {
    auto* transfer = static_cast<WebSocketTransfer*>(arg);
    const int fd = transfer->fd.load(std::memory_order_relaxed);
    const httpd_handle_t server = transfer->server.load(std::memory_order_acquire);
    if (fd >= 0 && server != nullptr && transfer->owner->webSendingEnabled()) {
        httpd_ws_frame_t frame = {};
        frame.final = true;
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = reinterpret_cast<uint8_t*>(transfer->payload.data());
        frame.len = transfer->len;
        const esp_err_t result = httpd_ws_send_frame_async(server, fd, &frame);
        if (result != ESP_OK) {
            ESP_LOGW("Telemetry", "WebSocket send failed: %s", esp_err_to_name(result));
        }
    }
    transfer->owner->ws_tx_busy_.store(false, std::memory_order_release);
}

esp_err_t Telemetry::queueWebSocketMessage(const char* message, size_t length) {
    if (!webSendingEnabled()) return ESP_ERR_INVALID_STATE;
    if (ws_tx_busy_.exchange(true, std::memory_order_acq_rel)) return ESP_ERR_INVALID_STATE;

    const httpd_handle_t server = ws_transfer_.server.load(std::memory_order_acquire);
    const int fd = ws_transfer_.fd.load(std::memory_order_relaxed);
    if (server == nullptr || fd < 0 || !webSendingEnabled()) {
        ws_tx_busy_.store(false, std::memory_order_release);
        return ESP_ERR_INVALID_STATE;
    }

    if (length >= ws_transfer_.payload.size()) {
        ws_tx_busy_.store(false, std::memory_order_release);
        return ESP_ERR_INVALID_SIZE;
    }
    ws_transfer_.owner = this;
    std::memcpy(ws_transfer_.payload.data(), message, length);
    ws_transfer_.len = length;
    const esp_err_t result = httpd_queue_work(server, &Telemetry::webSocketSendCallback,
                                                &ws_transfer_);
    if (result != ESP_OK) {
        ESP_LOGW("Telemetry", "Could not queue WebSocket send: %s", esp_err_to_name(result));
        ws_tx_busy_.store(false, std::memory_order_release);
    }
    return result;
}

esp_err_t Telemetry::sendWebSocketPose(const pose& current_pose) {
    char message[128];
    const int written = std::snprintf(
        message, sizeof(message),
        "{\"x\":%.2f,\"y\":%.2f,\"t\":%.2f,\"a\":%.2f,\"l\":%.2f}",
        current_pose.x, current_pose.y, current_pose.theta,
        current_pose.angular_velocity, current_pose.linear_velocity);
    if (written < 0 || written >= static_cast<int>(sizeof(message))) return ESP_ERR_INVALID_SIZE;
    return queueWebSocketMessage(message, static_cast<size_t>(written));
}
