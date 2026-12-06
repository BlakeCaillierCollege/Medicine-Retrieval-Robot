#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <atomic>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_http_server.h"
#include "pins.hpp"

struct pose;
/// @brief PID sample structure for telemetry
#pragma pack(push, 1)
struct PIDSample {
    uint32_t sequence;
    uint8_t motor_id; // 0 = left, 1 = right
    int16_t error;
    int16_t derivative;
    int16_t integral;
};
#pragma pack(pop)
static_assert(sizeof(PIDSample) == 11, "Sample size mismatch");
/// @brief Gyroscope sample structure for telemetry
#pragma pack(push, 1)
struct gyroSample {
    float x_dps;
    float y_dps;
    float z_dps;
};
#pragma pack(pop)
static_assert(sizeof(gyroSample) == 12, "Sample size mismatch");
/// @brief Accelerometer sample structure for telemetry
#pragma pack(push, 1)
struct accelSample {
    float x_g;
    float y_g;
    float z_g;
};
#pragma pack(pop)
static_assert(sizeof(accelSample) == 12, "Sample size mismatch");


template <typename Sample>
struct RingBuffer {
    static constexpr size_t capacity = 256;
    Sample samples[capacity]{};

    void push(const Sample& sample) {
        samples[next] = sample;
        next = (next + 1) % capacity;
        if (count < capacity) ++count;
    }

    size_t drain(Sample* destination, size_t max_count) {
        const size_t drained = count < max_count ? count : max_count;
        size_t oldest = (next + capacity - count) % capacity;
        for (size_t i = 0; i < drained; ++i) {
            destination[i] = samples[oldest];
            oldest = (oldest + 1) % capacity;
        }
        count -= drained;
        return drained;
    }

    size_t next = 0;
    size_t count = 0;
};


enum class TelemetryStream : uint8_t { Pid, Accelerometer, Gyroscope };

class Telemetry {
public:
    /**
     * @brief for selecting one of the graphing telemetry streams
     * @param telemetry_type The type of telemetry stream to select
     * @details "pid" for PID telemetry, "accelerometer" for accelerometer telemetry, and "gyroscope" for gyroscope telemetry.
     * @return whether selection was successul
     */
    bool selectStream(const char* telemetry_type);
    void setEnabled(bool enabled) { enabled_.store(enabled, std::memory_order_relaxed); }
    TelemetryStream selectedStream() const { return selected_.load(std::memory_order_relaxed); }
    bool pidEnabled() const {
        return enabled_.load(std::memory_order_relaxed) && selectedStream() == TelemetryStream::Pid;
    }
    bool accelerometerEnabled() const {
        return enabled_.load(std::memory_order_relaxed) && selectedStream() == TelemetryStream::Accelerometer;
    }
    bool gyroscopeEnabled() const {
        return enabled_.load(std::memory_order_relaxed) && selectedStream() == TelemetryStream::Gyroscope;
    }

    esp_err_t storePIDValue(const PIDSample& sample);
    size_t drainPIDValues(PIDSample* destination, size_t max_count);
    esp_err_t storeImuSample(const mpu_sample_t& sample);
    size_t drainAccelerometerValues(accelSample* destination, size_t max_count);
    size_t drainGyroscopeValues(gyroSample* destination, size_t max_count);

    void setWebSocketServer(httpd_handle_t server) {
        ws_transfer_.server.store(server, std::memory_order_release);
    }
    void setWebSocketClientFd(int fd) {
        ws_transfer_.fd.store(fd, std::memory_order_relaxed);
        web_sending_enabled_.store(fd >= 0, std::memory_order_release);
    }
    bool webSendingEnabled() const {
        return web_sending_enabled_.load(std::memory_order_acquire);
    }
    esp_err_t sendWebSocketPose(const pose& current_pose);

private:
    struct WebSocketTransfer {
        Telemetry* owner = nullptr;
        std::atomic<httpd_handle_t> server{nullptr};
        std::atomic<int> fd{-1};
        size_t len = 0;
        std::array<char, 128> payload{};
    };
    static void webSocketSendCallback(void* arg);
    esp_err_t queueWebSocketMessage(const char* message, size_t length);

    // States of the telemetry system
    std::atomic<TelemetryStream> selected_{TelemetryStream::Pid};
    std::atomic<bool> enabled_{false};

    // Buffers and protection for telemetry data
    RingBuffer<PIDSample> pid_buffer_;
    SemaphoreHandle_t pid_buffer_lock_ = xSemaphoreCreateMutex();
    RingBuffer<gyroSample> gyro_buffer_;
    SemaphoreHandle_t gyro_buffer_lock_ = xSemaphoreCreateMutex();
    RingBuffer<accelSample> accel_buffer_;
    SemaphoreHandle_t accel_buffer_lock_ = xSemaphoreCreateMutex();

    std::atomic<bool> web_sending_enabled_{false};
    std::atomic<bool> ws_tx_busy_{false};
    WebSocketTransfer ws_transfer_{};
};
