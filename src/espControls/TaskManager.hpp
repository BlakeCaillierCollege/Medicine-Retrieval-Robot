#pragma once
#include <array>
#include <atomic>
#include <cstddef>

#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "MotorController.hpp"
#include "TelemetryBuffer.hpp"
#include "motor.hpp"
class TaskManager;

struct WsTextTransfer {
    TaskManager* self = nullptr;
    std::atomic<httpd_handle_t> hd{nullptr};
    std::atomic<int> fd{-1}; // Must default to -1, NOT 0!
    size_t len = 0;
    std::array<char, 128> payload{};
};

class TaskManager {
public:
    explicit TaskManager(MotorController& controller) : controller_(controller) {
        controller_.getLeftMotor().setPIDTelemetry(&pid_buffer_, &pid_buffer_lock_, 0);
        controller_.getRightMotor().setPIDTelemetry(&pid_buffer_, &pid_buffer_lock_, 1);
    }
    esp_err_t begin();
    size_t drainSamples(PIDSample* destination, size_t max_count);
    MotorController& getController();
    void PIDsend(bool enable);
    void updateWebTelemetry();
    void setServerHandle(httpd_handle_t hd) { ws_tx_buf_.hd.store(hd, std::memory_order_release); }
    void setWsClientFd(int fd) { ws_tx_buf_.fd.store(fd, std::memory_order_relaxed); }
private:
    TaskHandle_t xPIDTaskHandle_ = nullptr;
    portMUX_TYPE pid_buffer_lock_ = portMUX_INITIALIZER_UNLOCKED;
    RingBuffer pid_buffer_;
    SemaphoreHandle_t pose_mutex_ = xSemaphoreCreateMutex();
    MotorController& controller_;
    void pidLoop();
    template <void (TaskManager::*Task)()>
    static void taskTrampoline(void* parameter) {
        (static_cast<TaskManager*>(parameter)->*Task)();
    }
    static void pidTaskTrampoline(void* parameter);
    static void webTelemetryTaskTrampoline(void* parameter);
    static void wsSendWorkCallback(void* arg);
    std::atomic<bool> ws_tx_busy_{false};
    WsTextTransfer ws_tx_buf_{};
};
