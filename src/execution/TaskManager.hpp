#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "MotorController.hpp"
#include "motor.hpp"
#include "telemetryClass.hpp"

#include "esp_log.h"
#include "esp_timer.h"
class TaskManager {
public:
    explicit TaskManager(MotorController& controller) : controller_(controller) {}
    esp_err_t startTasks();
    Telemetry& getTelemetry() { return telemetry_; }


    // Web telemetry
    void TelemetryLoop();

    // Motion control
    MotorController& getController() { return controller_; };
private:
    MotorController& controller_;
    TaskHandle_t xPIDTaskHandle_ = nullptr;
    Telemetry telemetry_;
    portMUX_TYPE handoff_lock_ = portMUX_INITIALIZER_UNLOCKED;

    // Task entry points
    void pidLoop();
    void accelerometerLoop();
    template <void (TaskManager::*Task)()>
    static void taskTrampoline(void* parameter) {
        (static_cast<TaskManager*>(parameter)->*Task)();
    }
    static void pidTaskTrampoline(void* parameter);
    static void TelemetryTaskTrampoline(void* parameter);
};
