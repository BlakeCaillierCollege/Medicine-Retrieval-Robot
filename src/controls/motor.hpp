#pragma once
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <thread>
#include "esp_log.h"
#include "pins.hpp"

#define PI 3.1415

struct pid_error_t {
    float error = 0.0f;
    float integral = 0.0f;
    float derivative = 0.0f;
    float relative_error = 0.0f;
};

/**
 * @brief This is a driver for an individual motor
 */
class Motor {
public:
    /**
     * @brief Constructs a Motor object with the specified hardware configuration and physical parameters.
     * @param pinA GPIO pin for motor input A
     * @param pinB GPIO pin for motor input B
     * @param chanPWM LEDC channel for PWM control
     * @param encoder Pulse counter handle for the motor's encoder
     * @param nvs_key Key used for storing calibration data in NVS
     */
    Motor(gpio_num_t pinA, gpio_num_t pinB, ledc_channel_t chanPWM,
          pcnt_unit_handle_t& encoder, const char* nvs_key);

    /**
     * @brief Sets the target speed for the motor in meters per second.
     * @param speed Target speed in m/s. Positive values indicate forward motion, negative values indicate reverse motion.
     */
    void setTargetSpeed(float speed);

    /**
     * @brief Updates the motor's state based on the elapsed time and encoder counts.
     * @param dt Time elapsed since the last update in seconds.
     * @param count Encoder counts since the last update.
     */
    pid_error_t updateSpeed(float dt, int count);
    int calculateEncoderDelta();
    void syncEncoderCount();

    void stop();

    // Speed control
    /**
     * @brief Sets the PID gains for the motor's speed control.
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain (optional, default is 0.0f)
     */
    void setGains(float kp, float ki, float kd = 0.0f);
    void resetPID();

    // Calibration stored in NVS
    /// @brief saves the current speed ratio in nvs
    void saveSpeedCalibration();
    /// @brief loads the current speed ratio from nvs
    bool loadSpeedCalibration();
    /// @brief calculates a new speed ratio (rpm / duty)
    void calibrateSpeedRatio();
  
    // Current motor state
    /// @brief Getter for the set target speed in m/s
    float getTargetSpeed() const { return target_speed_; }
    /// @brief Getter for the current measured speed from encoders
    float getMeasuredSpeed() const { return measured_speed_; }
    /// @brief Getter for the speed ratio of rpm / duty
    float getSpeedRatio() const { return rev_s_per_duty_; }
private:
    void setDirection(bool forward);
    float speedToPwmDuty(float speed) const;

    // Hardware handles
    gpio_num_t pinA_;
    gpio_num_t pinB_;
    ledc_channel_t chanPWM_;
    pcnt_unit_handle_t encoder_handle_;
    const char* nvs_key_;

    // Physical constants
    float wheel_circumference_;
    float rev_s_per_duty_ = 0.0f; // (rev/s) per duty unit
    const float max_duty_ = static_cast<float>((1 << pwmconfigs::DUTY_RES) - 1);

    // State variables
    bool is_forward_ = true;
    float target_speed_ = 0.0f;
    float measured_speed_ = 0.0f;

    // Encoder and PID state
    float last_error_ = 0.0f;
    float last_measured_speed_ = 0.0f;
    float integral_ = 0.0f;
    int last_encoder_count_ = 0;

    // PID gains (output is in duty cycle units)
    float kp_ = 0.0f;
    float ki_ = 0.0f;
    float kd_ = 0.0f;
};
