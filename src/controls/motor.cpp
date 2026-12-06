#include "motor.hpp"
#include "nvs.h"



Motor::Motor(gpio_num_t pinA, gpio_num_t pinB, ledc_channel_t chanPWM,
          pcnt_unit_handle_t& encoder, const char* nvs_key)
    : pinA_(pinA), pinB_(pinB), chanPWM_(chanPWM), encoder_handle_(encoder),
      nvs_key_(nvs_key), wheel_circumference_(hardware::WHEEL_DIAMETER * PI) {
    pcnt_unit_get_count(encoder_handle_, &last_encoder_count_);
}

void Motor::syncEncoderCount() {
    pcnt_unit_get_count(encoder_handle_, &last_encoder_count_);
}

int Motor::calculateEncoderDelta() {
    int count;
    pcnt_unit_get_count(encoder_handle_, &count);
    const int delta = count - last_encoder_count_;
    last_encoder_count_ = count;
    if (count > 30000 || count < -30000) {
        pcnt_unit_clear_count(encoder_handle_);
        last_encoder_count_ = 0;
    }
    return delta;
}

pid_error_t Motor::updateSpeed(float dt, int count) {
    if (dt <= 0.0f) return {};

    // convert counts to revolutions
    float revolutions = static_cast<float>(count) / hardware::OUTPUT_CPR;
    measured_speed_ = (revolutions * wheel_circumference_) / dt;

    // entirely stop the motors if the target speed is set to 0
    if (target_speed_ == 0.0f) {
        stop();
        return {};
    }

    // calculate the new error
    float error = target_speed_ - measured_speed_;

    // Clamp integral so it cannot exceed max duty cycle (prevents windup)
    if (ki_ > 0.0f) {
        float max_integral = max_duty_ / ki_;
        integral_ = std::clamp(integral_ + 0.5f * (error + last_error_) * dt, -max_integral, max_integral);
    }
    // set up for next measurement
    last_error_ = error;

    // Derivative on measurement (avoids derivative kick on sudden speed changes)
    float derivative = -(measured_speed_ - last_measured_speed_) / dt;
    last_measured_speed_ = measured_speed_;

    // calculate total duty
    float ff_speed = target_speed_;
    float pid_speed = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    float total_duty = speedToPwmDuty(ff_speed + pid_speed);

    // Apply the new direction and speed
    setDirection(total_duty >= 0.0f);
    setPwmDuty(chanPWM_, std::abs(total_duty));
    return {error, integral_, derivative, error / target_speed_};
}

void Motor::calibrateSpeedRatio() {
    setDirection(true);
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_xy = 0.0f;
    float sum_xx = 0.0f;
    size_t valid_samples = 0;
    const size_t n = 50;
    int max_duty = (1 << pwmconfigs::DUTY_RES) - 1;
    int step = max_duty / n;
    int counts = 0;
    int max_abs_counts = 0;

    for (size_t i = 1; i <= n; i++) {
        int duty = step * i;
        setPwmDuty(chanPWM_, duty);
        
        // 1. Let the motor reach steady-state speed before measuring
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        // 2. Measure counts over a clean 100ms window
        pcnt_unit_clear_count(encoder_handle_);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        pcnt_unit_get_count(encoder_handle_, &counts);
        int abs_counts = std::abs(counts);
        max_abs_counts = std::max(max_abs_counts, abs_counts);

        // 3. Ignore the static-friction deadzone so it doesn't skew the slope
        if (abs_counts > 5) {
            sum_x  += duty;
            sum_y  += abs_counts;
            sum_xy += static_cast<float>(duty) * abs_counts;
            sum_xx += static_cast<float>(duty) * duty;
            valid_samples++;
        }
    }

    // 4. Stop the motor when done
    setPwmDuty(chanPWM_, 0);
    ESP_LOGI("motor_cal", "%s: %u/%u usable samples; max encoder count in 100 ms: %d",
             nvs_key_, static_cast<unsigned>(valid_samples), static_cast<unsigned>(n), max_abs_counts);

    if (valid_samples < 2) {
        rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: calibration failed; check motor power and encoder wiring", nvs_key_);
        return;
    }

    float denominator = (valid_samples * sum_xx) - (sum_x * sum_x);
    if (denominator == 0.0f) {
        rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: calibration failed; samples had no duty variation", nvs_key_);
        return;
    }
    float slope = ((valid_samples * sum_xy) - (sum_x * sum_y)) / denominator;
    rev_s_per_duty_ = (slope * 10) / hardware::OUTPUT_CPR;
    if (!std::isfinite(rev_s_per_duty_) || rev_s_per_duty_ <= 0.0f) {
        rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: calibration produced an invalid ratio", nvs_key_);
    }
}
void Motor::saveSpeedCalibration() {
    if (!std::isfinite(rev_s_per_duty_) || rev_s_per_duty_ <= 0.0f) return;
    nvs_handle_t handle;
    // Open namespace "motor_cal" in Read/Write mode
    esp_err_t err = nvs_open("motor_cal", NVS_READWRITE, &handle);
    if (err != ESP_OK) return;

    // Safely copy the 4 float bytes into a uint32_t (avoids strict-aliasing bugs)
    uint32_t raw_bits = 0;
    std::memcpy(&raw_bits, &rev_s_per_duty_, sizeof(float));
    // Store the raw bits in NVS
    nvs_set_u32(handle, nvs_key_, raw_bits);

    // Always commit changes to write them to flash
    nvs_commit(handle);
    nvs_close(handle);
}
bool Motor::loadSpeedCalibration() {
    nvs_handle_t handle;
    // Open namespace in Read-Only mode
    esp_err_t err = nvs_open("motor_cal", NVS_READONLY, &handle);
    if (err != ESP_OK) return false;

    uint32_t raw_bits = 0;
    err = nvs_get_u32(handle, nvs_key_, &raw_bits);
    nvs_close(handle);

    if (err == ESP_OK) {
        std::memcpy(&rev_s_per_duty_, &raw_bits, sizeof(float));
        if (std::isfinite(rev_s_per_duty_) && rev_s_per_duty_ > 0.0f) return true;
        rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: stored ratio is invalid; recalibrating", nvs_key_);
    }
    return false;
}
void Motor::setDirection(bool forward) {
    is_forward_ = forward;

    gpio_set_level(pinA_, forward ? 1 : 0);
    gpio_set_level(pinB_, forward ? 0 : 1);
}
float Motor::speedToPwmDuty(float speed) const {
    if (rev_s_per_duty_ <= 0.0f) return 0.0f;
    float angular_velocity = speed / wheel_circumference_; // in rev/s
    float duty = angular_velocity / rev_s_per_duty_; // in duty units
    return std::clamp(duty, -max_duty_, max_duty_);
}
void Motor::setTargetSpeed(float speed) {
    target_speed_ = speed;
}
void Motor::setGains(float kp, float ki, float kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}
void Motor::resetPID() {
    integral_ = 0.0f;
    last_error_ = 0.0f;
    last_measured_speed_ = measured_speed_;
}
void Motor::stop() {
    target_speed_ = 0.0f;
    integral_ = 0.0f;
    last_error_ = 0.0f;
    setPwmDuty(chanPWM_, 0);
}
