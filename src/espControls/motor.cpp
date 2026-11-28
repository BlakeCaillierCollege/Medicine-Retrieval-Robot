#include "motor.h"

Motor::Motor(gpio_num_t pinA, gpio_num_t pinB, ledc_channel_t chanPWM,
          pcnt_unit_handle_t encoder, const char* nvs_key)
    : pinA_(pinA), pinB_(pinB), chanPWM_(chanPWM), encoder_handle_(encoder),
      nvs_key_(nvs_key), wheel_circumference_(0.044f * 3.14159f) {
}

void Motor::update(float dt, int count, float* pid_data) {
    pid_data[0] = 0.0f;
    pid_data[1] = 0.0f;
    pid_data[2] = 0.0f;
    if (dt <= 0.0f) return;
    // convert counts to revolutions
    float revolutions = static_cast<float>(count) / hardware::OUTPUT_CPR;
    this->measured_speed_ = (revolutions * this->wheel_circumference_) / dt;

    // 2. Clean stop when commanded to 0 m/s
    if (this->target_speed_ == 0.0f && std::abs(this->measured_speed_) < 0.01f) {
        stop();
        return;
    }

    // 3. Calculate PID terms (in m/s)
    float error = this->target_speed_ - this->measured_speed_;

    // Clamp integral so it cannot exceed max duty cycle (prevents windup)
    if (this->ki_ > 0.0f) {
        float max_integral = this->max_duty_ / this->ki_;
        this->integral_ = std::clamp(this->integral_ + 0.5f * (error + this->last_error_) * dt, -max_integral, max_integral);
    }

    // Derivative on measurement (avoids derivative kick on sudden speed changes)
    float derivative = -(this->measured_speed_ - this->last_measured_speed_) / dt;
    this->last_measured_speed_ = this->measured_speed_;

    // 4. Combine Feedforward + PID output (in signed duty units)
    float ff_speed = this->target_speed_;
    float pid_speed = (this->kp_ * error) + (this->ki_ * this->integral_) + (this->kd_ * derivative);
    float total_duty = speedToDuty(ff_speed + pid_speed);
    pid_data[0] = error;   
    pid_data[1] = this->integral_;
    pid_data[2] = derivative;
    // 5. Apply direction and clamped PWM duty cycle
    setDirection(total_duty >= 0.0f);
    // clamping is handled in analogWrite
    analogWrite(this->chanPWM_, std::abs(total_duty));
}

void Motor::calibrate() {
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
        analogWrite(this->chanPWM_, duty);

        // 1. Let the motor reach steady-state speed before measuring
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        // 2. Measure counts over a clean 100ms window
        pcnt_unit_clear_count(this->encoder_handle_);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        pcnt_unit_get_count(this->encoder_handle_, &counts);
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
    analogWrite(this->chanPWM_, 0);
    ESP_LOGI("motor_cal", "%s: %u/%u usable samples; max encoder count in 100 ms: %d",
             this->nvs_key_, static_cast<unsigned>(valid_samples), static_cast<unsigned>(n), max_abs_counts);

    if (valid_samples < 2) {
        this->rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: calibration failed; check motor power and encoder wiring", this->nvs_key_);
        return;
    }

    float denominator = (valid_samples * sum_xx) - (sum_x * sum_x);
    if (denominator == 0.0f) {
        this->rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: calibration failed; samples had no duty variation", this->nvs_key_);
        return;
    }
    float slope = ((valid_samples * sum_xy) - (sum_x * sum_y)) / denominator;
    this->rev_s_per_duty_ = (slope * 10) / hardware::OUTPUT_CPR;
    if (!std::isfinite(this->rev_s_per_duty_) || this->rev_s_per_duty_ <= 0.0f) {
        this->rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: calibration produced an invalid ratio", this->nvs_key_);
    }
}
void Motor::saveCalibration() {
    if (!std::isfinite(this->rev_s_per_duty_) || this->rev_s_per_duty_ <= 0.0f) return;
    nvs_handle_t handle;
    // Open namespace "motor_cal" in Read/Write mode
    esp_err_t err = nvs_open("motor_cal", NVS_READWRITE, &handle);
    if (err != ESP_OK) return;

    // Safely copy the 4 float bytes into a uint32_t (avoids strict-aliasing bugs)
    uint32_t raw_bits = 0;
    std::memcpy(&raw_bits, &this->rev_s_per_duty_, sizeof(float));
    // Store the raw bits in NVS
    nvs_set_u32(handle, this->nvs_key_, raw_bits);

    // Always commit changes to write them to flash
    nvs_commit(handle);
    nvs_close(handle);
}
bool Motor::loadCalibration() {
    nvs_handle_t handle;
    // Open namespace in Read-Only mode
    esp_err_t err = nvs_open("motor_cal", NVS_READONLY, &handle);
    if (err != ESP_OK) return false;

    uint32_t raw_bits = 0;
    err = nvs_get_u32(handle, this->nvs_key_, &raw_bits);
    nvs_close(handle);

    if (err == ESP_OK) {
        std::memcpy(&this->rev_s_per_duty_, &raw_bits, sizeof(float));
        if (std::isfinite(this->rev_s_per_duty_) && this->rev_s_per_duty_ > 0.0f) return true;
        this->rev_s_per_duty_ = 0.0f;
        ESP_LOGW("motor_cal", "%s: stored ratio is invalid; recalibrating", this->nvs_key_);
    }
    return false;
}

void Motor::setDirection(bool forward) {
    this->is_forward_ = forward;

    gpio_set_level(this->pinA_, forward ? 1 : 0);
    gpio_set_level(this->pinB_, forward ? 0 : 1);
}
float Motor::speedToDuty(float speed) const {
    if (this->rev_s_per_duty_ <= 0.0f) return 0.0f;
    float angular_velocity = speed / this->wheel_circumference_; // in rev/s
    float duty = angular_velocity / this->rev_s_per_duty_; // in duty units
    return std::clamp(duty, -this->max_duty_, this->max_duty_);
}
void Motor::setTargetSpeed(float speed) {
    // Convert speed (in m/s) to PWM duty cycle
    setDirection(speed >= 0.0f);
    analogWrite(this->chanPWM_, static_cast<uint16_t>(std::abs(speedToDuty(speed))));
    this->target_speed_ = speed;
}
void Motor::setGains(float kp, float ki, float kd) {
    this->kp_ = kp;
    this->ki_ = ki;
    this->kd_ = kd;
}
void Motor::stop() {
    this->target_speed_ = 0.0f;
    this->integral_ = 0.0f;
    analogWrite(this->chanPWM_, 0);
}



