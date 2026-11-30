#include "MotorController.hpp"

#include <cmath>

#include "motor.hpp"

MotorController::MotorController(Motor& left_motor, Motor& right_motor, bool force_calibrate)
    // attach the motors to the motor controller object
    : left_motor_(left_motor), right_motor_(right_motor) {
        // get the speed ratios of each motor
        begin(force_calibrate);
    }

void MotorController::begin(bool force_calibrate) {
    bool left_motor_loaded = !force_calibrate && left_motor_.loadCalibration();
    bool right_motor_loaded = !force_calibrate && right_motor_.loadCalibration();
    // only calibrate if there is a forced calibration or it couldnt be recieved from nvs
    if (!left_motor_loaded) {
        left_motor_.calibrate();
        left_motor_.saveCalibration();
    }
    if (!right_motor_loaded) {
        right_motor_.calibrate();
        right_motor_.saveCalibration();
    }
}

void MotorController::setVelocity(float linear_velocity, float angular_velocity) {
    portENTER_CRITICAL(&command_mux_);
    tuning_active_ = false;
    linear_velocity_ = linear_velocity;
    angular_velocity_ = angular_velocity;
    last_command_tick_ = xTaskGetTickCount();
    portEXIT_CRITICAL(&command_mux_);
}
void MotorController::setTuningCommand(uint8_t motor_id, float target_speed,
                                        float kp, float ki, float kd) {
    portENTER_CRITICAL(&command_mux_);
    if (!tuning_active_ || tuning_motor_id_ != motor_id ||
        tuning_kp_ != kp || tuning_ki_ != ki || tuning_kd_ != kd) {
        ++tuning_generation_;
    }
    tuning_active_ = true;
    tuning_motor_id_ = motor_id;
    tuning_target_speed_ = target_speed;
    tuning_kp_ = kp;
    tuning_ki_ = ki;
    tuning_kd_ = kd;
    linear_velocity_ = 0.0f;
    angular_velocity_ = 0.0f;
    last_command_tick_ = xTaskGetTickCount();
    portEXIT_CRITICAL(&command_mux_);
}
void MotorController::applyCommand() {
    float linear_velocity;
    float angular_velocity;
    bool tuning_active;
    uint8_t tuning_motor_id;
    float tuning_target_speed;
    float tuning_kp;
    float tuning_ki;
    float tuning_kd;
    uint32_t tuning_generation;
    portENTER_CRITICAL(&command_mux_);
    if (xTaskGetTickCount() - last_command_tick_ > pdMS_TO_TICKS(600)) {
        linear_velocity_ = 0.0f;
        angular_velocity_ = 0.0f;
        tuning_active_ = false;
    }
    linear_velocity = linear_velocity_;
    angular_velocity = angular_velocity_;
    tuning_active = tuning_active_;
    tuning_motor_id = tuning_motor_id_;
    tuning_target_speed = tuning_target_speed_;
    tuning_kp = tuning_kp_;
    tuning_ki = tuning_ki_;
    tuning_kd = tuning_kd_;
    tuning_generation = tuning_generation_;
    portEXIT_CRITICAL(&command_mux_);

    if (tuning_active) {
        Motor& selected = tuning_motor_id == 0 ? left_motor_ : right_motor_;
        if (tuning_generation != applied_tuning_generation_) {
            selected.setGains(tuning_kp, tuning_ki, tuning_kd);
            selected.resetPID();
            applied_tuning_generation_ = tuning_generation;
        }
        left_motor_.setTargetSpeed(tuning_motor_id == 0 ? tuning_target_speed : 0.0f);
        right_motor_.setTargetSpeed(tuning_motor_id == 1 ? tuning_target_speed : 0.0f);
        return;
    }
    left_motor_.setTargetSpeed(linear_velocity - angular_velocity * track_width_ / 2.0f);
    right_motor_.setTargetSpeed(linear_velocity + angular_velocity * track_width_ / 2.0f);
}
void MotorController::updatePose(float dt) {
    // variables of change in position and orientation
    float delta_theta; 
    float delta_x;
    float delta_y;
    // update the angular and linear velocities based on the measured speeds of each motor
    const float measured_angular_velocity =
        (right_motor_.getMeasuredSpeed() - left_motor_.getMeasuredSpeed()) / track_width_;
    const float measured_linear_velocity =
        (right_motor_.getMeasuredSpeed() + left_motor_.getMeasuredSpeed()) / 2.0f;

    // calculate the change in position and orientation
    delta_theta = measured_angular_velocity * dt;
    delta_x = measured_linear_velocity * dt * std::cos(pose_.theta + delta_theta / 2.0f);
    delta_y = measured_linear_velocity * dt * std::sin(pose_.theta + delta_theta / 2.0f);

    // apply the changes to the state variables
    pose_.x += delta_x;
    pose_.y += delta_y;
    pose_.theta += delta_theta;
    pose_.linear_velocity = measured_linear_velocity;
    pose_.angular_velocity = measured_angular_velocity;
}
