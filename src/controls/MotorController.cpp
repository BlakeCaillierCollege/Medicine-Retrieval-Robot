#include "MotorController.hpp"

#include <cmath>

MotorController::MotorController(Motor& left_motor, Motor& right_motor, bool force_calibrate)
    // attach the motors to the motor controller object
    : left_motor_(left_motor), right_motor_(right_motor) {
        // get the speed ratios of each motor
        loadOrCalibrateMotors(force_calibrate);
}

void MotorController::loadOrCalibrateMotors(bool force_calibrate) {
    bool left_motor_loaded = !force_calibrate && left_motor_.loadSpeedCalibration();
    bool right_motor_loaded = !force_calibrate && right_motor_.loadSpeedCalibration();
    // Calibrate only when requested or when no stored speed ratio is available.
    if (!left_motor_loaded) {
        left_motor_.calibrateSpeedRatio();
        left_motor_.saveSpeedCalibration();
    }
    if (!right_motor_loaded) {
        right_motor_.calibrateSpeedRatio();
        right_motor_.saveSpeedCalibration();
    }
}

void MotorController::setVelocityCommand(float linear_velocity, float angular_velocity) {
    portENTER_CRITICAL(&command_mux_);
    linear_velocity_ = linear_velocity;
    angular_velocity_ = angular_velocity;
    last_command_tick_ = xTaskGetTickCount();

    portEXIT_CRITICAL(&command_mux_);
}

void MotorController::applyVelocityCommand() {
    float linear_velocity;
    float angular_velocity;
    portENTER_CRITICAL(&command_mux_);
    if (xTaskGetTickCount() - last_command_tick_ > pdMS_TO_TICKS(600)) {
        linear_velocity_ = 0.0f;
        angular_velocity_ = 0.0f;
    }
    linear_velocity = linear_velocity_;
    angular_velocity = angular_velocity_;
    portEXIT_CRITICAL(&command_mux_);

    left_motor_.setTargetSpeed(linear_velocity - angular_velocity * physicalConstants::track_width / 2.0f);
    right_motor_.setTargetSpeed(linear_velocity + angular_velocity * physicalConstants::track_width / 2.0f);
}

void MotorController::calculatePose(float dt) {
    if (dt <= 0.0f) return;
    const float angular_velocity =
        (right_motor_.getMeasuredSpeed() - left_motor_.getMeasuredSpeed()) /
        physicalConstants::track_width;
    const float linear_velocity =
        (right_motor_.getMeasuredSpeed() + left_motor_.getMeasuredSpeed()) / 2.0f;
    const float delta_theta = angular_velocity * dt;
    pose_.x += linear_velocity * dt * std::cos(pose_.theta + delta_theta / 2.0f);
    pose_.y += linear_velocity * dt * std::sin(pose_.theta + delta_theta / 2.0f);
    pose_.theta += delta_theta;
    pose_.angular_velocity = angular_velocity;
    pose_.linear_velocity = linear_velocity;
}
