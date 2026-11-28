#include "MotorController.h"

MotorController::MotorController(Motor& left_motor, Motor& right_motor)
    // attach the motors to the motor controller object
    : left_motor_(left_motor), right_motor_(right_motor) {}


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

void MotorController::changeAngularVelocity(float desired_angular_velocity) {
    // calculate the needed speed of each wheel to achieve desired angular velocity
    // goes off the fact that linear velocity is constant at this time
    float left_speed = this->linear_velocity_ - desired_angular_velocity * this->track_width_ / 2.0f;
    float right_speed = this->linear_velocity_ - desired_angular_velocity * this->track_width_ / 2.0f;
    this->left_motor_.setTargetSpeed(left_speed);
    this->right_motor_.setTargetSpeed(right_speed);
}
void MotorController::changeLinearVelocity(float desired_velocity) {
    // calculate the needed speed of each wheel to achieve the desired velocity
    // goes off the fact that the angular velocity is constant at this time
    float left_speed = desired_velocity - this->angular_velocity_ * this->track_width_ / 2.0f;
    float right_speed = desired_velocity - this->angular_velocity_ * this->track_width_ / 2.0f;
    this->left_motor_.setTargetSpeed(left_speed);
    this->right_motor_.setTargetSpeed(right_speed);
}
void MotorController::update(float dt) {
    // variables of change in position and orientation
    float delta_theta; 
    float delta_x;
    float delta_y;
    // update the angular and linear velocities based on the measured speeds of each motor
    this->angular_velocity_ = (this->right_motor_.getMeasuredSpeed() - this->left_motor_.getMeasuredSpeed()) / this->track_width_;
    this->linear_velocity_ = (this->right_motor_.getMeasuredSpeed() + this->left_motor_.getMeasuredSpeed()) / 2.0f;

    // calculate the change in position and orientation
    delta_theta = this->angular_velocity_ * dt;
    delta_x = this->linear_velocity_ * std::cos(this->prose_.theta + delta_theta / 2.0f);
    delta_y = this->linear_velocity_ * std::sin(this->prose_.theta + delta_theta / 2.0f);

    // apply the changes to the state variables
    this->prose_.x += delta_x;
    this->prose_.y += delta_y;
    this->prose_.theta += delta_theta;
}
