#pragma once
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "physicalConstants.hpp"
#include "motor.hpp"

struct pose {
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;
    float linear_velocity = 0.0f;
    float angular_velocity = 0.0f;
};
class MotorController {
public:
    MotorController(Motor& left_motor, Motor& right_motor, bool force_calibrate = false);
    void setVelocityCommand(float linear_velocity, float angular_velocity);
    void applyVelocityCommand();
    void calculatePose(float dt);
    pose getPose() const { return pose_; }
    Motor& getLeftMotor() { return left_motor_; }
    Motor& getRightMotor() { return right_motor_; }

private:
    void loadOrCalibrateMotors(bool force_calibrate);

    Motor& left_motor_;
    Motor& right_motor_;
    pose pose_;

    // Commands are written by the HTTP task and read by the control task.
    portMUX_TYPE command_mux_ = portMUX_INITIALIZER_UNLOCKED;
    TickType_t last_command_tick_ = 0;
    float linear_velocity_ = 0.0f;
    float angular_velocity_ = 0.0f;
};
