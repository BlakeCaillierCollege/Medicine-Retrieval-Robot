#pragma once
#include "motor.h"
#include <cmath>
struct prose {
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;
};
class MotorController {
    public:
        MotorController(Motor& motor_left, Motor& motor_right);
        Motor& getRightMotor() {return this->right_motor_;}
        Motor& getLeftMotor() {return this->left_motor_;}
        void begin(bool force_calibrate);
        void changeAngularVelocity(float desired_angular_velocity);
        void changeLinearVelocity(float desired_velocity);
    private:
        Motor& left_motor_;
        Motor& right_motor_;
        float track_width_ = .15; // meters
        // state variables
        float angular_velocity_ = 0.0f; // rad/s
        float linear_velocity_ = 0.0f; // m/s
        prose prose_;
        void update(float dt);
};