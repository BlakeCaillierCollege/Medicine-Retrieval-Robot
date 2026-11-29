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
        MotorController(Motor& left_motor, Motor& right_motor);
        void begin(bool force_calibrate);
        void setAngularVelocity(float angular_velocity);
        void setLinearVelocity(float linear_velocity);
        void updateOdometry(float dt);

        Motor& getRightMotor() {return this->right_motor_;}
        Motor& getLeftMotor() {return this->left_motor_;}
        prose getProse() {return this->prose_;}
    private:
        // connected motors
        Motor& left_motor_;
        Motor& right_motor_;
        // physical constants
        float track_width_ = .15; // meters
        // state variables
        float angular_velocity_ = 0.0f; // rad/s
        float linear_velocity_ = 0.0f; // m/s
        prose prose_;
        void updateVelocities();
};