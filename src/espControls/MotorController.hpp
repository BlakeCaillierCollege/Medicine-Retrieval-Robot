#pragma once
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

class Motor;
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
        void setVelocity(float linear_velocity, float angular_velocity);
        void setTuningCommand(uint8_t motor_id, float target_speed,
                              float kp, float ki, float kd);
        void applyCommand();
        void updatePose(float dt);

        Motor& getRightMotor() {return right_motor_;}
        Motor& getLeftMotor() {return left_motor_;}
        pose getPose() {return pose_;}
    private:
        // connected motors
        Motor& left_motor_;
        Motor& right_motor_;
        // physical constants
        float track_width_ = 0.15f; // meters TODO: measure this
        // state variables
        float angular_velocity_ = 0.0f; // rad/s
        float linear_velocity_ = 0.0f; // m/s
        bool tuning_active_ = false;
        uint8_t tuning_motor_id_ = 0;
        float tuning_target_speed_ = 0.0f;
        float tuning_kp_ = 0.0f;
        float tuning_ki_ = 0.0f;
        float tuning_kd_ = 0.0f;
        uint32_t tuning_generation_ = 0;
        uint32_t applied_tuning_generation_ = 0; // PID task only
        TickType_t last_command_tick_ = 0;
        portMUX_TYPE command_mux_ = portMUX_INITIALIZER_UNLOCKED;
        pose pose_;
        void begin(bool force_calibrate);
};
