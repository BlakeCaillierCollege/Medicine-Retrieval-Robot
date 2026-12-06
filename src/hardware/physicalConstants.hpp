#pragma once

namespace physicalConstants {
    constexpr float PI = 3.14159265358979323846f;
    constexpr float WHEEL_DIAMETER = 0.032f; // meters
    constexpr float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER; // meters
    constexpr float GEAR_RATIO = 100.370047f;
    constexpr float MOTOR_CPR  = 12.0f;
    constexpr float OUTPUT_CPR = GEAR_RATIO * MOTOR_CPR; // 1204.44f
    inline constexpr float track_width = 0.144f; // meters: 20.4 cm overall width - 6 cm wheel allowance
    inline constexpr float accel_rotation_radius = 0.0f; // meters; measure sensor-to-rotation-center distance
    inline constexpr float accel_z_inward_sign = -1.0f; // +Z faces away from the center on the robot's back
}
