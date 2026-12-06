#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

/**
 * @brief Set of two pins used for an encoder
 * @param A The GPIO pin for the encoder's A channel
 * @param B The GPIO pin for the encoder's B channel
 */
struct encoder_pins_t {
    gpio_num_t A;
    gpio_num_t B;
};

/// @brief hardware constants such as pin numbers, channels, and ratios
namespace hardware {
    // == standard GPIO pins ==
    constexpr gpio_num_t AIN1 = GPIO_NUM_27;
    constexpr gpio_num_t AIN2 = GPIO_NUM_14;
    constexpr gpio_num_t STBY = GPIO_NUM_26;
    constexpr gpio_num_t BIN1 = GPIO_NUM_33;
    constexpr gpio_num_t BIN2 = GPIO_NUM_25;

    // == Pulse counters ==
    constexpr encoder_pins_t ENCODER_A = {GPIO_NUM_18, GPIO_NUM_19};
    constexpr encoder_pins_t ENCODER_B = {GPIO_NUM_17, GPIO_NUM_5};
    constexpr float GEAR_RATIO = 100.370047f;
    constexpr float MOTOR_CPR  = 12.0f;
    constexpr float OUTPUT_CPR = GEAR_RATIO * MOTOR_CPR; // 1204.44f

    // == PWM pins and channels ==
    constexpr gpio_num_t PWMA = GPIO_NUM_12;
    constexpr gpio_num_t PWMB = GPIO_NUM_32;
    constexpr ledc_channel_t chanA = LEDC_CHANNEL_0;
    constexpr ledc_channel_t chanB = LEDC_CHANNEL_1;

    // == physical constants ==
    constexpr float WHEEL_DIAMETER = 0.032f; // meters
}

namespace pwmconfigs {
    constexpr ledc_mode_t MODE = LEDC_LOW_SPEED_MODE;
    constexpr ledc_timer_bit_t  DUTY_RES = LEDC_TIMER_11_BIT;
    constexpr ledc_timer_t TIMER = LEDC_TIMER_0;
    constexpr uint32_t FREQUENCY = 20000;
    constexpr soc_periph_ledc_clk_src_legacy_t CLK_SRC = LEDC_AUTO_CLK;
}

// Motor GPIO and PWM
/// @brief Initializes the GPIO pins and PWM channels for motor control.
void initializeMotorOutputs();

/// @brief Initializes the GPIO pins neccesary for motor control
void initializeMotorGpio();
/**
 * @brief initializes a PWM channel and attaches it to a pin
 * @param channel The LEDC channel to initialize
 * @param pin The GPIO pin to attach the channel to
 * @details pass in the pairs (chanA, PWMA) and (chanB, PWMB) to initialize the two motor PWM channels
 */
void initializePwmChannel(ledc_channel_t channel, gpio_num_t pin);
/**
 * @brief arduino-style wrapper for PWM writing (uses LEDC driver)
 * @param chanel the channel whose duty is to change
 * @param duty analog value
 * @details duty ranges from (-A, A) where A is 1 << pwmconfigs::DUTY_RES
 */
void setPwmDuty(ledc_channel_t channel, uint16_t duty);

// Encoder hardware
/**
 * @brief configures the pulse count hardware to read the encoder
 * @details this uses quadrature configuration
 */
pcnt_unit_handle_t initializeEncoder(encoder_pins_t pins);

// MPU-6050 sensor
/// @brief Acceleration in g and angular velocity in degrees per second.
struct mpu_sample_t {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
};

/// @brief Initializes the I2C bus and MPU-6050 sensor.
esp_err_t initializeImu();

/// @brief Reads the latest accelerometer and gyroscope values.
esp_err_t readImuSample(mpu_sample_t &sample);
