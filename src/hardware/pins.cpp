#include "pins.hpp"

namespace {
constexpr char kMpuLogTag[] = "MPU6050";
constexpr uint8_t kMpuAddress = 0x68;
constexpr uint8_t kWhoAmI = 0x75;
constexpr uint8_t kMpu6050Id = 0x68;
constexpr uint8_t kMpu6500Id = 0x70;
constexpr uint8_t kPowerManagement = 0x6B;
constexpr uint8_t kPowerManagement2 = 0x6C;
constexpr uint8_t kGyroConfig = 0x1B;
constexpr uint8_t kAccelConfig = 0x1C;
constexpr uint8_t kAccelData = 0x3B;
constexpr uint8_t kGyroData = 0x43;
constexpr int kI2cTimeoutMs = 100;

i2c_master_bus_handle_t mpu_bus = nullptr;
i2c_master_dev_handle_t mpu_device = nullptr;

esp_err_t writeMpuRegister(uint8_t reg, uint8_t value) {
    const uint8_t data[] = {reg, value};
    const esp_err_t err = i2c_master_transmit(mpu_device, data, sizeof(data), kI2cTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGE(kMpuLogTag, "Write to register 0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    return err;
}

esp_err_t readMpuRegister(uint8_t reg, uint8_t &value) {
    const esp_err_t err = i2c_master_transmit_receive(
        mpu_device, &reg, 1, &value, 1, kI2cTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGE(kMpuLogTag, "Read from register 0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    return err;
}

int16_t readSigned16(const uint8_t *data) {
    return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

void releaseImuBus() {
    if (mpu_device != nullptr) {
        i2c_master_bus_rm_device(mpu_device);
        mpu_device = nullptr;
    }
    if (mpu_bus != nullptr) {
        i2c_del_master_bus(mpu_bus);
        mpu_bus = nullptr;
    }
}
}  // namespace

esp_err_t initializeImu() {
    if (mpu_device != nullptr) {
        return ESP_OK;
    }

    ESP_LOGI(kMpuLogTag, "Initializing I2C port 0: SDA=21, SCL=22, MPU address=0x%02X, clock=400 kHz",
             kMpuAddress);

    i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = GPIO_NUM_21;
    bus_config.scl_io_num = GPIO_NUM_22;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;
    esp_err_t err = i2c_new_master_bus(&bus_config, &mpu_bus);
    if (err != ESP_OK) {
        ESP_LOGE(kMpuLogTag, "I2C bus creation failed: %s", esp_err_to_name(err));
        return err;
    }

    err = i2c_master_probe(mpu_bus, kMpuAddress, kI2cTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGE(kMpuLogTag, "I2C probe at 0x%02X failed: %s", kMpuAddress, esp_err_to_name(err));
        if (err == ESP_ERR_NOT_FOUND) {
            ESP_LOGW(kMpuLogTag, "No ACK at 0x%02X; check power, SDA/SCL wiring, and address",
                     kMpuAddress);
            const esp_err_t alternate = i2c_master_probe(mpu_bus, 0x69, kI2cTimeoutMs);
            if (alternate == ESP_OK) {
                ESP_LOGW(kMpuLogTag, "Device ACKed at 0x69; check the MPU AD0 pin/address");
            }
        } else if (err == ESP_ERR_TIMEOUT) {
            ESP_LOGW(kMpuLogTag, "I2C bus timed out; check SDA/SCL wiring and pull-up resistors");
        }
        releaseImuBus();
        return err;
    }
    ESP_LOGI(kMpuLogTag, "I2C device ACKed at 0x%02X", kMpuAddress);

    i2c_device_config_t device_config = {};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = kMpuAddress;
    device_config.scl_speed_hz = 400000;
    err = i2c_master_bus_add_device(mpu_bus, &device_config, &mpu_device);
    if (err == ESP_OK) {
        uint8_t id = 0;
        err = i2c_master_transmit_receive(mpu_device, &kWhoAmI, 1, &id, 1, kI2cTimeoutMs);
        if (err != ESP_OK) {
            ESP_LOGE(kMpuLogTag, "WHO_AM_I read failed: %s", esp_err_to_name(err));
        } else if (id != kMpu6050Id && id != kMpu6500Id) {
            ESP_LOGE(kMpuLogTag, "WHO_AM_I mismatch: expected 0x%02X or 0x%02X, received 0x%02X",
                     kMpu6050Id, kMpu6500Id, id);
            err = ESP_ERR_NOT_FOUND;
        } else {
            ESP_LOGI(kMpuLogTag, "Detected %s (WHO_AM_I=0x%02X)",
                     id == kMpu6500Id ? "MPU-6500" : "MPU-6050", id);
        }
    } else {
        ESP_LOGE(kMpuLogTag, "Adding MPU device to I2C bus failed: %s", esp_err_to_name(err));
    }
    if (err == ESP_OK) {
        err = writeMpuRegister(kPowerManagement, 0x00); // Wake the sensor.
    }
    if (err == ESP_OK) {
        err = writeMpuRegister(kPowerManagement2, 0x00); // Enable all accelerometer and gyro axes.
    }
    if (err == ESP_OK) {
        err = writeMpuRegister(kAccelConfig, 0x08); // +/-4 g.
    }
    if (err == ESP_OK) {
        err = writeMpuRegister(kGyroConfig, 0x08); // +/-500 degrees/s.
    }
    uint8_t power1 = 0;
    uint8_t power2 = 0;
    uint8_t accel_config = 0;
    uint8_t gyro_config = 0;
    if (err == ESP_OK) {
        err = readMpuRegister(kPowerManagement, power1);
    }
    if (err == ESP_OK) {
        err = readMpuRegister(kPowerManagement2, power2);
    }
    if (err == ESP_OK) {
        err = readMpuRegister(kAccelConfig, accel_config);
    }
    if (err == ESP_OK) {
        err = readMpuRegister(kGyroConfig, gyro_config);
    }
    if (err != ESP_OK) {
        releaseImuBus();
    } else {
        ESP_LOGI(kMpuLogTag, "Config readback: PWR_MGMT_1=0x%02X PWR_MGMT_2=0x%02X ACCEL_CONFIG=0x%02X GYRO_CONFIG=0x%02X",
                 power1, power2, accel_config, gyro_config);
    }
    return err;
}

esp_err_t readImuSample(mpu_sample_t &sample) {
    if (mpu_device == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t data[14] = {};
    const esp_err_t err = i2c_master_transmit_receive(
        mpu_device, &kAccelData, 1, data, sizeof(data), kI2cTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    sample.accel_x_g = readSigned16(&data[0]) / 8192.0f;
    sample.accel_y_g = readSigned16(&data[2]) / 8192.0f;
    sample.accel_z_g = readSigned16(&data[4]) / 8192.0f;
    sample.gyro_x_dps = readSigned16(&data[8]) / 65.5f;
    sample.gyro_y_dps = readSigned16(&data[10]) / 65.5f;
    sample.gyro_z_dps = readSigned16(&data[12]) / 65.5f;

    static unsigned int diagnostic_reads = 0;
    if (++diagnostic_reads >= 10) {
        diagnostic_reads = 0;
        ESP_LOGI(kMpuLogTag, "Raw accel=[%d,%d,%d] gyro=[%d,%d,%d]",
                 readSigned16(&data[0]), readSigned16(&data[2]), readSigned16(&data[4]),
                 readSigned16(&data[8]), readSigned16(&data[10]), readSigned16(&data[12]));
    }
    return ESP_OK;
}


void initializeMotorGpio() {
    gpio_config_t motor_input_config = {
    .pin_bit_mask = 1ULL << hardware::AIN1 | 1ULL << hardware::AIN2 | 1ULL << hardware::STBY |
                    1ULL << hardware::BIN1 | 1ULL << hardware::BIN2,
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&motor_input_config));
    ESP_ERROR_CHECK(gpio_set_level(hardware::STBY, 1));
}

void initializePwmChannel(ledc_channel_t channel, gpio_num_t pin) {
    // Prepare and then apply the LEDC PWM timer configuration
    ledc_timer_config_t pwm_timer = {};
    pwm_timer.speed_mode = pwmconfigs::MODE;
    pwm_timer.duty_resolution = pwmconfigs::DUTY_RES;
    pwm_timer.timer_num = pwmconfigs::TIMER;
    pwm_timer.freq_hz = pwmconfigs::FREQUENCY;
    pwm_timer.clk_cfg = pwmconfigs::CLK_SRC;
    ESP_ERROR_CHECK(ledc_timer_config(&pwm_timer));

    // Prepare and then apply the LEDC PWM channel configuration
    ledc_channel_config_t pwm_channel = {};
    pwm_channel.gpio_num = pin;
    pwm_channel.speed_mode = pwmconfigs::MODE;
    pwm_channel.channel = channel;
    pwm_channel.timer_sel = pwmconfigs::TIMER;
    ESP_ERROR_CHECK(ledc_channel_config(&pwm_channel));
}

pcnt_unit_handle_t initializeEncoder(encoder_pins_t pins) {
    pcnt_unit_config_t unit_config = {};
    unit_config.low_limit = -32767;
    unit_config.high_limit = 32767;

    pcnt_unit_handle_t unit = nullptr;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &unit));

    pcnt_glitch_filter_config_t filter_config = {};
    filter_config.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter_config));

    pcnt_chan_config_t channel_a_config = {};
    channel_a_config.edge_gpio_num = pins.A;
    channel_a_config.level_gpio_num = pins.B;
    pcnt_channel_handle_t channel_a = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &channel_a_config, &channel_a));

    pcnt_chan_config_t channel_b_config = {};
    channel_b_config.edge_gpio_num = pins.B;
    channel_b_config.level_gpio_num = pins.A;
    pcnt_channel_handle_t channel_b = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &channel_b_config, &channel_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        channel_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        channel_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        channel_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        channel_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
    ESP_ERROR_CHECK(pcnt_unit_start(unit));
    return unit;
}


void setPwmDuty(ledc_channel_t channel, uint16_t duty) {
    if (duty > 2047) {
        duty = 2047;
    }
    ESP_ERROR_CHECK(ledc_set_duty(pwmconfigs::MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(pwmconfigs::MODE, channel));
}

void initializeMotorOutputs() {
    initializeMotorGpio();
    initializePwmChannel(hardware::chanA, hardware::PWMA);
    initializePwmChannel(hardware::chanB, hardware::PWMB);
}
