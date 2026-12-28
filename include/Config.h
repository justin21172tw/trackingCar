#pragma once

#include <Arduino.h>

/**
 * ==============================================================================
 * Tracking Car - 專案全域配置檔 (Config.h)
 * ==============================================================================
 * 本檔案定義了 ESP32 腳位配置、硬體參數及預設常數。
 * 避免使用 GPIO 6~11 (內部 Flash) 以及開機 Strapping pins (GPIO 0, 2, 12, 15)。
 * GPIO 34, 35, 36, 39 為僅限輸入腳位 (Input Only)，可作為 Echo。
 */

namespace Config {

    // ==========================================
    // 1. L298N 馬達驅動器腳位與速度參數
    // ==========================================
    // Motor A 為左輪 (IN1/IN2/ENA)，Motor B 為右輪 (IN3/IN4/ENB)。
    struct MotorPins {
        static constexpr int8_t PIN_A1A = 18; // L298N IN1，左輪方向
        static constexpr int8_t PIN_A1B = 19; // L298N IN2，左輪方向
        static constexpr int8_t PIN_B1A = 16; // L298N IN3，右輪方向
        static constexpr int8_t PIN_B1B = 17; // L298N IN4，右輪方向
        static constexpr int8_t PIN_ENA  = 23; // L298N ENA，左輪 PWM
        static constexpr int8_t PIN_ENB  = 25; // L298N ENB，右輪 PWM
    };

    struct MotorParams {
        static constexpr float MOTOR_RATED_VOLTAGE_V = 6.0f; // 依目前設定假設馬達額定 6 V
        static constexpr float MOTOR_SUPPLY_VOLTAGE_V = 12.0f; // 電池供給 L298N 的電壓；應填入最高實際電壓

        static constexpr uint8_t RATED_MAX_SPEED = static_cast<uint8_t>(
            255.0f * MOTOR_RATED_VOLTAGE_V / MOTOR_SUPPLY_VOLTAGE_V
        ); // 忽略 L298N 壓降的保守 PWM 上限；6 V 馬達 / 12 V 電源約為 127
        static constexpr uint8_t MAX_SPEED = RATED_MAX_SPEED; // 所有馬達命令上限，包含短脈衝轉向
        static constexpr uint8_t DEFAULT_SPEED = 200; // 直行命令；實際輸出仍受 MAX_SPEED 限制
        static constexpr uint8_t MIN_SPEED = 60; // 啟動門檻參考值；目前控制器不自動套用最低速度
        static constexpr float DEFAULT_TRIM_LEFT = 1.0f; // 左輪修偏係數，由 setup 套用
        static constexpr float DEFAULT_TRIM_RIGHT = 1.0f; // 右輪修偏係數，由 setup 套用
    };

    struct BluetoothParams {
        static constexpr char DEVICE_NAME[] = "TrackingCar";
        static constexpr char SERVICE_UUID[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
        static constexpr char TX_CHARACTERISTIC_UUID[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
    };

    // ==========================================
    // 2. 多路超音波陣列設定 (MCP23017 Trig + ESP32 獨立 Echo)
    // ==========================================
    struct UltrasonicArrayPins {
        static constexpr uint8_t SENSOR_COUNT = 8;

        // MCP23017 I2C 設定
        static constexpr uint8_t MCP_I2C_ADDR   = 0x20;   // 預設 I2C 位址 (A0=A1=A2=GND)
        static constexpr int8_t  I2C_SDA_PIN    = 21;     // ESP32 SDA 腳位
        static constexpr int8_t  I2C_SCL_PIN    = 22;     // ESP32 SCL 腳位
        static constexpr uint32_t I2C_CLOCK     = 400000; // 400kHz Fast Mode

        // 8 顆超音波 Trig 對應之 MCP23017 腳位 (GPA0~GPA7 為 0~7)
        static constexpr uint8_t TRIG_MCP_PINS[SENSOR_COUNT] = {
            0, 1, 2, 3, 4, 5, 6, 7
        };

        // 8 顆超音波 Echo 直接連接 ESP32，各腳位皆設定為輸入
        static constexpr uint8_t ECHO_GPIO_PINS[SENSOR_COUNT] = {
            26, 27, 32, 33, 34, 35, 36, 39
        };

        static constexpr uint32_t MIN_PING_INTERVAL_MS = 50;

        // 8 顆超音波方位角，依除錯網站上的安裝方向設定 (車頭前方為 0°)
        static constexpr float SENSOR_ANGLES[SENSOR_COUNT] = {
               0.0f, -42.0f,  42.0f, -90.0f,
              90.0f, 180.0f, -138.0f, 138.0f
        };

        // 陣列測距範圍參數
        static constexpr float MIN_DISTANCE_CM = 2.0f;
        static constexpr float MAX_DISTANCE_CM = 250.0f;
    };

    // ==========================================
    // 3. 追蹤與安全防撞距離設定
    // ==========================================
    struct TrackingParams {
        static constexpr float TARGET_DISTANCE_CM = 5.0f; // 小於此距離退開；大於此距離才追近
        static constexpr float TARGET_DEADBAND_CM = 2.0f; // 目標距離到 5–7 cm 時停止
        static constexpr float MAX_TRACK_DISTANCE_CM = 150.0f; // 超出此距離不納入目標
        static constexpr float CLOSE_RETREAT_SPEED_RATIO = 0.9f; // 過近且已對正時的退開速度比例
    };

    // 序列埠鮑率
    static constexpr uint32_t SERIAL_BAUD_RATE = 115200;
}
