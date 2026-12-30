#include "MotorController.h"
#include "Config.h"

MotorController::MotorController(
    int8_t pinIn1,
    int8_t pinIn2,
    int8_t pinIn3,
    int8_t pinIn4,
    int8_t pinEnableA,
    int8_t pinEnableB
)
    : _pinIn1(pinIn1), _pinIn2(pinIn2),
      _pinIn3(pinIn3), _pinIn4(pinIn4),
      _pinEnableA(pinEnableA), _pinEnableB(pinEnableB),
      _trimA(1.0f), _trimB(1.0f),
      _invertA(false), _invertB(false),
      _currentSpeedA(0), _currentSpeedB(0) {
}

void MotorController::init() {
    // 初始化 Motor A 接口
    pinMode(_pinIn1, OUTPUT);
    pinMode(_pinIn2, OUTPUT);
    pinMode(_pinEnableA, OUTPUT);
    digitalWrite(_pinIn1, LOW);
    digitalWrite(_pinIn2, LOW);
    analogWrite(_pinEnableA, 0);

    // 初始化 Motor B 接口
    pinMode(_pinIn3, OUTPUT);
    pinMode(_pinIn4, OUTPUT);
    pinMode(_pinEnableB, OUTPUT);
    digitalWrite(_pinIn3, LOW);
    digitalWrite(_pinIn4, LOW);
    analogWrite(_pinEnableB, 0);

    stop();
}

void MotorController::setTrim(float trimA, float trimB) {
    _trimA = constrain(trimA, 0.0f, 2.0f);
    _trimB = constrain(trimB, 0.0f, 2.0f);
}

void MotorController::setInvert(bool invertA, bool invertB) {
    _invertA = invertA;
    _invertB = invertB;
}

void MotorController::setMotorA(int speed) {
    if (_invertA) {
        speed = -speed;
    }

    int magnitude = constrain(
        abs(speed),
        0,
        static_cast<int>(Config::MotorParams::MAX_SPEED)
    );

    analogWrite(_pinEnableA, 0);
    digitalWrite(_pinIn1, speed > 0 ? HIGH : LOW);
    digitalWrite(_pinIn2, speed < 0 ? HIGH : LOW);
    analogWrite(_pinEnableA, magnitude);
}

void MotorController::setMotorB(int speed) {
    if (_invertB) {
        speed = -speed;
    }

    int magnitude = constrain(
        abs(speed),
        0,
        static_cast<int>(Config::MotorParams::MAX_SPEED)
    );

    analogWrite(_pinEnableB, 0);
    digitalWrite(_pinIn3, speed > 0 ? HIGH : LOW);
    digitalWrite(_pinIn4, speed < 0 ? HIGH : LOW);
    analogWrite(_pinEnableB, magnitude);
}

void MotorController::drive(int speedA, int speedB) {
    speedA = constrain(speedA, -255, 255);
    speedB = constrain(speedB, -255, 255);

    // 套用修偏比例
    const int maxSpeed = Config::MotorParams::MAX_SPEED;
    int adjustedA = constrain(
        static_cast<int>(speedA * _trimA),
        -maxSpeed,
        maxSpeed
    );
    int adjustedB = constrain(
        static_cast<int>(speedB * _trimB),
        -maxSpeed,
        maxSpeed
    );

    _currentSpeedA = adjustedA;
    _currentSpeedB = adjustedB;

    setMotorA(adjustedA);
    setMotorB(adjustedB);
}

void MotorController::forward(uint8_t speed) {
    drive(speed, speed);
}

void MotorController::backward(uint8_t speed) {
    drive(-speed, -speed);
}

namespace {

int computeInnerWheelSpeed(uint8_t speed, float turnRatio) {
    const float clampedRatio = constrain(turnRatio, -1.0f, 1.0f);
    return static_cast<int>(speed * clampedRatio);
}

}

void MotorController::turnLeft(uint8_t speed, float turnRatio) {
    drive(computeInnerWheelSpeed(speed, turnRatio), speed); // Motor A (左) 降速，Motor B (右) 等速
}

void MotorController::turnRight(uint8_t speed, float turnRatio) {
    drive(speed, computeInnerWheelSpeed(speed, turnRatio)); // Motor A (左) 等速，Motor B (右) 降速
}

void MotorController::backwardLeft(uint8_t speed, float turnRatio) {
    drive(-computeInnerWheelSpeed(speed, turnRatio), -static_cast<int>(speed)); // Motor A (左) 降速倒退，車尾轉向左後
}

void MotorController::backwardRight(uint8_t speed, float turnRatio) {
    drive(-static_cast<int>(speed), -computeInnerWheelSpeed(speed, turnRatio)); // Motor B (右) 降速倒退，車尾轉向右後
}

void MotorController::spinLeft(uint8_t speed) {
    drive(-speed, speed); // Motor A 後退，Motor B 前進
}

void MotorController::spinRight(uint8_t speed) {
    drive(speed, -speed); // Motor A 前進，Motor B 後退
}

void MotorController::stop() {
    _currentSpeedA = 0;
    _currentSpeedB = 0;
    setMotorA(0);
    setMotorB(0);
}

void MotorController::brake() {
    _currentSpeedA = 0;
    _currentSpeedB = 0;

    // L298N 同一通道兩個方向輸入皆為 HIGH 時短路制動。
    digitalWrite(_pinIn1, HIGH);
    digitalWrite(_pinIn2, HIGH);
    digitalWrite(_pinIn3, HIGH);
    digitalWrite(_pinIn4, HIGH);
    analogWrite(_pinEnableA, 255);
    analogWrite(_pinEnableB, 255);
}
