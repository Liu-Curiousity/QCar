/**
 * @brief 		BalanceCore.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2025/11/4
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2025/11/4
 * */

#ifndef QCAR_BALANCECORE_H
#define QCAR_BALANCECORE_H

#include "QD4310.h"
#include "PID.h"
#include "filters.h"

class BalanceCore {
public:
    BalanceCore(QD4310& leftWheel, QD4310& rightWheel, const PID& PID_upright, const PID& PID_speed) :
        leftWheel(leftWheel), rightWheel(rightWheel), PID_upright(PID_upright), PID_speed(PID_speed) {}

    void enable() {
        leftWheel.enable();
        rightWheel.enable();
        enabled = true;
    }

    void disable() {
        leftWheel.setCurrent(0);
        rightWheel.setCurrent(0);
        leftWheel.disable();
        rightWheel.disable();
        enabled = false;
    }

    /**
     * @param roll_angle imu测量的偏航角度,单位:度
     */
    void Ctrl_ISR(const float roll_angle) {
        if (!enabled) return;

        roll = wrap(roll_angle + numbers::pi_v<float>, -numbers::pi_v<float>, numbers::pi_v<float>);
        speed = (leftWheel.speed - rightWheel.speed) / 2 / 60 * numbers::pi_v<float> * 0.065f;
        x += speed * 0.001f;
        x=std::clamp(x, -0.07f, 0.07f);
        droll = (roll - last_roll) / 0.001f;
        last_roll = roll;

        torque = -(K[0] * x + K[1] * speed + K[2] * roll + K[3] * droll);
        float current = torque / 0.27;
        leftWheel.setCurrent(current);
        rightWheel.setCurrent(-current);
    }

private:
    QD4310& leftWheel;
    QD4310& rightWheel;
    PID PID_upright;
    PID PID_speed;

    bool enabled{false};
    float x{0};         // 位置,单位: m
    float speed{0};     // 速度,单位: m/s
    float roll{0};      // 滚转角,单位: rad
    float last_roll{0}; // 上一次滚转角,单位: rad
    float droll{0};     // 滚转角加速度,单位: rad/s
    float torque{0};    // 扭矩,单位: N·m

    float K[4]{-1.1180, -0.3602, 0.8670, 0.0391};
    // float K[4]{-4.0825, -0.8916, 1.3302, 0.0820}; // 带载(台灯开关)参数

    static float wrap(float value, const float min, const float max) {
        value = std::fmod(value - min, max - min);
        if (value < 0) {
            value += max - min;
        }
        return value + min;
    }
};

#endif //QCAR_BALANCECORE_H
