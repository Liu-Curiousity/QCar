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

        roll = wrap(roll_angle, -180.0f, 180.0f);
        speed = speedFilter(leftWheel.speed - rightWheel.speed);
        upright_roll = PID_speed.calc(speed);

        float error_roll_angle = wrap(roll - upright_roll, -180.0f, 180.0f);
        auto upright_current = PID_upright.calc(error_roll_angle);
        leftWheel.setCurrent(upright_current);
        rightWheel.setCurrent(-upright_current);
    }

private:
    QD4310& leftWheel;
    QD4310& rightWheel;
    PID PID_upright;
    PID PID_speed;

    bool enabled{false};
    float speed{0};        // 速度,单位: rpm
    float roll{0};         // 滚转角,单位: 度
    float upright_roll{0}; // 直立目标滚转角,单位: 度

    LowPassFilter_2_Order speedFilter{0.001, 50}; // 速度滤波器

    static float wrap(float value, const float min, const float max) {
        value = std::fmod(value - min, max - min);
        if (value < 0) {
            value += max - min;
        }
        return value + min;
    }
};

#endif //QCAR_BALANCECORE_H
