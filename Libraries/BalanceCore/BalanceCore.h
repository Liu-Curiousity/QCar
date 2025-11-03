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

        auto upright_current = PID_upright.calc(roll_angle);
        auto speed_current = PID_speed.calc(leftWheel.speed - rightWheel.speed);
        leftWheel.setCurrent(upright_current + speed_current);
        rightWheel.setCurrent(-upright_current - speed_current);
    }

private:
    QD4310& leftWheel;
    QD4310& rightWheel;
    PID PID_upright;
    PID PID_speed;

    bool enabled{false};
};

#endif //QCAR_BALANCECORE_H
