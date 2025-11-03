#include "task_public.h"
#include "main.h"
#include "tim.h"
#include "cmsis_os.h"
#include "QD4310.h"
#include "PID.h"
#include "Tripod.h"

constexpr static float yaw_center = 5.58f;   // 云台偏航中心位置,单位: rad
constexpr static float pitch_center = 1.81f; // 云台俯仰中心位置,单位: rad

extern float IMU_angle[3];       // yaw,pitch,roll
extern float offset_x, offset_y; // 视觉偏移量

QD4310 YawMotor(&hcan1, 0x00);   // 云台偏航电机
QD4310 PitchMotor(&hcan1, 0x01); // 云台俯仰电机

Tripod tripod(
    YawMotor, PitchMotor,
    yaw_center, pitch_center,
    PID{
        PID::PID_type::position_type,
        0.1f, 0.002f, 2.1f,
        100, -100,
        1, -1
    },
    0.001f);

PID vision_x_pid{
    PID::PID_type::position_type,
    60.0f, 0.0f, 30.0f,
    10, -10,
    10, -10
};
PID vision_y_pid{
    PID::PID_type::position_type,
    -25.0f, 0.0f, -35.0f,
    10, -10,
    5, -5
};

void CAN_InterfaceInit();

void TripodCtrlTask(void *argument) {
    CAN_InterfaceInit();
    YawMotor.enable();
    PitchMotor.enable();
    // 上电复位云台角度
    YawMotor.setAngle(yaw_center);
    PitchMotor.setAngle(pitch_center);

    osDelay(pdMS_TO_TICKS(2000));
    HAL_GPIO_WritePin(Laser_En_GPIO_Port,Laser_En_Pin, GPIO_PIN_SET); // 使能激光
    HAL_TIM_Base_Start_IT(&htim14);                                   // 开启陀螺仪闭环定时器
    HAL_TIM_Base_Start_IT(&htim13);                                   // 开启视觉闭环定时器
    tripod.enable();
    while (true) {
        osDelay(pdMS_TO_TICKS(2000));
    }
}

void CAN_InterfaceInit() {
    CAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK) Error_Handler();
    if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) Error_Handler();
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan == &hcan1) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
        if (rx_header.StdId >= 0x500 && rx_header.StdId <= 0x508) {
            if (rx_header.StdId == 0x500) {
                YawMotor.update(rx_data);
            } else if (rx_header.StdId == 0x501) {
                PitchMotor.update(rx_data);
            }
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim == &htim14) {
        // 1000Hz
        tripod.Ctrl_ISR(IMU_angle[0]);
    } else if (htim == &htim13) {
        //33.3Hz
        tripod.Ctrl(vision_x_pid.calc(offset_x), vision_y_pid.calc(offset_y));
    }
}
