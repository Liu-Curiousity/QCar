#include "task_public.h"
#include "main.h"
#include "cmsis_os.h"
#include "QD4310.h"
#include "PID.h"
#include "BalanceCore.h"

extern float INS_angle[3]; // yaw,pitch,roll

QD4310 leftWheel(&hcan1, 0x00);  // 左轮电机
QD4310 rightWheel(&hcan1, 0x01); // 右轮电机

BalanceCore balance(
    leftWheel, rightWheel,
    PID{
        PID::PID_type::position_type,
        0.08f, 0.0f, 1.6f,
        100, -100,
        0.5, -0.5
    },
    PID{
        PID::PID_type::position_type,
        0.0f, -0.0003f, 0.0f,
        10000, -10000,
        15, -15
    });

void CAN_InterfaceInit();

void TripodCtrlTask(void *argument) {
    CAN_InterfaceInit();

    osDelay(pdMS_TO_TICKS(1000));
    balance.enable();
    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}
        balance.Ctrl_ISR(INS_angle[2]);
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
                leftWheel.update(rx_data);
            } else if (rx_header.StdId == 0x501) {
                rightWheel.update(rx_data);
            }
        }
    }
}
