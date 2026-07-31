#ifndef __CAN_H
#define __CAN_H

#include "main.h"
#include <stdbool.h>

extern CAN_HandleTypeDef hcan;
void MX_CAN_Init(void);

typedef struct {
    CAN_RxHeaderTypeDef RxHeader; // 已移除 __IO
    uint8_t             RxData[8];
    CAN_TxHeaderTypeDef TxHeader; // 已移除 __IO
    uint8_t             TxData[8];
    volatile bool       rxFrameFlag; // 只有标志位需要 volatile
} CAN_t;

extern CAN_t can; // 这里声明也要一致，不要加 __IO

void can_SendCmd(uint8_t *cmd, uint8_t len);

#endif
