#include "can.h"

extern CAN_HandleTypeDef hcan; 
CAN_t can = {0};

/**
  * @brief  CAN 发送指令 (严格同步标准库扩展帧逻辑)
  * @param  cmd: 指令数组 [0]地址, [1]功能码, [2...]数据
  * @param  len: 指令总长度
  */
void can_SendCmd(uint8_t *cmd, uint8_t len)
{
    uint32_t TxMailbox;
    uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;

    // 除去地址(cmd[0])和功能码(cmd[1])后的数据长度
    j = len - 2;

    // 清零发送结构体，防止数据残留
    can.TxHeader.StdId = 0x00;
    can.TxHeader.RTR = CAN_RTR_DATA;
    can.TxHeader.IDE = CAN_ID_EXT; // 关键：使用扩展帧
    can.TxHeader.TransmitGlobalTime = DISABLE;

    // 循环发送，处理分包逻辑
    while(i < j)
    {
        // 剩余待发送数据个数
        k = j - i;

        // 拼接扩展 ID: (地址 << 8) | 包序号
        can.TxHeader.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
        
        // Data[0] 固定为功能码
        can.TxData[0] = cmd[1];

        // 分包逻辑处理
        if(k < 7) // 剩余数据小于7个字节 (加上功能码共计 < 8字节)
        {
            for(l = 0; l < k; l++, i++) 
            { 
                can.TxData[l + 1] = cmd[i + 2]; 
            } 
            can.TxHeader.DLC = k + 1;
        }
        else // 剩余数据较多，本包发满8个字节 (1个功能码 + 7个数据位)
        {
            for(l = 0; l < 7; l++, i++) 
            { 
                can.TxData[l + 1] = cmd[i + 2]; 
            } 
            can.TxHeader.DLC = 8;
        }

        // 等待邮箱空闲
        while(HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0);

        // 发送数据
        if (HAL_CAN_AddTxMessage(&hcan, &can.TxHeader, can.TxData, &TxMailbox) != HAL_OK)
        {
            // 如果发送失败，通常是总线硬件问题
            Error_Handler();
        }

        // 包序号递增
        ++packNum;
    }
}
