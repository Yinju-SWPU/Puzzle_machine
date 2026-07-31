#include "board.h"
#include "can.h"

/**********************************************************
***	Emm_V5.0 基础板级配置 (HAL库版)
**********************************************************/

/* 引用外部 CAN 句柄 */
extern CAN_HandleTypeDef hcan;

/**
  * @brief  配置 CAN 过滤器（接收所有消息）
  */
static void CAN1_Filter_Config(void)
{
    CAN_FilterTypeDef sFilterConfig;

    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;

    /* ID 全部设为 0 */
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;

    /* 掩码全部设为 0 
       注意：在某些 HAL 版本中，即便 Mask 为 0，
       如果 FilterIdLow 的 IDE 位不匹配，也可能收不到扩展帧。
       将整个 32 位掩码设为 0 是最保险的“全通”模式。 */
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000; 

    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}
/**
  * @brief  板级初始化封装
  * @note   此函数在 main.c 中调用，放在 MX_CAN_Init 之后
  */
void board_init(void)
{
    /* 1. 配置过滤器 */
    CAN1_Filter_Config();

    /* 2. 启动 CAN 外设 */
    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        Error_Handler();
    }

    /* 3. 使能接收中断通知 (FIFO0 消息挂起中断) */
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
}
