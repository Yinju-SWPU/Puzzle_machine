#ifndef __BOARD_H
#define __BOARD_H

/* 1. 替换头文件依赖 */
#include "main.h"      // main.h 包含了 HAL 库头文件 (如 stm32f1xx_hal.h)
#include "can.h"       // 包含 CAN 驱动接口

/**********************************************************
***	Emm_V5.0 步进闭环控制例程 (HAL库移植版)
**********************************************************/

/* * 注意：在 HAL 库中，nvic_init、clock_init 和 usart_init 
 * 通常已由 CubeMX 在 main.c 中生成的 SystemClock_Config() 
 * 以及 MX_xxx_Init() 函数实现。
 */

// 如果你需要保留原有的接口风格，可以将 HAL 的初始化函数封装进来
void board_init(void);

#endif
