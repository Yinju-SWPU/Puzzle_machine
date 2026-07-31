#ifndef __PUZZLE_CONFIG_H
#define __PUZZLE_CONFIG_H

#include "main.h"
#include "gpio.h"

/* ---------------- 1. 电机速度与加减速配置 ---------------- */
#define X_AXIS_SPEED        1500  // X轴默认运行速度 (RPM)
#define Y_AXIS_SPEED        1500  // Y轴默认运行速度 (RPM)
#define XY_AXIS_ACCEL       15    // XY轴加速度档位 (0-255)
#define XY_HOMING_SPEED     300   // XY轴回零触碰微动时的慢速 (RPM)

#define Z_AXIS_DOWN_SPEED   100.0f // Z轴下降速度 (RPM)
#define Z_AXIS_LIFT_RAD     2.0f   // Z轴抬起固定弧度

/* ---------------- 2. 机械与脉冲物理映射 ---------------- */
#define PULLEY_DIAMETER     14.0f  // 皮带轮直径 (mm)
#define PI_CONST            3.14159265f
#define EMM_PULSES_PER_REV  3200.0f // 张大头16细分下的一圈脉冲数
#define PULSES_PER_MM       (EMM_PULSES_PER_REV / (PULLEY_DIAMETER * PI_CONST)) // 脉冲/mm

/* ---------------- 3. 微动开关与继电器映射 ---------------- */
// 根据你的 CubeMX 引脚 Label 绑定微动开关 (低电平触发)
#define IS_KEY_Z_TRIGGERED()  (HAL_GPIO_ReadPin(KEY_Z_GPIO_Port, KEY_Z_Pin) == GPIO_PIN_RESET)
#define IS_KEY_XL_TRIGGERED() (HAL_GPIO_ReadPin(KEY_XL_GPIO_Port, KEY_XL_Pin) == GPIO_PIN_RESET)
#define IS_KEY_XR_TRIGGERED() (HAL_GPIO_ReadPin(KEY_XR_GPIO_Port, KEY_XR_Pin) == GPIO_PIN_RESET)
#define IS_KEY_YL_TRIGGERED() (HAL_GPIO_ReadPin(KEY_YL_GPIO_Port, KEY_YL_Pin) == GPIO_PIN_RESET)
#define IS_KEY_YR_TRIGGERED() (HAL_GPIO_ReadPin(KEY_YR_GPIO_Port, KEY_YR_Pin) == GPIO_PIN_RESET)

// 电磁铁继电器 (假设绑定在 PA0，请根据实际接线引脚修改)
#define RELAY_GPIO_PORT       GPIOA
#define RELAY_PIN             GPIO_PIN_0
#define RELAY_ON()            HAL_GPIO_WritePin(RELAY_GPIO_PORT, RELAY_PIN, GPIO_PIN_SET)
#define RELAY_OFF()           HAL_GPIO_WritePin(RELAY_GPIO_PORT, RELAY_PIN, GPIO_PIN_RESET)

/* ---------------- 4. 串口协议控制字 ---------------- */
#define CMD_START_RUN       0x06
#define CMD_FINISH_ACK      0x07
#define CMD_GO_HOME         0x08

#endif