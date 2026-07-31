/**
  ******************************************************************************
  * @file    puzzle_logic.c
  * @brief   拼图装置非阻塞多轴协同控制状态机
  ******************************************************************************
  */

#include "puzzle_logic.h"
#include "puzzle_config.h"
#include "usart.h"
#include "gpio.h"
#include "QD4310.h"
#include "Emm_V5.h"
#include <math.h>

// --- 全局变量定义 ---
// 将初始状态设定为 STATE_HOMING_START，实现上电即自动回零
PuzzleState_t sys_state = STATE_HOMING_START;
static uint32_t state_tick = 0;

// 上位机下发的逻辑坐标
float cur_x = 0, cur_y = 0, cur_theta = 0;
float tgt_x = 0, tgt_y = 0;

// 单片机内部记录的电机当前物理坐标
static float motor_pos_x = 0, motor_pos_y = 0, motor_pos_theta = 0;

// 引入外部电机句柄及到位标志位数组
extern QD4310_t Motor_4;
extern QD4310_t Motor_5;
extern volatile uint8_t emm_motor_reached[4];

/**
  * @brief  向树莓派发送单次拼图任务完成的应答包
  */
void Send_Finish_Ack_To_Pi(void) {
    uint8_t tx_buf[7] = {0xAA, 0x55, 0x01, CMD_FINISH_ACK, 0x00, 0x0D, 0x0A};
    tx_buf[4] = CMD_FINISH_ACK;
    HAL_UART_Transmit_DMA(&huart1, tx_buf, 7);
}

/**
  * @brief  【绝对位置模式】控制 X/Y 移动到指定平面坐标
  * @param  dest_x: X轴目标物理坐标 (mm)
  * @param  dest_y: Y轴目标物理坐标 (mm)
  */
static void Move_XY_NonBlocking(float dest_x, float dest_y) {
    // 1. 绝对位置模式下，dir 的 0 和 1 代表目标坐标的正负方向
    uint8_t dir_x = (dest_x < 0) ? 1 : 0;
    uint8_t dir_y = (dest_y < 0) ? 1 : 0;

    // 2. 绝对位置模式下，直接下发目标坐标绝对值对应的脉冲数即可
    uint32_t abs_pulses_x = (uint32_t)(fabs(dest_x) * PULSES_PER_MM);
    uint32_t abs_pulses_y = (uint32_t)(fabs(dest_y) * PULSES_PER_MM);

    // 3. 清除上一轮的到位标志位
    emm_motor_reached[1] = emm_motor_reached[2] = emm_motor_reached[3] = 0;

    // 4. 发送位置指令：第 6 个参数 (raF) 设为 1，代表开启【绝对位置模式】
    Emm_V5_Pos_Control(1, dir_x, X_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_x, 1, 1);
    Emm_V5_Pos_Control(2, dir_x, X_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_x, 1, 1);
    Emm_V5_Pos_Control(3, dir_y, Y_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_y, 1, 1);

    // 5. 广播同步执行
    Emm_V5_Synchronous_motion(0);

    // 更新内部记录的物理坐标
    motor_pos_x = dest_x;
    motor_pos_y = dest_y;
}

/**
  * @brief  拼图机主业务状态机 (需在 main 的 while(1) 中高频调用)
  */
void Puzzle_Task_Run(void)
{
    // ================= 全局硬限位紧急保护 =================
    if (sys_state == STATE_WAIT_CURR_ARRIVE || sys_state == STATE_WAIT_TARGET_ARRIVE) {
        if (IS_KEY_XL_TRIGGERED() || IS_KEY_XR_TRIGGERED() ||
            IS_KEY_YL_TRIGGERED() || IS_KEY_YR_TRIGGERED()) {
            Emm_V5_Stop_Now(1, 0);
            Emm_V5_Stop_Now(2, 0);
            Emm_V5_Stop_Now(3, 0);
            sys_state = STATE_IDLE;
            return;
        }
    }

    // 记录回零过程中的单轴完成标志
    static uint8_t x_homed = 0;
    static uint8_t y_homed = 0;

    // ================= 正常的状态机逻辑 =================
    switch(sys_state) {
        case STATE_IDLE:
            break;

        /* ==================== 阶段 1：移动到碎片上方并抓取 ==================== */
        case STATE_MOVE_TO_CURR:
            Move_XY_NonBlocking(cur_x, cur_y);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_CURR_ARRIVE;
            break;

        case STATE_WAIT_CURR_ARRIVE:
            if (HAL_GetTick() - state_tick > 20) {
                state_tick = HAL_GetTick();
                Emm_V5_Read_Sys_Params(1, S_FLAG);
                Emm_V5_Read_Sys_Params(3, S_FLAG);
            }
            if (emm_motor_reached[1] && emm_motor_reached[3]) {
                sys_state = STATE_Z_DOWN_CATCH;
            }
            break;

        case STATE_Z_DOWN_CATCH:
            QD4310_SetSpeed(&Motor_4, -Z_AXIS_DOWN_SPEED);
            sys_state = STATE_WAIT_Z_DOWN_CATCH;
            break;

        case STATE_WAIT_Z_DOWN_CATCH:
            if (IS_KEY_Z_TRIGGERED()) {
                QD4310_SetSpeed(&Motor_4, 0.0f);
                RELAY_ON();
                state_tick = HAL_GetTick();
                sys_state = STATE_Z_UP_CATCH;
            }
            break;

        case STATE_Z_UP_CATCH:
            if (HAL_GetTick() - state_tick > 100) {
                QD4310_SetStepAngle(&Motor_4, Z_AXIS_LIFT_RAD);
                state_tick = HAL_GetTick();
                sys_state = STATE_WAIT_Z_UP_CATCH;
            }
            break;

        case STATE_WAIT_Z_UP_CATCH:
            if (HAL_GetTick() - state_tick > 300) {
                sys_state = STATE_ROTATE_AND_MOVE_TARGET;
            }
            break;

        /* ==================== 阶段 2：旋转校正，移动到目标位并放置 ==================== */
        case STATE_ROTATE_AND_MOVE_TARGET: {
            float delta_theta = cur_theta - motor_pos_theta;
            QD4310_SetStepAngle(&Motor_5, delta_theta);
            motor_pos_theta = cur_theta;

            Move_XY_NonBlocking(tgt_x, tgt_y);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_TARGET_ARRIVE;
            break;
        }

        case STATE_WAIT_TARGET_ARRIVE:
            if (HAL_GetTick() - state_tick > 20) {
                state_tick = HAL_GetTick();
                Emm_V5_Read_Sys_Params(1, S_FLAG);
                Emm_V5_Read_Sys_Params(3, S_FLAG);
            }
            if (emm_motor_reached[1] && emm_motor_reached[3]) {
                sys_state = STATE_Z_DOWN_RELEASE;
            }
            break;

        case STATE_Z_DOWN_RELEASE:
            QD4310_SetSpeed(&Motor_4, -Z_AXIS_DOWN_SPEED);
            sys_state = STATE_WAIT_Z_DOWN_RELEASE;
            break;

        case STATE_WAIT_Z_DOWN_RELEASE:
            if (IS_KEY_Z_TRIGGERED()) {
                QD4310_SetSpeed(&Motor_4, 0.0f);
                RELAY_OFF();
                state_tick = HAL_GetTick();
                sys_state = STATE_Z_UP_RELEASE;
            }
            break;

        case STATE_Z_UP_RELEASE:
            if (HAL_GetTick() - state_tick > 100) {
                QD4310_SetStepAngle(&Motor_4, Z_AXIS_LIFT_RAD);
                state_tick = HAL_GetTick();
                sys_state = STATE_WAIT_Z_UP_RELEASE;
            }
            break;

        case STATE_WAIT_Z_UP_RELEASE:
            if (HAL_GetTick() - state_tick > 300) {
                Send_Finish_Ack_To_Pi();
                sys_state = STATE_IDLE;
            }
            break;

        /* ==================== 阶段 3：原点回零流程 (上电或收到归零指令时触发) ==================== */
        case STATE_HOMING_START:
            // 重置单轴完成标志
            x_homed = 0;
            y_homed = 0;

            Emm_V5_Vel_Control(1, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            Emm_V5_Vel_Control(2, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            Emm_V5_Vel_Control(3, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            Emm_V5_Synchronous_motion(0);
            sys_state = STATE_HOMING_WAIT_XY;
            break;

        case STATE_HOMING_WAIT_XY:
            // 使用标志位拦截：压到限位只发一次急停指令
            if (!x_homed && IS_KEY_XL_TRIGGERED()) {
                Emm_V5_Stop_Now(1, 0);
                Emm_V5_Stop_Now(2, 0);
                x_homed = 1;
            }
            if (!y_homed && IS_KEY_YR_TRIGGERED()) {
                Emm_V5_Stop_Now(3, 0);
                y_homed = 1;
            }

            // X 和 Y 两轴都安全停机后
            if (x_homed && y_homed) {
                motor_pos_x = 0;
                motor_pos_y = 0;

                // 将张大头驱动器内部寄存器的位置强行清零
                Emm_V5_Reset_CurPos_To_Zero(1);
                Emm_V5_Reset_CurPos_To_Zero(2);
                Emm_V5_Reset_CurPos_To_Zero(3);

                sys_state = STATE_HOMING_Z_DOWN;
            }
            break;

        case STATE_HOMING_Z_DOWN:
            QD4310_SetSpeed(&Motor_4, -Z_AXIS_DOWN_SPEED);
            if (IS_KEY_Z_TRIGGERED()) {
                QD4310_SetSpeed(&Motor_4, 0.0f);
                state_tick = HAL_GetTick();
                sys_state = STATE_HOMING_Z_UP;
            }
            break;

        case STATE_HOMING_Z_UP:
            if (HAL_GetTick() - state_tick > 100) {
                QD4310_SetStepAngle(&Motor_4, Z_AXIS_LIFT_RAD);
                sys_state = STATE_IDLE;
            }
            break;
    }
}