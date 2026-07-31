/**
  ******************************************************************************
  * @file    puzzle_logic.c
  * @brief   拼图装置非阻塞多轴协同控制状态机
  *          (加入双机反转、CAN通讯安全延时、回零退让、Z轴回零超时保护)
  ******************************************************************************
  */

#include "puzzle_logic.h"
#include "puzzle_config.h"
#include "usart.h"
#include "gpio.h"
#include "QD4310.h"
#include "Emm_V5.h"
#include <math.h>
#include "uart_protocol.h"

/* ---------------------------------------------------------------------------
 * 以下几个宏建议放到 puzzle_config.h 中统一管理、按实际机构调参。
 * 这里用 #ifndef 兜底，避免 puzzle_config.h 还没加对应定义时无法编译。
 * ------------------------------------------------------------------------- */
#ifndef HOMING_BACKOFF_MM
#define HOMING_BACKOFF_MM        3.0f    // 回零撞开关后退让的距离(mm)，需大于开关物理释放行程
#endif

#ifndef HOMING_BACKOFF_TIMEOUT_MS
#define HOMING_BACKOFF_TIMEOUT_MS 500u   // 退让超时兜底时间(ms)，防止开关粘连导致卡死在退让等待态
#endif

#ifndef Z_HOMING_TIMEOUT_MS
#define Z_HOMING_TIMEOUT_MS       5000u  // Z轴回零超时时间(ms)，超时视为开关故障/机械卡滞，进入报警停机
#endif

// --- 全局变量定义 ---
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
    // 1. 加入 static 防止栈内存被销毁；长度由 7 扩展到 8 (容纳双字节 CRC)
    // 结构：AA 55 Len Cmd CRC_L CRC_H 0D 0A
    static uint8_t tx_buf[8] = {0xAA, 0x55, 0x01, CMD_FINISH_ACK, 0x00, 0x00, 0x0D, 0x0A};

    // 2. 动态计算 CRC16。校验范围：AA 55 01 07 (前 4 个字节)
    uint16_t crc = Calculate_CRC16(tx_buf, 4);

    // 3. 填入 CRC (小端模式)
    tx_buf[4] = crc & 0xFF;         // 低字节
    tx_buf[5] = (crc >> 8) & 0xFF;  // 高字节

    // 4. DMA 发送
    HAL_UART_Transmit_DMA(&huart1, tx_buf, 8);
}

/**
  * @brief  【绝对位置模式】控制 X/Y 移动到指定平面坐标
  */
static void Move_XY_NonBlocking(float dest_x, float dest_y) {
    uint8_t dir_x = (dest_x < 0) ? 1 : 0;
    // X轴副轴（ID2）机械反转逻辑：永远与主轴方向相反
    uint8_t dir_x_mirror = (dir_x == 0) ? 1 : 0;

    uint8_t dir_y = (dest_y < 0) ? 1 : 0;

    uint32_t abs_pulses_x = (uint32_t)(fabs(dest_x) * PULSES_PER_MM);
    uint32_t abs_pulses_y = (uint32_t)(fabs(dest_y) * PULSES_PER_MM);

    emm_motor_reached[1] = emm_motor_reached[2] = emm_motor_reached[3] = 0;

    // 加入 1ms 延时保护 CAN 接收端不被冲爆
    Emm_V5_Pos_Control(1, dir_x, X_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_x, 1, 1);
    HAL_Delay(1);
    Emm_V5_Pos_Control(2, dir_x_mirror, X_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_x, 1, 1);
    HAL_Delay(1);
    Emm_V5_Pos_Control(3, dir_y, Y_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_y, 1, 1);
    HAL_Delay(1);

    Emm_V5_Synchronous_motion(0);

    motor_pos_x = dest_x;
    motor_pos_y = dest_y;
}

/**
  * @brief  拼图机主业务状态机
  */
void Puzzle_Task_Run(void)
{
    // ================= 全局硬限位紧急保护 =================
    // 注意：这个保护只有在回零流程结束后，机构已经退让离开开关(见
    // STATE_HOMING_BACKOFF/STATE_HOMING_BACKOFF_WAIT)才是有效的；
    // 如果回零后开关仍处于持续触发状态，这里会在电机刚收到运动指令的
    // 下一次循环里就立刻把它急停掉，表现为"电机不动"。
    if (sys_state == STATE_WAIT_CURR_ARRIVE || sys_state == STATE_WAIT_TARGET_ARRIVE) {
        if (IS_KEY_XL_TRIGGERED() || IS_KEY_XR_TRIGGERED() ||
            IS_KEY_YL_TRIGGERED() || IS_KEY_YR_TRIGGERED()) {

            Emm_V5_Stop_Now(1, 0);
            HAL_Delay(1);
            Emm_V5_Stop_Now(2, 0);
            HAL_Delay(1);
            Emm_V5_Stop_Now(3, 0);

            sys_state = STATE_IDLE;
            return;
        }
    }

    static uint8_t x_homed = 0;
    static uint8_t y_homed = 0;

    // ================= 正常的状态机逻辑 =================
    switch(sys_state) {
        case STATE_IDLE:
            break;

        case STATE_MOVE_TO_CURR:
            Move_XY_NonBlocking(cur_x, cur_y);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_CURR_ARRIVE;
            break;

        case STATE_WAIT_CURR_ARRIVE:
            if (HAL_GetTick() - state_tick > 20) {
                state_tick = HAL_GetTick();
                Emm_V5_Read_Sys_Params(1, S_FLAG);
                HAL_Delay(1);
                Emm_V5_Read_Sys_Params(3, S_FLAG);
                // TODO: X轴副轴(2号电机)目前未参与到位判断，若两台X轴电机因负载
                // 不均出现异步/掉步风险，建议一并读取并校验 emm_motor_reached[2]。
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

        case STATE_ROTATE_AND_MOVE_TARGET: {
            float delta_theta = cur_theta - motor_pos_theta;
            QD4310_SetStepAngle(&Motor_5, delta_theta);
            motor_pos_theta = cur_theta;

            // 与 Move_XY_NonBlocking 内部风格保持一致，加 1ms 延时保护 CAN 接收端
            HAL_Delay(1);

            Move_XY_NonBlocking(tgt_x, tgt_y);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_TARGET_ARRIVE;
            break;
        }

        case STATE_WAIT_TARGET_ARRIVE:
            if (HAL_GetTick() - state_tick > 20) {
                state_tick = HAL_GetTick();
                Emm_V5_Read_Sys_Params(1, S_FLAG);
                HAL_Delay(1);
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

        /* ==================== 阶段 3：原点回零流程 ==================== */
        case STATE_HOMING_START:
            x_homed = 0;
            y_homed = 0;

            // X轴的 1 号与 2 号必须反转，同时加入 1ms 延时
            Emm_V5_Vel_Control(1, 0, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            HAL_Delay(1);

            Emm_V5_Synchronous_motion(0);
            sys_state = STATE_HOMING_WAIT_XY;
            break;

        case STATE_HOMING_WAIT_XY:
            if (!x_homed && IS_KEY_XL_TRIGGERED()) {
                Emm_V5_Stop_Now(1, 0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(2, 0);
                x_homed = 1;
            }
            if (!y_homed && IS_KEY_YR_TRIGGERED()) {
                Emm_V5_Stop_Now(3, 0);
                y_homed = 1;
            }

            if (x_homed && y_homed) {
                // 在撞开关的位置先清零一次坐标，把"开关触发点"标定为坐标0，
                // 这样下面的退让距离才能用绝对位置模式准确地移动指定距离。
                Emm_V5_Reset_CurPos_To_Zero(1);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(2);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(3);

                motor_pos_x = 0;
                motor_pos_y = 0;

                sys_state = STATE_HOMING_BACKOFF;
            }
            break;

        case STATE_HOMING_BACKOFF:
            // 退让方向与撞开关时的方向相反：
            // X轴回零用 dir=0(对应 dest_x>=0)撞上 KEY_XL，故退让给负值(dir=1)反向离开；
            // Y轴回零用 dir=1(对应 dest_y<0)撞上 KEY_YR，故退让给正值(dir=0)反向离开。
            // 若实际装机后发现退让方向反了(比如退让后开关反而触发得更狠)，
            // 把下面两个符号对调即可。
            Move_XY_NonBlocking(-HOMING_BACKOFF_MM, +HOMING_BACKOFF_MM);
            state_tick = HAL_GetTick();
            sys_state = STATE_HOMING_BACKOFF_WAIT;
            break;

        case STATE_HOMING_BACKOFF_WAIT:
            // 用"开关已释放"作为主要判据，超时作为兜底(防止开关粘连/接线问题导致死等)
            if ((!IS_KEY_XL_TRIGGERED() && !IS_KEY_YR_TRIGGERED())
                 || (HAL_GetTick() - state_tick > HOMING_BACKOFF_TIMEOUT_MS)) {

                // 退让完成后，在这个"安全脱离开关"的位置重新清零坐标系。
                // 这一步很关键：如果不重新清零，后续坐标系的(0,0)仍然停留在
                // 开关触发点上，用户一旦下发 x=0 或 y=0 就会立刻再次顶上限位
                // 开关，触发前面的硬限位急停保护。
                Emm_V5_Reset_CurPos_To_Zero(1);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(2);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(3);

                motor_pos_x = 0;
                motor_pos_y = 0;

                sys_state = STATE_HOMING_Z_DOWN;
                state_tick = HAL_GetTick(); // 供下面 Z 轴回零超时保护计时使用
            }
            break;

        case STATE_HOMING_Z_DOWN:
            QD4310_SetSpeed(&Motor_4, -Z_AXIS_DOWN_SPEED);

            if (IS_KEY_Z_TRIGGERED()) {
                QD4310_SetSpeed(&Motor_4, 0.0f);
                state_tick = HAL_GetTick();
                sys_state = STATE_HOMING_Z_UP;
            }
            else if (HAL_GetTick() - state_tick > Z_HOMING_TIMEOUT_MS) {
                // Z轴限位开关迟迟未触发：可能开关故障、接线松动或机械卡滞，
                // 继续下压有撞坏机构/夹手风险，立即停止并进入报警状态。
                QD4310_SetSpeed(&Motor_4, 0.0f);
                sys_state = STATE_FAULT_TIMEOUT;
            }
            break;

        case STATE_HOMING_Z_UP:
            if (HAL_GetTick() - state_tick > 100) {
                QD4310_SetStepAngle(&Motor_4, Z_AXIS_LIFT_RAD);
                sys_state = STATE_IDLE;
            }
            break;

        /* ==================== 异常报警状态 ==================== */
        case STATE_FAULT_TIMEOUT: {
            // 停机报警状态：只在首次进入时发一次停止指令，避免每次循环都
            // 往CAN总线灌相同的停止帧。
            // 注意：目前 uart_protocol.c 收到新指令会直接改写 sys_state，
            // 会绕过这里的报警状态；如果需要"报警后必须人工确认才能继续"，
            // 建议后续在协议层加一条"清故障/复位"指令，并在收到普通运行
            // 指令时先判断 sys_state == STATE_FAULT_TIMEOUT 就拒绝执行。
            static uint8_t fault_stop_issued = 0;
            if (!fault_stop_issued) {
                Emm_V5_Stop_Now(1, 0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(2, 0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(3, 0);
                QD4310_SetSpeed(&Motor_4, 0.0f);
                fault_stop_issued = 1;
            }
            break;
        }
    }
}