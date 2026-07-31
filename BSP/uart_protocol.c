/**
  ******************************************************************************
  * @file    uart_protocol.c
  * @brief   上位机(树莓派)串口通信协议解析与 DMA 环形缓冲区处理模块
  ******************************************************************************
  */

#include "uart_protocol.h"
#include "puzzle_logic.h"
#include "puzzle_config.h"
#include "usart.h" // 引入 hdma_usart1_rx 用于查询 DMA 剩余数量
#include <string.h>
#include "dma.h"

// --- 引入外部的 DMA 句柄 ---
extern DMA_HandleTypeDef hdma_usart1_rx;

// DMA 接收环形缓冲区定义
uint8_t rx_dma_buf[RX_BUFFER_SIZE];
uint32_t rx_read_ptr = 0; // 软件读指针，指向下一个要处理的字节

/**
  * @brief  解析上位机下发的运行坐标数据 (Payload = 20 Bytes)
  * @param  payload: 指向有效载荷起始位置的指针
  * @note   数据格式：当前X(4B) + 当前Y(4B) + 旋转角度Theta(4B) + 目标X(4B) + 目标Y(4B)
  */
static void Parse_Run_Command(uint8_t* payload) {
    // 使用 memcpy 直接将 4个字节的内存数据强转并赋值给 float 浮点数变量
    memcpy(&cur_x, payload + 0,  4);
    memcpy(&cur_y, payload + 4,  4);
    memcpy(&cur_theta, payload + 8,  4);
    memcpy(&tgt_x, payload + 12, 4);
    memcpy(&tgt_y, payload + 16, 4);

    // 数据解析完毕，触发状态机进入第一阶段：前往当前位置抓取拼图
    sys_state = STATE_MOVE_TO_CURR;
}

/**
  * @brief  串口 DMA 环形缓冲区轮询处理函数 (需在 main 的 while(1) 中高频调用)
  * @note   使用非阻塞方式扫包，寻找 0xAA 0x55 帧头并校验长度与帧尾
  */
void UART_RingBuf_Poll(void)
{
    // 获取当前 DMA 的硬件写指针位置
    // 计算公式：总容量 - 剩余传输数量 = 当前已经写入的相对偏移量
    uint32_t write_ptr = RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);

    // 当读指针追上写指针时，说明缓冲区内没有新数据了
    while (rx_read_ptr != write_ptr) {

        // 1. 寻找帧头一：0xAA
        if (rx_dma_buf[rx_read_ptr] == 0xAA) {

            // 预测下一个字节的索引 (环形回卷)
            uint32_t nxt = (rx_read_ptr + 1) % RX_BUFFER_SIZE;

            // 2. 寻找帧头二：0x55
            if (rx_dma_buf[nxt] == 0x55) {

                // 3. 获取数据长度域 (Len)
                uint32_t len_idx = (rx_read_ptr + 2) % RX_BUFFER_SIZE;
                uint8_t len = rx_dma_buf[len_idx];

                // 4. 计算整帧的理论总长度：3字节头(AA 55 Len) + Len(Cmd+Payload) + 1字节校验 + 2字节尾(0D 0A)
                uint32_t frame_total_len = 3 + len + 3;

                // 计算当前环形缓冲区内【尚未处理】的数据量
                uint32_t available_data = (write_ptr >= rx_read_ptr) ?
                                          (write_ptr - rx_read_ptr) :
                                          (RX_BUFFER_SIZE - rx_read_ptr + write_ptr);

                // 5. 判断当前收到的数据够不够一整帧
                if (available_data >= frame_total_len) {

                    // --- 数据够一帧，将其提取到线性缓存中方便处理 ---
                    uint8_t frame_buf[30]; // 拼图协议最大长度不到30，此处固定分配即可
                    for (int i = 0; i < frame_total_len; i++) {
                        frame_buf[i] = rx_dma_buf[(rx_read_ptr + i) % RX_BUFFER_SIZE];
                    }

                    // 6. 校验帧尾是否为 0x0D 0x0A (\r\n)
                    uint8_t expected_tail1 = frame_buf[frame_total_len - 2];
                    uint8_t expected_tail2 = frame_buf[frame_total_len - 1];

                    if (expected_tail1 == 0x0D && expected_tail2 == 0x0A) {

                        // (注：如需增加 CRC16 校验，可在此处对 frame_buf[0] 到 frame_buf[frame_total_len-4] 进行计算对比)

                        uint8_t cmd = frame_buf[3]; // 获取命令控制字

                        // 7. 路由指令：根据 Cmd 进行不同的动作
                        if (cmd == CMD_START_RUN && len == 0x15) {
                            // 收到运动指令：Cmd(1字节) + Payload(4*5=20字节) = 21字节 (0x15)
                            Parse_Run_Command(&frame_buf[4]);
                        }
                        else if (cmd == CMD_GO_HOME) {
                            // 收到回零指令，切入回零状态机
                            sys_state = STATE_HOMING_START;
                        }

                        // 处理成功，直接将读指针跳过这整一帧数据
                        rx_read_ptr = (rx_read_ptr + frame_total_len) % RX_BUFFER_SIZE;
                        continue; // 继续解析缓冲区里的下一帧
                    }
                } else {
                    // 如果发现包头，但数据长度还没收全一帧，跳出循环，等待 DMA 继续搬运
                    break;
                }
            }
        }
        // 如果当前字节不是包头，或者包头不匹配，读指针向后推一个字节，继续寻找
        rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
    }
}