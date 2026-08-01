#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
puzzle_host_simulator.py
拼图机上位机模拟器（用于测试 STM32 下位机 uart_protocol.c 的通信协议）

协议格式（与固件 uart_protocol.c / puzzle_config.h 保持一致）：
    AA 55 LEN CMD [PAYLOAD...] CRC_L CRC_H 0D 0A
    - AA 55         : 帧头
    - LEN           : CMD字节 + PAYLOAD字节数之和（不含AA55/CRC/帧尾）
    - CMD           : 指令码
    - PAYLOAD       : 可变长负载
    - CRC_L/CRC_H   : 对 [AA 55 LEN CMD PAYLOAD] 做 Modbus CRC16，小端序填入
    - 0D 0A         : 帧尾

下位机收到合法帧（CRC 校验通过）后会原样回一帧 ACK（把 AA 改成 BB）。
下位机每完成一次拼图搬运任务，会主动上报一帧 CMD_FINISH_ACK(0x07)。

依赖：pip install pyserial --break-system-packages   (或去掉 --break-system-packages 视环境而定)
"""

import sys
import time
import struct
import threading

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("未检测到 pyserial，请先安装：pip install pyserial")
    sys.exit(1)

# ------------------------------------------------------------------
# 协议常量（需与 puzzle_config.h 保持一致）
# ------------------------------------------------------------------
CMD_START_RUN  = 0x06
CMD_FINISH_ACK = 0x07
CMD_GO_HOME    = 0x08

FRAME_HEAD_TX = 0xAA   # 上位机 -> 下位机
FRAME_HEAD_RX_ACK = 0xBB  # 下位机对下发指令的原包 ACK
FRAME_MAGIC2  = 0x55
FRAME_TAIL    = b'\x0D\x0A'


# ------------------------------------------------------------------
# CRC16 (Modbus)，与固件 Calculate_CRC16() 完全一致
# ------------------------------------------------------------------
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_frame(cmd: int, payload: bytes = b'') -> bytes:
    """按固件协议组一帧完整数据（含CRC和帧尾）"""
    length = 1 + len(payload)  # CMD(1字节) + payload
    if length > 30:
        raise ValueError("payload 过长，超出固件 len>30 的丢弃阈值")
    body = bytes([FRAME_HEAD_TX, FRAME_MAGIC2, length, cmd]) + payload
    crc = crc16_modbus(body)
    crc_bytes = bytes([crc & 0xFF, (crc >> 8) & 0xFF])  # 小端
    return body + crc_bytes + FRAME_TAIL


def build_start_run_frame(cur_x, cur_y, cur_theta, tgt_x, tgt_y) -> bytes:
    """
    对应固件 Parse_Run_Command():
        cur_x, cur_y, cur_theta, tgt_x, tgt_y 各占4字节 float，小端，共20字节
    """
    payload = struct.pack('<5f', cur_x, cur_y, cur_theta, tgt_x, tgt_y)
    return build_frame(CMD_START_RUN, payload)


def build_go_home_frame() -> bytes:
    return build_frame(CMD_GO_HOME)


def frame_hex(frame: bytes) -> str:
    return ' '.join(f'{b:02X}' for b in frame)


# ------------------------------------------------------------------
# 串口接收线程：持续解析下位机发来的帧（ACK / 完成上报）并打印
# ------------------------------------------------------------------
class RxParser:
    """
    极简版接收状态机，逻辑上和固件 UART_RingBuf_Poll() 对称：
    找 AA/BB 55 起始 -> 读长度 -> 收满一帧 -> 校验帧尾+CRC -> 打印结果
    """
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf.extend(data)
        while True:
            frame = self._try_extract_one_frame()
            if frame is None:
                break
            self._handle_frame(frame)

    def _try_extract_one_frame(self):
        buf = self.buf
        # 丢弃开头不是 AA/BB 的垃圾字节
        while len(buf) > 0 and buf[0] not in (FRAME_HEAD_TX, FRAME_HEAD_RX_ACK):
            del buf[0]

        if len(buf) < 3:
            return None
        if buf[1] != FRAME_MAGIC2:
            del buf[0]
            return None

        length = buf[2]
        if length > 30:
            del buf[0]
            return None

        frame_total_len = 3 + length + 4  # 帧头(3) + payload(len) + crc(2) + tail(2)
        if len(buf) < frame_total_len:
            return None  # 还没收完整，等下次

        frame = bytes(buf[:frame_total_len])
        del buf[:frame_total_len]
        return frame

    def _handle_frame(self, frame: bytes):
        length = frame[2]
        cmd = frame[3]
        payload = frame[4:4 + length - 1]
        crc_rx = frame[3 + length] | (frame[3 + length + 1] << 8)
        crc_calc = crc16_modbus(frame[0:3 + length])
        tail_ok = frame[-2:] == FRAME_TAIL
        crc_ok = (crc_rx == crc_calc)

        ts = time.strftime('%H:%M:%S')
        head = frame[0]
        head_desc = 'ACK回包' if head == FRAME_HEAD_RX_ACK else '主动上报'

        status = 'OK' if (tail_ok and crc_ok) else f'校验失败(tail_ok={tail_ok}, crc_ok={crc_ok})'
        print(f"\n[{ts}] << 收到{head_desc}  CMD=0x{cmd:02X}  {status}")
        print(f"         原始: {frame_hex(frame)}")

        if cmd == CMD_FINISH_ACK:
            print("         >>> 下位机上报：本次拼图搬运任务完成")


def rx_thread_func(ser: serial.Serial, parser: RxParser, stop_event: threading.Event):
    while not stop_event.is_set():
        try:
            n = ser.in_waiting
            if n:
                data = ser.read(n)
                parser.feed(data)
            else:
                time.sleep(0.01)
        except serial.SerialException:
            break


# ------------------------------------------------------------------
# 交互式主程序
# ------------------------------------------------------------------
def choose_port() -> str:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return input("未自动检测到串口，请手动输入端口号 (如 COM3 或 /dev/ttyUSB0): ").strip()

    print("检测到以下串口：")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    print(f"  [m] 手动输入")

    sel = input("请选择端口序号: ").strip()
    if sel.lower() == 'm':
        return input("请输入端口号: ").strip()
    try:
        return ports[int(sel)].device
    except (ValueError, IndexError):
        print("输入无效，默认使用手动输入")
        return input("请输入端口号: ").strip()


def send_and_log(ser: serial.Serial, frame: bytes):
    print(f"\n>> 发送: {frame_hex(frame)}")
    ser.write(frame)


def main():
    port = choose_port()
    baud_str = input("波特率 (回车默认 115200): ").strip()
    baud = int(baud_str) if baud_str else 115200

    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"打开串口失败: {e}")
        sys.exit(1)

    print(f"已打开 {port} @ {baud}bps")

    parser = RxParser()
    stop_event = threading.Event()
    rx_thread = threading.Thread(target=rx_thread_func, args=(ser, parser, stop_event), daemon=True)
    rx_thread.start()

    menu = """
========== 拼图机上位机模拟器 ==========
  1) 发送 CMD_START_RUN (自定义坐标)
  2) 发送 CMD_START_RUN (默认测试坐标 10,10,60 -> 15,15)
  3) 发送 CMD_GO_HOME
  4) 只监听，不发送
  5) 退出
=========================================
"""
    try:
        while True:
            print(menu)
            choice = input("请选择操作: ").strip()

            if choice == '1':
                try:
                    cur_x = float(input("cur_x: "))
                    cur_y = float(input("cur_y: "))
                    cur_theta = float(input("cur_theta: "))
                    tgt_x = float(input("tgt_x: "))
                    tgt_y = float(input("tgt_y: "))
                except ValueError:
                    print("输入无效，请输入数字")
                    continue
                frame = build_start_run_frame(cur_x, cur_y, cur_theta, tgt_x, tgt_y)
                send_and_log(ser, frame)

            elif choice == '2':
                frame = build_start_run_frame(210.0, 300.0, 60.0, 15.0, 15.0)
                send_and_log(ser, frame)

            elif choice == '3':
                frame = build_go_home_frame()
                send_and_log(ser, frame)

            elif choice == '4':
                print("监听中... 按 Ctrl+C 返回菜单")
                try:
                    while True:
                        time.sleep(0.2)
                except KeyboardInterrupt:
                    pass

            elif choice == '5':
                break

            else:
                print("无效选项")

            time.sleep(0.3)  # 留点时间让接收线程打印 ACK

    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        rx_thread.join(timeout=1)
        ser.close()
        print("已关闭串口，退出。")


if __name__ == '__main__':
    main()