#!/usr/bin/env python3
"""
protocol.py —— STM32F407 USB CDC 通信协议层

对齐文档：导航测试接口.md
  - 遥测帧：AA 55 开头，27 字节
  - 回包帧：5A A5 开头，变长
  - CmdVel：5A A5 开头，17 字节

本模块不依赖 ROS，可独立单元测试。
"""

import struct
from typing import List, Tuple

# ==================== 常量 ====================

# 帧头
TELEMETRY_HEAD = b"\xaa\x55"      # 遥测帧头（MCU -> 上位机）
ACK_HEAD = b"\x5a\xa5"            # 回包/CmdVel 帧头（上位机 -> MCU）

# 帧长
TELEMETRY_LEN = 27                # 遥测帧固定 27 字节
CMDVEL_LEN = 17                   # CmdVel 固定 17 字节

# CmdVel 命令 ID
CMD_VEL = 0x00                    # 速度指令
CMD_HANDSHAKE = 0xFF              # 握手
CMD_HEARTBEAT = 0xFE              # 心跳

# 限幅与死区（来自文档）
V_LIM = 1.0                       # m/s
W_LIM = 1.0                       # rad/s
V_DEAD = 0.02                     # m/s
W_DEAD = 0.04                     # rad/s

# 轮速换算
DEG_S_TO_RAD_S = 0.0174532925     # pi/180


# ==================== CRC ====================

def crc8(data: bytes) -> int:
    """
    CRC-8/MAXIM 风格校验（多项式 0x31，初值 0x00）
    用于 CmdVel 帧和回包帧
    """
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x01:
                crc = (crc >> 1) ^ 0x31
            else:
                crc >>= 1
    return crc & 0xFF


def crc16_modbus(data: bytes) -> int:
    """
    CRC-16/MODBUS（多项式 0xA001，初值 0xFFFF）
    用于遥测帧
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x01:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


# ==================== 帧构造 ====================

def cmd_vel_frame(vx: float, vy: float, wz: float) -> bytes:
    """
    构造 CmdVel 帧（17 字节）

    布局：
      0-1   : 5A A5
      2     : ID = 0x00
      3     : payload 长度 = 12
      4-7   : vx  float32 小端
      8-11  : vy  float32 小端
      12-15 : wz  float32 小端
      16    : CRC8（覆盖 2..15，即 ID+长度+payload）

    注意：固件已在运动学前对 vx/vy 乘 -1，此处不再取反。
    """
    # 非有限值直接拒绝，避免把 NaN 发给电机
    for name, v in (("vx", vx), ("vy", vy), ("wz", wz)):
        if not (v == v and abs(v) != float("inf")):  # NaN / Inf
            raise ValueError(f"{name} 非有限值: {v}")

    # 限幅
    vx = max(-V_LIM, min(V_LIM, float(vx)))
    vy = max(-V_LIM, min(V_LIM, float(vy)))
    wz = max(-W_LIM, min(W_LIM, float(wz)))

    # 死区
    if abs(vx) < V_DEAD:
        vx = 0.0
    if abs(vy) < V_DEAD:
        vy = 0.0
    if abs(wz) < W_DEAD:
        wz = 0.0

    payload = struct.pack("<fff", vx, vy, wz)
    body = bytes([CMD_VEL, len(payload)]) + payload
    crc = crc8(body)
    return ACK_HEAD + body + bytes([crc])


def handshake_frame() -> bytes:
    """
    构造握手帧（上位机 -> MCU）
    布局：5A A5 FF 00 CRC8
    """
    body = bytes([CMD_HANDSHAKE, 0x00])
    return ACK_HEAD + body + bytes([crc8(body)])


def heartbeat_frame(seq: int) -> bytes:
    """
    构造心跳帧
    布局：5A A5 FE 04 <seq uint32 小端> CRC8
    seq 为 32 位递增计数
    """
    payload = struct.pack("<I", seq & 0xFFFFFFFF)
    body = bytes([CMD_HEARTBEAT, len(payload)]) + payload
    return ACK_HEAD + body + bytes([crc8(body)])


# ==================== 遥测解析 ====================

def parse_telemetry(frame: bytes, flip_right: bool = True) -> dict:
    """
    解析 27 字节遥测帧

    字节布局（来自文档）：
      0-1    : AA 55
      2      : payload 长度 = 22
      3-4    : LF  电机角速度 int16 deg/s
      5-6    : RF  电机角速度 int16 deg/s
      7-8    : LB  电机角速度 int16 deg/s
      9-10   : RB  电机角速度 int16 deg/s
      11-14  : IMU Z 轴角速度 float32 rad/s（不是 yaw 角度）
      15-18  : 原厂升降位置 int32
      19-22  : 原厂升降速度 int32
      23-24  : 原厂机电流 int16
      25-26  : CRC16/MODBUS 小端，覆盖 0..24

    flip_right: 右侧电机（RF/RB）符号归一化，实车标定后决定
    """
    assert len(frame) == TELEMETRY_LEN, f"遥测帧长度错误: {len(frame)}"
    assert frame[:2] == TELEMETRY_HEAD, "遥测帧头错误"

    # 校验 CRC
    recv_crc = struct.unpack_from("<H", frame, 25)[0]
    calc_crc = crc16_modbus(frame[:25])
    assert recv_crc == calc_crc, f"CRC16 不匹配: recv={recv_crc:#06x} calc={calc_crc:#06x}"

    lf = struct.unpack_from("<h", frame, 3)[0]
    rf = struct.unpack_from("<h", frame, 5)[0]
    lb = struct.unpack_from("<h", frame, 7)[0]
    rb = struct.unpack_from("<h", frame, 9)[0]
    imu_wz = struct.unpack_from("<f", frame, 11)[0]
    lift_a = struct.unpack_from("<i", frame, 15)[0]
    lift_b = struct.unpack_from("<i", frame, 19)[0]
    current = struct.unpack_from("<h", frame, 23)[0]

    # 符号归一化：统一为"前进为正"
    if flip_right:
        rf = -rf
        rb = -rb

    return {
        "wheel_deg_s": {"LF": lf, "RF": rf, "LB": lb, "RB": rb},
        "wheel_omega": {
            k: v * DEG_S_TO_RAD_S for k, v in
            {"LF": lf, "RF": rf, "LB": lb, "RB": rb}.items()
        },
        "imu_wz": imu_wz,
        "lift_a": lift_a,
        "lift_b": lift_b,
        "current": current,
    }


def parse_ack(frame: bytes) -> dict:
    """
    解析回包帧（5A A5 开头，变长）
    布局：5A A5 <ID> <len> <payload...> <CRC8>
    """
    assert len(frame) >= 4, "回包帧太短"
    assert frame[:2] == ACK_HEAD, "回包帧头错误"

    cmd_id = frame[2]
    plen = frame[3]
    payload = frame[4:4 + plen]
    recv_crc = frame[4 + plen]
    calc_crc = crc8(frame[2:4 + plen])
    assert recv_crc == calc_crc, f"CRC8 不匹配: recv={recv_crc:#04x} calc={calc_crc:#04x}"

    return {"id": cmd_id, "payload": payload}


# ==================== 接收状态机 ====================
class TelemetryParser:
    """
    处理 USB CDC 字节流的任意分包/粘包。

    加固点：
      - 记录"正在等待完成的帧"的起始位置，避免把帧的后续字节当噪声丢掉
      - 遥测帧固定 27 字节，回包帧长度由 payload 长度字段决定
      - CRC 失败则从帧头后 1 字节处重新扫描（允许帧头重叠）
    """

    def __init__(self):
        self.buf = b""
        self.stat = {"telemetry": 0, "ack": 0, "crc_err": 0, "dropped": 0}

    def feed(self, data: bytes) -> Tuple[List[bytes], List[bytes]]:
        self.buf += data
        telemetry = []
        acks = []
        pos = 0  # 当前扫描位置

        while pos < len(self.buf):
            # 在 pos 之后找最近的帧头
            idx_tel = self.buf.find(TELEMETRY_HEAD, pos)
            idx_ack = self.buf.find(ACK_HEAD, pos)

            if idx_tel == -1 and idx_ack == -1:
                # 没有帧头了，丢掉已扫描部分，只留最后 1 字节（可能是半帧头）
                keep_from = max(pos, len(self.buf) - 1)
                if keep_from > 0:
                    self.stat["dropped"] += keep_from
                self.buf = self.buf[keep_from:]
                pos = 0
                break

            # 选更靠前的帧头
            if idx_tel == -1:
                head, is_tel = idx_ack, False
            elif idx_ack == -1:
                head, is_tel = idx_tel, True
            else:
                head, is_tel = (idx_tel, True) if idx_tel < idx_ack else (idx_ack, False)

            # 丢掉帧头前的噪声
            if head > pos:
                self.stat["dropped"] += (head - pos)
            pos = head

            if is_tel:
                # 遥测帧：固定 27 字节
                if len(self.buf) - pos < TELEMETRY_LEN:
                    break  # 未收全，等下次 feed
                frame = self.buf[pos:pos + TELEMETRY_LEN]
                recv_crc = struct.unpack_from("<H", frame, 25)[0]
                if crc16_modbus(frame[:25]) == recv_crc:
                    telemetry.append(frame)
                    self.stat["telemetry"] += 1
                    pos += TELEMETRY_LEN
                else:
                    # CRC 错，从帧头后 1 字节重新扫（允许重叠帧头）
                    self.stat["crc_err"] += 1
                    pos += 1
            else:
                # 回包帧：需要至少 4 字节才知道长度
                if len(self.buf) - pos < 4:
                    break
                plen = self.buf[pos + 3]
                total = 4 + plen + 1
                if len(self.buf) - pos < total:
                    break  # 未收全
                frame = self.buf[pos:pos + total]
                if crc8(frame[2:total - 1]) == frame[total - 1]:
                    acks.append(frame)
                    self.stat["ack"] += 1
                    pos += total
                else:
                    self.stat["crc_err"] += 1
                    pos += 1

        # 清理已消费部分
        if pos > 0:
            self.buf = self.buf[pos:]

        return telemetry, acks