#!/usr/bin/env python3
"""
test_protocol.py —— 协议层脱机单元测试
运行：cd ~/huge_task_ws/src/huge_task && python3 -m pytest test/test_protocol.py -v
"""
import struct
import pytest
from huge_task.motion_control.protocol import (
    cmd_vel_frame, handshake_frame, heartbeat_frame,
    crc8, crc16_modbus, TelemetryParser,
    parse_telemetry, parse_ack,
    TELEMETRY_LEN, TELEMETRY_HEAD, ACK_HEAD,
    V_LIM, W_LIM, V_DEAD, W_DEAD,
)


# ---------- 工具：构造一帧合法遥测 ----------
def build_telemetry(lf=100, rf=-100, lb=100, rb=-100,
                    imu_wz=0.5, lift_a=0, lift_b=0, current=0):
    f = bytearray(TELEMETRY_LEN)
    f[0:2] = TELEMETRY_HEAD
    f[2] = 22
    struct.pack_into("<h", f, 3, lf)
    struct.pack_into("<h", f, 5, rf)
    struct.pack_into("<h", f, 7, lb)
    struct.pack_into("<h", f, 9, rb)
    struct.pack_into("<f", f, 11, imu_wz)
    struct.pack_into("<i", f, 15, lift_a)
    struct.pack_into("<i", f, 19, lift_b)
    struct.pack_into("<h", f, 23, current)
    struct.pack_into("<H", f, 25, crc16_modbus(bytes(f[:25])))
    return bytes(f)


def build_ack(cmd_id=0xFF, payload=b""):
    body = bytes([cmd_id, len(payload)]) + payload
    return ACK_HEAD + body + bytes([crc8(body)])


# ==================== CmdVel 构造 ====================
class TestCmdVelFrame:
    def test_length(self):
        assert len(cmd_vel_frame(0.5, -0.3, 0.2)) == 17

    def test_header(self):
        assert cmd_vel_frame(0, 0, 0)[:2] == ACK_HEAD

    def test_id_and_len(self):
        f = cmd_vel_frame(0, 0, 0)
        assert f[2] == 0x00
        assert f[3] == 12

    def test_payload_values(self):
        f = cmd_vel_frame(0.5, -0.3, 0.2)
        vx, vy, wz = struct.unpack_from("<fff", f, 4)
        assert vx == pytest.approx(0.5, abs=1e-6)
        assert vy == pytest.approx(-0.3, abs=1e-6)
        assert wz == pytest.approx(0.2, abs=1e-6)

    def test_crc_covers_body(self):
        f = cmd_vel_frame(0.1, 0.2, 0.3)
        assert f[16] == crc8(f[2:16])

    def test_clamp_upper(self):
        f = cmd_vel_frame(99, 99, 99)
        assert struct.unpack_from("<fff", f, 4) == (1.0, 1.0, 1.0)

    def test_clamp_lower(self):
        f = cmd_vel_frame(-99, -99, -99)
        assert struct.unpack_from("<fff", f, 4) == (-1.0, -1.0, -1.0)

    def test_deadband(self):
        f = cmd_vel_frame(V_DEAD * 0.9, V_DEAD * 0.9, W_DEAD * 0.9)
        assert struct.unpack_from("<fff", f, 4) == (0.0, 0.0, 0.0)

    def test_just_above_deadband(self):
        f = cmd_vel_frame(V_DEAD * 1.1, 0, 0)
        vx, _, _ = struct.unpack_from("<fff", f, 4)
        assert vx == pytest.approx(V_DEAD * 1.1, abs=1e-6)

    @pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
    def test_non_finite_rejected(self, bad):
        with pytest.raises(ValueError):
            cmd_vel_frame(bad, 0, 0)
        with pytest.raises(ValueError):
            cmd_vel_frame(0, bad, 0)
        with pytest.raises(ValueError):
            cmd_vel_frame(0, 0, bad)

    def test_zero_frame(self):
        f = cmd_vel_frame(0, 0, 0)
        assert struct.unpack_from("<fff", f, 4) == (0.0, 0.0, 0.0)


# ==================== 握手 / 心跳 ====================
class TestHandshakeHeartbeat:
    def test_handshake_structure(self):
        h = handshake_frame()
        assert h[:2] == ACK_HEAD
        assert h[2] == 0xFF
        assert h[3] == 0x00
        assert h[-1] == crc8(h[2:-1])

    def test_heartbeat_structure(self):
        hb = heartbeat_frame(1)
        assert hb[:2] == ACK_HEAD
        assert hb[2] == 0xFE
        assert hb[3] == 0x04
        assert struct.unpack_from("<I", hb, 4)[0] == 1
        assert hb[-1] == crc8(hb[2:-1])

    def test_heartbeat_seq_wrap(self):
        hb = heartbeat_frame(0x100000000)  # 溢出
        assert struct.unpack_from("<I", hb, 4)[0] == 0


# ==================== CRC ====================
class TestCRC:
    def test_crc8_range(self):
        assert 0 <= crc8(b"\x00\x0c") <= 255

    def test_crc8_empty(self):
        assert crc8(b"") == 0

    def test_crc8_deterministic(self):
        assert crc8(b"hello") == crc8(b"hello")

    def test_crc8_differs(self):
        assert crc8(b"hello") != crc8(b"hellp")

    def test_crc16_modbus_known_vector(self):
        # MODBUS 标准向量：CRC 寄存器值为 0x0A84，
        # 传输时低字节在前，即字节流 84 0A
        assert crc16_modbus(b"\x01\x03\x00\x00\x00\x01") == 0x0A84

    def test_crc16_range(self):
        assert 0 <= crc16_modbus(b"abc") <= 0xFFFF


# ==================== 遥测解析 ====================
class TestParseTelemetry:
    def test_field_offsets(self):
        f = build_telemetry(lf=1920, rf=-1920, lb=100, rb=-100, imu_wz=0.75)
        info = parse_telemetry(f, flip_right=False)
        assert info["wheel_deg_s"]["LF"] == 1920
        assert info["wheel_deg_s"]["RF"] == -1920
        assert info["wheel_deg_s"]["LB"] == 100
        assert info["wheel_deg_s"]["RB"] == -100
        assert info["imu_wz"] == pytest.approx(0.75, abs=1e-6)

    def test_flip_right(self):
        f = build_telemetry(rf=-1920, rb=-1920)
        info = parse_telemetry(f, flip_right=True)
        assert info["wheel_deg_s"]["RF"] == 1920
        assert info["wheel_deg_s"]["RB"] == 1920

    def test_no_flip_right(self):
        f = build_telemetry(rf=-1920, rb=-1920)
        info = parse_telemetry(f, flip_right=False)
        assert info["wheel_deg_s"]["RF"] == -1920

    def test_omega_conversion(self):
        f = build_telemetry(lf=180)
        info = parse_telemetry(f)
        assert info["wheel_omega"]["LF"] == pytest.approx(3.14159, abs=1e-4)

    def test_negative_deg(self):
        f = build_telemetry(lf=-180)
        info = parse_telemetry(f)
        assert info["wheel_omega"]["LF"] == pytest.approx(-3.14159, abs=1e-4)

    def test_lift_and_current(self):
        f = build_telemetry(lift_a=1234, lift_b=-5678, current=42)
        info = parse_telemetry(f)
        assert info["lift_a"] == 1234
        assert info["lift_b"] == -5678
        assert info["current"] == 42

    def test_bad_length(self):
        with pytest.raises(AssertionError):
            parse_telemetry(b"\xaa\x55" + b"\x00" * 10)

    def test_bad_header(self):
        f = bytearray(build_telemetry())
        f[0] = 0xBB
        with pytest.raises(AssertionError):
            parse_telemetry(bytes(f))

    def test_bad_crc(self):
        f = bytearray(build_telemetry())
        f[25] ^= 0xFF
        with pytest.raises(AssertionError):
            parse_telemetry(bytes(f))


# ==================== 回包解析 ====================
class TestParseAck:
    def test_empty_payload(self):
        f = build_ack(0xFF, b"")
        r = parse_ack(f)
        assert r["id"] == 0xFF
        assert r["payload"] == b""

    def test_with_payload(self):
        f = build_ack(0xFE, b"\x01\x02\x03\x04")
        r = parse_ack(f)
        assert r["id"] == 0xFE
        assert r["payload"] == b"\x01\x02\x03\x04"

    def test_bad_crc(self):
        f = bytearray(build_ack(0xFF, b"\x01"))
        f[-1] ^= 0xFF
        with pytest.raises(AssertionError):
            parse_ack(bytes(f))


# ==================== 接收状态机 ====================
class TestTelemetryParser:
    def test_single_telemetry(self):
        p = TelemetryParser()
        tel, ack = p.feed(build_telemetry())
        assert len(tel) == 1
        assert len(ack) == 0
        assert p.buf == b""

    def test_leading_noise(self):
        p = TelemetryParser()
        tel, _ = p.feed(b"\xff\xfe\x00\x12" + build_telemetry())
        assert len(tel) == 1
        assert p.stat["dropped"] == 4

    def test_byte_by_byte(self):
        """逐字节喂入，模拟最极端分包"""
        p = TelemetryParser()
        frame = build_telemetry()
        got = []
        for i in range(len(frame)):
            tel, _ = p.feed(frame[i:i + 1])
            got.extend(tel)
        assert len(got) == 1
        assert got[0] == frame

    def test_two_frames_one_read(self):
        p = TelemetryParser()
        tel, _ = p.feed(build_telemetry(lf=1) + build_telemetry(lf=2))
        assert len(tel) == 2
        assert parse_telemetry(tel[0])["wheel_deg_s"]["LF"] == 1
        assert parse_telemetry(tel[1])["wheel_deg_s"]["LF"] == 2

    def test_truncated_kept_in_buffer(self):
        p = TelemetryParser()
        frame = build_telemetry()
        tel, _ = p.feed(frame[:10])
        assert len(tel) == 0
        assert len(p.buf) == 10
        tel, _ = p.feed(frame[10:])
        assert len(tel) == 1
        assert p.buf == b""

    def test_half_header_kept(self):
        """缓冲区只剩半个帧头字节时不能被当噪声丢掉"""
        p = TelemetryParser()
        frame = build_telemetry()
        tel, _ = p.feed(frame[:-1])   # 少最后 1 字节
        assert len(tel) == 0
        tel, _ = p.feed(frame[-1:])
        assert len(tel) == 1

    def test_crc_error_dropped_and_resync(self):
        p = TelemetryParser()
        bad = bytearray(build_telemetry())
        bad[10] ^= 0xFF
        tel, _ = p.feed(bytes(bad))
        assert len(tel) == 0
        assert p.stat["crc_err"] >= 1
        # 之后仍能正常收帧
        tel, _ = p.feed(build_telemetry())
        assert len(tel) == 1

    def test_mixed_telemetry_and_ack(self):
        p = TelemetryParser()
        data = build_telemetry() + build_ack(0xFF, b"\xaa\xbb")
        tel, ack = p.feed(data)
        assert len(tel) == 1
        assert len(ack) == 1
        assert parse_ack(ack[0])["payload"] == b"\xaa\xbb"

    def test_ack_split(self):
        p = TelemetryParser()
        frame = build_ack(0xFE, b"\x01\x02\x03\x04")
        tel, ack = p.feed(frame[:3])
        assert len(ack) == 0
        tel, ack = p.feed(frame[3:])
        assert len(ack) == 1

    def test_interleaved(self):
        """遥测和回包交错到达（帧不拆分）"""
        p = TelemetryParser()
        t1, a1 = build_telemetry(lf=1), build_ack(0xFF, b"\x01")
        t2, a2 = build_telemetry(lf=2), build_ack(0xFE, b"\x02")
        # 合法交错：a1 + t1 + a2 + t2
        data = a1 + t1 + a2 + t2
        tel, ack = p.feed(data)
        assert len(tel) == 2
        assert len(ack) == 2
        assert parse_telemetry(tel[0])["wheel_deg_s"]["LF"] == 1
        assert parse_telemetry(tel[1])["wheel_deg_s"]["LF"] == 2

    def test_empty_feed(self):
        p = TelemetryParser()
        tel, ack = p.feed(b"")
        assert tel == [] and ack == []

    def test_pure_noise(self):
        p = TelemetryParser()
        tel, ack = p.feed(b"\x00" * 100)
        assert tel == [] and ack == []

    def test_stat_counters(self):
        p = TelemetryParser()
        p.feed(build_telemetry())
        p.feed(build_ack())
        assert p.stat["telemetry"] == 1
        assert p.stat["ack"] == 1

    def test_burst_100_frames(self):
        """模拟 50Hz 连续到达"""
        p = TelemetryParser()
        data = b"".join(build_telemetry(lf=i) for i in range(100))
        tel, _ = p.feed(data)
        assert len(tel) == 100
        for i, f in enumerate(tel):
            assert parse_telemetry(f)["wheel_deg_s"]["LF"] == i