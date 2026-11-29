"""C30D 串口帧协议：AA 55 | type | len | payload | crc16(LE)。

CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF），覆盖 type + len + payload。
"""

import struct

HEAD0 = 0xAA
HEAD1 = 0x55

CMD_VEL = 0x01      # 下行：vx, vy (m/s), wz (rad/s)
CMD_ZERO = 0x02     # 下行：无 payload
CMD_BUZZ = 0x03     # 下行：1 字节响几声

ODOM = 0x10         # 上行：tick, x, y, yaw, vx, vy, wz
IMU = 0x11          # 上行：tick, gx, gy, gz, ax, ay, az, yaw
STATUS = 0x12       # 上行：tick, vbat, status, overrun, crc_err

FMT_CMD_VEL = '<fff'
FMT_CMD_BUZZ = '<B'
FMT_ODOM = '<I6f'
FMT_IMU = '<I7f'
FMT_STATUS = '<IfIII'

MAX_PAYLOAD = 32


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build(frame_type, payload=b''):
    body = bytes([frame_type, len(payload)]) + bytes(payload)
    c = crc16(body)
    return bytes([HEAD0, HEAD1]) + body + bytes([c & 0xFF, c >> 8])


def build_cmd_vel(vx, vy, wz):
    return build(CMD_VEL, struct.pack(FMT_CMD_VEL, float(vx), float(vy), float(wz)))


def build_buzz(times):
    return build(CMD_BUZZ, struct.pack(FMT_CMD_BUZZ, int(times) & 0xFF))


def build_zero():
    return build(CMD_ZERO)


def decode_odom(payload):
    tick, x, y, yaw, vx, vy, wz = struct.unpack(FMT_ODOM, payload)
    return dict(tick=tick, x=x, y=y, yaw=yaw, vx=vx, vy=vy, wz=wz)


def decode_imu(payload):
    tick, gx, gy, gz, ax, ay, az, yaw = struct.unpack(FMT_IMU, payload)
    return dict(tick=tick, gx=gx, gy=gy, gz=gz, ax=ax, ay=ay, az=az, yaw=yaw)


def decode_status(payload):
    tick, vbat, status, overrun, crc_err = struct.unpack(FMT_STATUS, payload)
    return dict(tick=tick, vbat=vbat, status=status,
                overrun=overrun, crc_err=crc_err)


DECODERS = {ODOM: decode_odom, IMU: decode_imu, STATUS: decode_status}


class Parser:
    """增量解析：喂字节，吐 (type, payload) 列表。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf.extend(data)
        out = []
        buf = self.buf
        while True:
            # 找帧头
            start = buf.find(bytes([HEAD0, HEAD1]))
            if start < 0:
                # 保留最后一个字节，可能是半个帧头
                if len(buf) > 1:
                    del buf[:len(buf) - 1]
                break
            if start > 0:
                del buf[:start]
            if len(buf) < 4:
                break
            length = buf[3]
            if length == 0 or length > MAX_PAYLOAD:
                del buf[:1]
                self.bad += 1
                continue
            total = 6 + length
            if len(buf) < total:
                break
            body = bytes(buf[2:4 + length])
            crc = buf[4 + length] | (buf[5 + length] << 8)
            if crc16(body) == crc:
                out.append((buf[2], bytes(buf[4:4 + length])))
                del buf[:total]
            else:
                self.bad += 1
                del buf[:1]
        return out