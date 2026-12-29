"""离线读取一条功耗快照。demo_*.hex 是模拟数据，不连接设备。"""
import argparse
from pathlib import Path
import struct
import sys


def crc16(data):
    """与固件 node_crc16 相同，初值 0xFFFF，多项式 0xA001。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def read_file(path):
    # .bin 原样读取。其余文件应是十六进制文本，可含空格和换行。
    if path.suffix.lower() == ".bin":
        return path.read_bytes()
    text = path.read_text(encoding="utf-8-sig")
    try:
        return bytes.fromhex(text)
    except ValueError:
        raise ValueError("文本须为十六进制字节，不要包含时间戳或 0x 前缀。") from None


def get_payload(data):
    if len(data) == 72 and not data.startswith(b"\xA5\x5A"):
        return "独立载荷，未附帧头与 CRC", data
    if len(data) < 20 or data[:4] != b"\xA5\x5A\x04\x0C":
        raise ValueError("应为 72 字节载荷或 A5 5A 04 0C 开头的应答。")
    if data[4] & 1:
        raise ValueError("此工具只读取明文，不处理加密帧。")
    if data[4] != 0 or data[5] != 0:
        raise ValueError("帧标志或保留字节异常。")
    device, seq, count = struct.unpack_from("<QIH", data, 6)
    if count != 72 or len(data) != 94:
        raise ValueError("应答载荷应为 72 字节，完整明文帧应为 94 字节。")
    # 两个同步字节及末尾 CRC 均不参与计算，CRC 采用小端序。
    received = int.from_bytes(data[-2:], "little")
    if received != crc16(data[2:-2]):
        raise ValueError("CRC 校验失败。")
    title = f"设备 0x{device:016X}  序号 {seq}  CRC 0x{received:04X} 通过"
    return title, data[20:-2]


def decode(data):
    title, payload = get_payload(data)
    version, measured, low, rejected, found, asleep, error, spare, errors = (
        struct.unpack_from("<8BI", payload)
    )
    if version != 1 or spare != 0 or found > 1 or asleep > 1:
        raise ValueError("快照格式版本、保留字节或状态标志异常。")
    if (measured | low | rejected) & ~7:
        raise ValueError("通道掩码只能使用低 3 位。")

    lines = [
        title,
        f"U61  已识别 {found}  已停机 {asleep}  最近错误码 {error}  累计错误 {errors}",
        f"已有读数 0x{measured:02X}  累计欠压 0x{low:02X}  最近拒绝 0x{rejected:02X}",
    ]
    for index, testpoint in enumerate(("TP6", "TP5", "TP10")):
        bit = 1 << index
        row = f"CH{index + 1} {testpoint}  "
        # 每路保存各自最近一次结果。没有测量时，填充的 0 不能当作真实读数。
        if measured & bit:
            ms, mv, uv, ua, uw = struct.unpack_from("<Iiiii", payload, 12 + 20 * index)
            row += f"{ms} ms  {mv} mV  {uv} µV  {ua} µA  {uw} µW"
        else:
            row += "未测"
        if low & bit:
            row += "  曾欠压"
        if rejected & bit:
            row += "  最近拒绝"
        lines.append(row)
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="单条 HEX 文本或原始 .bin 文件")
    path = parser.parse_args().path
    try:
        result = decode(read_file(path))
    except (OSError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 1
    if path.name in ("demo_frame.hex", "demo_payload.hex"):
        print("模拟数据")
    print(result)
    return 0


if __name__ == "__main__":
    sys.exit(main())
