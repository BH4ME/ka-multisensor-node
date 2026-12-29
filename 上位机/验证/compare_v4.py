"""用随包 C 源码和 Python 上位机对照节点协议，运行时不访问串口或网络。

Windows 需 64 位 Python、pyserial 和 64 位 MinGW GCC。
执行 python -B compare_v4.py。所有生成的编译文件均在临时目录内。
"""
import ctypes as ct
import _ctypes
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "上位机/源码"))
from host.node_console import HOST_CONSOLE_VERSION
from host.node_console import protocol as proto
from host.node_console.cli import _status_json

DEVICE = 0xAABBCCDDEEFF0011
SEQUENCE = 28


class FrameHeader(ct.Structure):
    """C 的 node_frame_t 在内存中有对齐字节，线上的帧头由 C 编码函数生成。"""
    _fields_ = [
        ("version", ct.c_uint8),
        ("message_type", ct.c_uint8),
        ("flags", ct.c_uint8),
        ("device_id", ct.c_uint64),
        ("sequence", ct.c_uint32),
        ("length", ct.c_uint16),
    ]


def build_test_library(folder):
    compiler = Path(shutil.which("gcc.exe") or "C:/msys64/ucrt64/bin/gcc.exe")
    files = ["node_config.c", "node_crypto.c", "node_protocol.c"]
    for header in (ROOT / "固件/include").glob("*.h"):
        shutil.copyfile(header, folder / header.name)
    for name in files:
        shutil.copyfile(ROOT / "固件/src" / name, folder / name)
    # 只传相对文件名，避免部分工具链无法处理中文目录。
    environment = os.environ.copy()
    environment["PATH"] = str(compiler.parent) + os.pathsep + environment["PATH"]
    command = [
        str(compiler), "-save-temps=obj", "-O2", "-std=c11", "-I.",
        *files, "-shared", "-o", "wire.dll",
    ]
    subprocess.run(command, cwd=folder, env=environment, check=True)
    return ct.CDLL(str(folder / "wire.dll"))


def test_defaults(library):
    config = ct.create_string_buffer(1024)
    encoded = ct.create_string_buffer(256)
    length = ct.c_size_t()
    library.node_config_set_defaults(config)
    result = library.node_payload_encode_config(config, encoded, 256, ct.byref(length))
    assert result == 0
    assert encoded.raw[:length.value] == proto.encode_config(proto.Config())
    print("Firmware defaults = Python defaults,", length.value, "bytes")


def test_version():
    firmware = ROOT / "固件"
    release = (firmware / "VERSION").read_text(encoding="utf-8").strip()
    board = (firmware / "BOARD_VERSION").read_text(encoding="utf-8").strip()
    assert release == HOST_CONSOLE_VERSION == "v2.8"
    assert board == "KA_v2.8"
    # 固件头文件定义的三段状态版本要和本次测试输入一致。
    header = (firmware / "include/node_types.h").read_text(encoding="utf-8")
    fields = {}
    for line in header.splitlines():
        if line.startswith("#define NODE_SYSTEM_VERSION_"):
            _, key, value = line.split()
            fields[key] = int(value)
    version = tuple(fields["NODE_SYSTEM_VERSION_" + part] for part in ("MAJOR", "MINOR", "PATCH"))
    assert version == (2, 8, 0)
    print("Release", release, "board", board, "status", ".".join(map(str, version)))
    return version


def test_data(version):
    """只选固件与上位机都有定义的消息。0x0C 不在上位机消息表内。"""
    message = proto.MessageType
    config = proto.Config(report_interval_s=65)
    status = proto.Status(
        firmware_version_major=version[0],
        firmware_version_minor=version[1],
        firmware_version_patch=version[2],
        device_id=DEVICE,
        present_modules_mask=0x7F,
        error_flags=0x4000,
    )
    assert _status_json(proto.decode_status(proto.encode_status(status)))["firmware"] == version
    sample = proto.Telemetry(
        sequence=132,
        wind_speed_mmps=proto.Value(True, 982),
        temperature_centi_c=proto.Value(True, 2525),
    )
    request = proto.NodeCommand(proto.CommandId.REQUEST_STATUS)
    ack = proto.Ack(message.COMMAND, True, request_sequence=13)
    nack = proto.Ack(message.COMMAND, False, error_code=1, request_sequence=14)
    read_log = proto.LogReadRequest(proto.LogSource.NOR, 20)
    page = proto.LogPage(proto.LogSource.NOR, False, 21, 11, 32, 4, b"abc")
    return [
        (message.HELLO, "", b""),
        (message.GET_CONFIG, "", b""),
        (message.CONFIG, "config", proto.encode_config(config)),
        (message.STATUS, "status", proto.encode_status(status)),
        (message.TELEMETRY, "telemetry", proto.encode_telemetry(sample)),
        (message.SET_TIME, "time", proto.encode_time(123456, 7)),
        (message.COMMAND, "command", proto.encode_command(request)),
        (message.ACK, "ack", proto.encode_ack(ack)),
        (message.NACK, "ack", proto.encode_ack(nack)),
        (message.LOG_READ_REQUEST, "log_read_request", proto.encode_log_read_request(read_log)),
        (message.LOG_PAGE, "log_page", proto.encode_log_page(page)),
    ]


def test_payload(library, name, data):
    # C 端解码后原样回编码。校时接口单独返回时间和序号。
    decode = getattr(library, "node_payload_decode_" + name)
    encode = getattr(library, "node_payload_encode_" + name)
    encoded = ct.create_string_buffer(256)
    length = ct.c_size_t()
    if name == "time":
        epoch = ct.c_uint64()
        counter = ct.c_uint32()
        assert decode(data, len(data), ct.byref(epoch), ct.byref(counter)) == 0
        assert encode(epoch, counter, encoded, 256, ct.byref(length)) == 0
    else:
        obj = ct.create_string_buffer(1024)
        assert decode(data, len(data), obj) == 0, name
        assert encode(obj, encoded, 256, ct.byref(length)) == 0, name
    assert data == encoded.raw[:length.value], name


def test_frame(library, kind, data, flag):
    # 密钥只在本次离线进程内随机生成，测试不读取现场参数。
    key = os.urandom(32) if flag else b""
    frame = proto.Frame(kind, DEVICE, SEQUENCE, data, flag)
    wire = proto.encode_frame(frame, key)
    header = FrameHeader()
    output = ct.create_string_buffer(256)
    length = ct.c_size_t()
    rc = library.node_frame_decode(
        wire, len(wire), key, len(key), ct.byref(header), output, 256
    )
    assert rc == 0, kind
    assert header.version == 4 and header.message_type == kind
    assert header.flags == flag and header.device_id == DEVICE
    assert header.sequence == SEQUENCE and header.length == len(data)
    assert output.raw[:header.length] == data
    rc = library.node_frame_encode(
        ct.byref(header), data, key, len(key), output, 256, ct.byref(length)
    )
    assert rc == 0, kind
    assert output.raw[:length.value] == wire
    assert proto.decode_frame(output.raw[:length.value], key) == frame


def main():
    if not __debug__:
        raise SystemExit("请勿用 python -O 运行，优化模式会跳过断言。")
    with TemporaryDirectory(prefix="ka_host_") as temp:
        library = build_test_library(Path(temp))
        try:
            version = test_version()
            test_defaults(library)
            count = 0
            for kind, name, data in test_data(version):
                if name:
                    test_payload(library, name, data)
                print(int(kind), kind.name, len(data))
                for flag in (0, proto.FLAG_ENCRYPTED):
                    test_frame(library, kind, data, flag)
                    count += 1
            print(count, "framing checks passed.")
            # 打印 0x7800 经当前命令行格式化后能看到的错误值和名称。
            view = _status_json(proto.Status(error_flags=0x7800))
            print("JSON", hex(view["error_flags"]), view["error_flag_names"])
        finally:
            _ctypes.FreeLibrary(library._handle)


if __name__ == "__main__":
    main()
