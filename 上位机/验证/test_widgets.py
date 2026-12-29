"""不打开串口或网络连接，隐藏 Tk 窗口后检查控件。"""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
import tkinter as tk
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "源码"))
from host.node_console import gui as node
from ws302_reader import gui as wind

init_tk = tk.Tk.__init__


def hidden_window(window, *args, **kwargs):
    init_tk(window, *args, **kwargs)
    window.withdraw()


def labels(widget):
    result = set()
    if "text" in widget.keys():
        result.add(str(widget.cget("text")))
    for child in widget.winfo_children():
        result.update(labels(child))
    return result


def check_node():
    app = node.NodeConsoleApp()
    try:
        app.update_idletasks()
        assert app.state() == "withdrawn"
        assert app.title() == "Sensor Node Console v2.8"
        assert app._chirpstack_host_var.get() == "localhost"
        assert app._transport_var.get() == "Serial USB"
        assert app._connection_var.get() == "Disconnected"
        expected = {
            "Set PC time", "Force sample", "Apply now", "Connect",
            "Save configuration", "Start monitor", "Provision key",
            "Refresh", "Refresh state", "Power domains",
        }
        assert expected <= labels(app)
        print(app.title(), "Disconnected, Serial USB,", app._baud_var.get(), "MQTT default:", app._chirpstack_host_var.get())
    finally:
        app.destroy()


def check_demo():
    app = wind.WS302App()
    try:
        assert app.state() == "withdrawn"
        assert app.title() == "WS302 Reader v2.8"
        assert {"Read Once", "Start", "Stop", "Source", "CSV", "Replay File"} <= labels(app)
        app.source_var.set("Demo")
        app.read_once()
        deadline = time.monotonic() + 3
        while app.last_reading is None and time.monotonic() < deadline:
            app.update()
            time.sleep(0.02)
        assert app.last_reading is not None
        print(app.title(), "Demo OK", app.speed_var.get(), app.direction_var.get())
    finally:
        app.destroy()


def main():
    if not __debug__:
        raise SystemExit("请勿用 python -O 运行，优化模式会跳过断言。")
    # 用临时配置文件启动，避免读写操作者的端口偏好。
    with (
        TemporaryDirectory(prefix="ka_widgets_") as folder,
        patch.dict(os.environ, {"WS302_READER_CONFIG": str(Path(folder) / "test.ini")}),
        patch.object(tk.Tk, "__init__", hidden_window),
        patch.object(node, "list_ports", return_value=[]),
        patch.object(wind, "available_ports", return_value=[]),
        patch("serial.Serial", side_effect=AssertionError("No hardware")),
        patch("socket.create_connection", side_effect=AssertionError("No network")),
    ):
        check_node()
        check_demo()


if __name__ == "__main__":
    main()
