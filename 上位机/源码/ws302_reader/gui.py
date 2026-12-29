"""Tkinter desktop app for the WS302 reader."""

from __future__ import annotations

import queue
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from .csv_log import CsvSampleLogger
from .diagnostics import format_human_report
from .gui_tasks import ReaderWorker, run_diagnostic, read_sample
from .log_summary import format_log_summary, summarize_log
from .protocol import WS302Reading, hex_bytes, speed_in_unit
from .serial_link import available_ports
from .settings import ReaderSettings, load_settings, save_settings
from .snapshot import write_snapshot
from .version import __version__


class WS302App(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title(f"WS302 Reader v{__version__}")
        self.minsize(760, 520)
        self.outbox: "queue.Queue[tuple[str, object]]" = queue.Queue()
        self.worker: ReaderWorker | None = None
        self.csv_path: str | None = None
        self.replay_path: str | None = None
        self.last_reading: WS302Reading | None = None
        self.settings = load_settings()
        self.csv_logger: CsvSampleLogger | None = None
        self._build_ui()
        self.refresh_ports()
        self.after(150, self._drain_queue)

    def _build_ui(self) -> None:
        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)

        top = ttk.Frame(self, padding=10)
        top.grid(row=0, column=0, sticky="ew")
        for idx in range(12):
            top.columnconfigure(idx, weight=0)
        top.columnconfigure(1, weight=1)

        ttk.Label(top, text="Port").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar(value=self.settings.port or "COM7")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=22)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=(6, 12))

        ttk.Button(top, text="Refresh", command=self.refresh_ports).grid(
            row=0, column=2, padx=(0, 12)
        )

        ttk.Label(top, text="Baud").grid(row=0, column=3, sticky="w")
        self.baud_var = tk.IntVar(value=self.settings.baud)
        ttk.Entry(top, textvariable=self.baud_var, width=8).grid(
            row=0, column=4, sticky="w", padx=(6, 12)
        )

        ttk.Label(top, text="Parity").grid(row=0, column=5, sticky="w")
        self.parity_var = tk.StringVar(value=self.settings.parity)
        ttk.Combobox(
            top,
            textvariable=self.parity_var,
            values=["E", "N", "O"],
            width=4,
            state="readonly",
        ).grid(row=0, column=6, sticky="w", padx=(6, 12))

        ttk.Label(top, text="Addr").grid(row=0, column=7, sticky="w")
        self.address_var = tk.IntVar(value=self.settings.address)
        ttk.Entry(top, textvariable=self.address_var, width=5).grid(
            row=0, column=8, sticky="w", padx=(6, 12)
        )

        ttk.Label(top, text="Interval").grid(row=0, column=9, sticky="w")
        self.interval_var = tk.DoubleVar(value=self.settings.interval)
        ttk.Entry(top, textvariable=self.interval_var, width=6).grid(
            row=0, column=10, sticky="w", padx=(6, 12)
        )

        buttons = ttk.Frame(self, padding=(10, 0, 10, 8))
        buttons.grid(row=1, column=0, sticky="ew")
        self.start_button = ttk.Button(buttons, text="Start", command=self.start_reader)
        self.start_button.pack(side=tk.LEFT)
        self.stop_button = ttk.Button(
            buttons, text="Stop", command=self.stop_reader, state=tk.DISABLED
        )
        self.stop_button.pack(side=tk.LEFT, padx=(8, 0))
        ttk.Button(buttons, text="Read Once", command=self.read_once).pack(
            side=tk.LEFT, padx=(8, 0)
        )
        ttk.Button(buttons, text="Diagnose", command=self.diagnose_once).pack(
            side=tk.LEFT, padx=(8, 0)
        )
        ttk.Button(buttons, text="CSV", command=self.choose_csv).pack(
            side=tk.LEFT, padx=(8, 0)
        )
        ttk.Button(buttons, text="Snapshot", command=self.save_snapshot).pack(
            side=tk.LEFT, padx=(8, 0)
        )
        ttk.Button(buttons, text="Summary", command=self.summarize_log_file).pack(
            side=tk.LEFT, padx=(8, 0)
        )
        ttk.Label(buttons, text="Source").pack(side=tk.LEFT, padx=(14, 4))
        self.source_var = tk.StringVar(value="Serial")
        ttk.Combobox(
            buttons,
            textvariable=self.source_var,
            values=["Serial", "Demo", "Replay"],
            width=8,
            state="readonly",
        ).pack(side=tk.LEFT)
        ttk.Button(buttons, text="Replay File", command=self.choose_replay).pack(
            side=tk.LEFT, padx=(8, 0)
        )

        content = ttk.Frame(self, padding=10)
        content.grid(row=2, column=0, sticky="nsew")
        content.columnconfigure(0, weight=1)
        content.columnconfigure(1, weight=1)
        content.rowconfigure(2, weight=1)

        self.speed_var = tk.StringVar(value="--")
        self.direction_var = tk.StringVar(value="--")
        self.state_var = tk.StringVar(value="Idle")
        self.raw_var = tk.StringVar(value="")

        speed_box = ttk.LabelFrame(content, text="Relative Wind Speed")
        speed_box.grid(row=0, column=0, sticky="nsew", padx=(0, 8), pady=(0, 8))
        ttk.Label(speed_box, textvariable=self.speed_var, font=("TkDefaultFont", 32)).pack(
            padx=16, pady=16
        )

        dir_box = ttk.LabelFrame(content, text="Direction")
        dir_box.grid(row=0, column=1, sticky="nsew", padx=(8, 0), pady=(0, 8))
        ttk.Label(dir_box, textvariable=self.direction_var, font=("TkDefaultFont", 32)).pack(
            padx=16, pady=16
        )

        status_box = ttk.LabelFrame(content, text="Status")
        status_box.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(0, 8))
        ttk.Label(status_box, textvariable=self.state_var).pack(anchor="w", padx=10, pady=8)

        log_box = ttk.LabelFrame(content, text="Raw Log")
        log_box.grid(row=2, column=0, columnspan=2, sticky="nsew")
        log_box.rowconfigure(0, weight=1)
        log_box.columnconfigure(0, weight=1)
        self.log_text = tk.Text(log_box, height=10, wrap="word")
        self.log_text.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(log_box, orient=tk.VERTICAL, command=self.log_text.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=scroll.set)

    def refresh_ports(self) -> None:
        ports = available_ports()
        values = [p.device for p in ports]
        self.port_combo["values"] = values
        saved_port = self.settings.port
        if saved_port and saved_port in values:
            self.port_var.set(saved_port)
        elif "COM7" in values and not saved_port:
            self.port_var.set("COM7")
        elif values and not self.port_var.get():
            self.port_var.set(values[0])
        self._log("ports: " + (", ".join(values) if values else "none"))

    def _config(self) -> tuple[str, int, str, int, float]:
        return (
            self.port_var.get().strip(),
            int(self.baud_var.get()),
            self.parity_var.get().strip().upper(),
            int(self.address_var.get()),
            float(self.interval_var.get()),
        )

    def _save_current_settings(self) -> None:
        port, baud, parity, address, interval = self._config()
        self._save_settings_values(port, baud, parity, address, interval)

    def _settings_from_values(
        self,
        port: str,
        baud: int,
        parity: str,
        address: int,
        interval: float,
    ) -> ReaderSettings:
        return ReaderSettings(
            port=port,
            baud=baud,
            parity=parity,
            address=address,
            count=self.settings.count,
            response_wait=self.settings.response_wait,
            unit=self.settings.unit,
            interval=interval,
        )

    def _save_settings_values(
        self,
        port: str,
        baud: int,
        parity: str,
        address: int,
        interval: float,
    ) -> None:
        self.settings = self._settings_from_values(port, baud, parity, address, interval)
        save_settings(self.settings)

    def start_reader(self) -> None:
        if self.worker is not None:
            return
        port, baud, parity, address, interval = self._config()
        source_mode = self.source_var.get()
        if source_mode == "Serial" and not port:
            messagebox.showerror("WS302 Reader", "Select a serial port.")
            return
        if source_mode == "Replay" and not self.replay_path:
            messagebox.showerror("WS302 Reader", "Select a replay file.")
            return
        self.worker = ReaderWorker(
            port=port,
            baud=baud,
            parity=parity,
            address=address,
            interval=interval,
            source_mode=source_mode,
            replay_path=self.replay_path,
            outbox=self.outbox,
        )
        self.worker.start()
        self._save_current_settings()
        self.start_button.configure(state=tk.DISABLED)
        self.stop_button.configure(state=tk.NORMAL)
        if source_mode == "Demo":
            self.state_var.set(f"Reading demo samples addr={address}")
        elif source_mode == "Replay":
            self.state_var.set(f"Replaying {self.replay_path}")
        else:
            self.state_var.set(f"Reading {port} {baud} 8{parity}1 addr={address}")

    def stop_reader(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self._close_csv_logger()
        self.start_button.configure(state=tk.NORMAL)
        self.stop_button.configure(state=tk.DISABLED)
        self.state_var.set("Stopped")

    def read_once(self) -> None:
        settings = self._settings_from_values(*self._config())
        threading.Thread(
            target=read_sample,
            args=(self.source_var.get(), self.replay_path, settings, self.outbox),
            daemon=True,
        ).start()

    def diagnose_once(self) -> None:
        if self.worker is not None:
            self.stop_reader()
        settings = self._settings_from_values(*self._config())
        threading.Thread(
            target=run_diagnostic,
            args=(self.source_var.get(), settings, self.outbox),
            daemon=True,
        ).start()

    def choose_csv(self) -> None:
        path = filedialog.asksaveasfilename(
            title="CSV",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if path:
            self._close_csv_logger()
            self.csv_path = path
            self._log(f"csv: {path}")

    def choose_replay(self) -> None:
        path = filedialog.askopenfilename(
            title="Replay File",
            filetypes=[
                ("Reader files", "*.csv *.json *.jsonl *.ndjson"),
                ("All files", "*.*"),
            ],
        )
        if path:
            self.replay_path = path
            self.source_var.set("Replay")
            self._log(f"replay: {path}")

    def save_snapshot(self) -> None:
        if self.last_reading is None:
            messagebox.showerror("WS302 Reader", "Read a sample before saving a snapshot.")
            return
        path = filedialog.asksaveasfilename(
            title="Snapshot",
            defaultextension=".json",
            filetypes=[
                ("JSON snapshot", "*.json"),
                ("CSV register table", "*.csv"),
                ("All files", "*.*"),
            ],
        )
        if not path:
            return
        try:
            write_snapshot(path, self.last_reading)
        except Exception as exc:
            messagebox.showerror("WS302 Reader", str(exc))
            return
        self._log(f"snapshot: {path}")

    def summarize_log_file(self) -> None:
        path = filedialog.askopenfilename(
            title="Log Summary",
            filetypes=[
                ("Reader logs", "*.csv *.json *.jsonl *.ndjson"),
                ("All files", "*.*"),
            ],
        )
        if not path:
            return
        try:
            summary = summarize_log(path, unit=self.settings.unit)
        except Exception as exc:
            messagebox.showerror("WS302 Reader", str(exc))
            return
        self._log(format_log_summary(summary))
        self.state_var.set(
            f"summary: {summary.sample_count} samples, "
            f"valid={summary.valid_relative_wind_count}"
        )

    def _drain_queue(self) -> None:
        # Tk runs this callback on the UI thread, which owns the widgets and log.
        while True:
            try:
                kind, payload = self.outbox.get_nowait()
            except queue.Empty:
                break
            if kind == "reading":
                self._show_reading(payload)
            elif kind == "diagnostic":
                self._show_diagnostic(payload)
            elif kind == "settings":
                self.settings = payload
                save_settings(self.settings)
            elif kind == "error":
                self._log(f"error: {payload}")
                self.state_var.set(str(payload))
                self.stop_reader()
        self.after(150, self._drain_queue)

    def _show_reading(self, reading: WS302Reading) -> None:
        self.last_reading = reading
        speed = speed_in_unit(reading.relative_speed_mps, "m/s")
        speed_text = "--" if speed is None else f"{speed:.3f} m/s"
        direction_text = "--" if reading.direction_deg is None else f"{reading.direction_deg} deg"
        self.speed_var.set(speed_text)
        self.direction_var.set(direction_text)
        self.state_var.set(
            f"state=0x{reading.state1:04X} relative_valid={reading.relative_wind_valid}"
        )
        self._log(
            f"{reading.timestamp.astimezone().isoformat(timespec='seconds')} "
            f"dir={direction_text} speed={speed_text} "
            f"tx={hex_bytes(reading.raw_request)} rx={hex_bytes(reading.raw_response)}"
        )
        self._append_csv(reading)

    def _show_diagnostic(self, report) -> None:
        self._log(format_human_report(report))
        success = report.first_success
        if success:
            self.state_var.set(
                f"diagnostic ok: {success.port} {success.baud} "
                f"8{success.parity}1 addr={success.address}"
            )
        else:
            self.state_var.set("diagnostic failed")

    def _append_csv(self, reading: WS302Reading) -> None:
        if not self.csv_path:
            return
        try:
            if self.csv_logger is None:
                self.csv_logger = CsvSampleLogger(
                    self.csv_path,
                    metadata=self._csv_metadata(),
                )
            self.csv_logger.write(
                reading,
                unit="m/s",
                row_context=self._csv_row_context(),
            )
        except Exception as exc:
            self._log(f"csv error: {exc}")

    def _csv_metadata(self) -> dict[str, object]:
        port, baud, parity, address, interval = self._config()
        return {
            "source": self.source_var.get(),
            "port": self._csv_port_text(port),
            "baud": baud,
            "serial_format": f"8{parity}1",
            "address": address,
            "interval_seconds": interval,
            "unit": "m/s",
        }

    def _csv_row_context(self) -> dict[str, object]:
        port, baud, parity, address, _interval = self._config()
        return {
            "source": self.source_var.get(),
            "port": self._csv_port_text(port),
            "baud": baud,
            "parity": parity,
            "address": address,
        }

    def _csv_port_text(self, port: str) -> str:
        source_mode = self.source_var.get()
        if source_mode == "Demo":
            return "DEMO"
        if source_mode == "Replay":
            return self.replay_path or ""
        return port

    def _close_csv_logger(self) -> None:
        if self.csv_logger is not None:
            self.csv_logger.close()
            self.csv_logger = None

    def _log(self, text: str) -> None:
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)

    def destroy(self) -> None:
        self.stop_reader()
        self._close_csv_logger()
        super().destroy()


def main() -> int:
    app = WS302App()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
