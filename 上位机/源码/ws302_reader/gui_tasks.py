"""WS302 acquisition tasks that run on a background thread."""

from queue import Queue
from threading import Event, Thread

from .diagnostics import demo_reader_factory, run_diagnostics, serial_reader_factory
from .serial_link import available_ports
from .settings import ReaderSettings
from .sources import open_source


class ReaderWorker(Thread):
    def __init__(
        self,
        *,
        port: str,
        baud: int,
        parity: str,
        address: int,
        interval: float,
        source_mode: str,
        replay_path: str | None,
        outbox: Queue[tuple[str, object]],
    ) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.parity = parity
        self.address = address
        self.interval = interval
        self.source_mode = source_mode
        self.replay_path = replay_path
        self.outbox = outbox
        self._stop_event = Event()

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        try:
            with open_source(
                self.source_mode,
                self.replay_path,
                port=self.port,
                baud=self.baud,
                parity=self.parity,
                address=self.address,
            ) as reader:
                while not self._stop_event.is_set():
                    self.outbox.put(("reading", reader.read()))
                    self._stop_event.wait(self.interval)
        except Exception as exc:
            self.outbox.put(("error", str(exc)))


def read_sample(
    source_mode: str,
    replay_path: str | None,
    settings: ReaderSettings,
    outbox: Queue[tuple[str, object]],
) -> None:
    # The Tk thread owns the widgets and saves settings after a successful read.
    try:
        with open_source(
            source_mode,
            replay_path,
            port=settings.port,
            baud=settings.baud,
            parity=settings.parity,
            address=settings.address,
        ) as reader:
            outbox.put(("reading", reader.read()))
            outbox.put(("settings", settings))
    except Exception as exc:
        outbox.put(("error", str(exc)))


def run_diagnostic(
    source_mode: str,
    settings: ReaderSettings,
    outbox: Queue[tuple[str, object]],
) -> None:
    try:
        ports = available_ports()
        if source_mode == "Demo":
            port = "DEMO"
            factory = demo_reader_factory
        else:
            port = settings.port
            factory = serial_reader_factory
            if not port:
                raise RuntimeError("select a serial port")
        report = run_diagnostics(
            ports=ports,
            selected_port=port,
            bauds=[settings.baud],
            parities=[settings.parity],
            addresses=[settings.address],
            reader_factory=factory,
        )
        outbox.put(("diagnostic", report))
        outbox.put(("settings", settings))
    except Exception as exc:
        outbox.put(("error", str(exc)))
