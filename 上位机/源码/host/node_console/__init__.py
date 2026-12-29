"""Cross-platform serial console for the sensor node."""

HOST_CONSOLE_VERSION = "v2.8"

from .protocol import (
    Config,
    Frame,
    LogPage,
    LogReadRequest,
    LogSource,
    ModuleSchedule,
    NodeCommand,
    Status,
    Telemetry,
    decode_frame,
    encode_frame,
    merge_telemetry,
)
from .serial_client import (
    NodeSerialClient,
    NodeState,
    PortInfo,
    SampleResult,
    list_ports,
)
from .lorawan_fragment import (
    FragmentReassembler,
    encode_fragment,
    encode_fragments,
    fragment_count,
)
from .lorawan_client import (
    ChirpStackMqttTransport,
    ChirpStackUplink,
    LoRaWANConfigResult,
    LoRaWANRequestResult,
    LoRaWANScheduleResult,
    NodeLoRaWANClient,
)
from .mqtt_transport import MqttClient, MqttMessage, MqttProtocolError
from .log import (
    SessionLogWriter,
    TelemetryLogWriter,
    config_to_log_dict,
    status_to_log_dict,
    telemetry_to_log_dict,
    telemetry_to_log_row,
)

__all__ = [
    "Config",
    "HOST_CONSOLE_VERSION",
    "Frame",
    "LogPage",
    "LogReadRequest",
    "LogSource",
    "ModuleSchedule",
    "NodeCommand",
    "Status",
    "Telemetry",
    "merge_telemetry",
    "NodeSerialClient",
    "NodeState",
    "PortInfo",
    "SampleResult",
    "TelemetryLogWriter",
    "SessionLogWriter",
    "config_to_log_dict",
    "status_to_log_dict",
    "telemetry_to_log_dict",
    "list_ports",
    "FragmentReassembler",
    "encode_fragment",
    "encode_fragments",
    "fragment_count",
    "ChirpStackMqttTransport",
    "ChirpStackUplink",
    "LoRaWANConfigResult",
    "LoRaWANRequestResult",
    "LoRaWANScheduleResult",
    "NodeLoRaWANClient",
    "MqttClient",
    "MqttMessage",
    "MqttProtocolError",
    "telemetry_to_log_row",
    "decode_frame",
    "encode_frame",
]
