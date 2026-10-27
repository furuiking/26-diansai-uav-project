"""ASCII framing used by the F407/Raspberry Pi mission link."""

from dataclasses import dataclass
import re


MAX_FRAME_BYTES = 192
_SEQ_RE = re.compile(r"^[0-9A-F]{4}$")
_TYPE_RE = re.compile(r"^[A-Z][A-Z0-9_]*$")
_CRC_RE = re.compile(r"^[0-9A-F]{4}$")


class FrameError(ValueError):
    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


@dataclass(frozen=True)
class Frame:
    source: str
    sequence: int
    message_type: str
    value: str


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def encode_frame(source: str, sequence: int, message_type: str, value: str) -> bytes:
    if source not in {"CAR", "RPI"}:
        raise FrameError("FORMAT")
    if not 0 <= sequence <= 0xFFFF:
        raise FrameError("SEQ")
    if not _TYPE_RE.fullmatch(message_type):
        raise FrameError("TYPE")
    if not value or any(character in value for character in ",*\r\n"):
        raise FrameError("VALUE")

    body = f"{source},{sequence:04X},{message_type},{value}".encode("ascii")
    frame = b"$" + body + f"*{crc16_modbus(body):04X}\r\n".encode("ascii")
    if len(frame) > MAX_FRAME_BYTES:
        raise FrameError("FORMAT")
    return frame


def decode_frame(raw: bytes) -> Frame:
    if len(raw) > MAX_FRAME_BYTES or not raw.startswith(b"$") or not raw.endswith(b"\r\n"):
        raise FrameError("FORMAT")
    try:
        text = raw.decode("ascii")
    except UnicodeDecodeError as error:
        raise FrameError("FORMAT") from error

    payload = text[1:-2]
    if payload.count("*") != 1:
        raise FrameError("FORMAT")
    body, crc_text = payload.rsplit("*", 1)
    if not _CRC_RE.fullmatch(crc_text):
        raise FrameError("CRC")
    if crc16_modbus(body.encode("ascii")) != int(crc_text, 16):
        raise FrameError("CRC")

    fields = body.split(",")
    if len(fields) != 4:
        raise FrameError("FORMAT")
    source, sequence_text, message_type, value = fields
    if source not in {"CAR", "RPI"}:
        raise FrameError("FORMAT")
    if not _SEQ_RE.fullmatch(sequence_text):
        raise FrameError("SEQ")
    if not _TYPE_RE.fullmatch(message_type):
        raise FrameError("TYPE")
    if not value or any(character in value for character in "*\r\n"):
        raise FrameError("VALUE")
    return Frame(source, int(sequence_text, 16), message_type, value)


def recover_sequence(raw: bytes) -> int | None:
    """Recover a valid sequence from a malformed frame so a NACK can be addressed."""
    match = re.match(br"^\$[A-Z]+,([0-9A-F]{4}),", raw)
    return int(match.group(1), 16) if match else None
