import json
from typing import Any, Dict, Iterable


class ProtocolError(ValueError):
    pass


def parse_json_line(raw: bytes, expected_source: str) -> Dict[str, Any]:
    text = raw.decode("utf-8", errors="strict").strip()
    decoder = json.JSONDecoder()
    candidates = []
    cursor = 0
    # UART telemetry can arrive as two JSON packets in one newline-delimited
    # read (or with a boot/debug prefix). Decode complete objects individually
    # instead of passing the concatenated string to json.loads().
    while cursor < len(text):
        start = text.find("{", cursor)
        if start < 0:
            break
        try:
            data, end = decoder.raw_decode(text, start)
        except json.JSONDecodeError:
            cursor = start + 1
            continue
        cursor = end
        if isinstance(data, dict):
            candidates.append(data)
    if not candidates:
        raise ProtocolError("Không tìm thấy JSON telemetry hoàn chỉnh")
    for data in reversed(candidates):
        if data.get("src") == expected_source:
            return data
    sources = [data.get("src") for data in candidates]
    raise ProtocolError(f"Sai nguồn telemetry: {sources!r}, cần {expected_source!r}")


def csv_command(name: str, values: Iterable[Any] = ()) -> str:
    fields = [name]
    for value in values:
        if isinstance(value, float):
            fields.append(f"{value:.6g}")
        else:
            fields.append(str(value))
    return ",".join(fields) + "\n"


def require_vector(data: Dict[str, Any], key: str, size: int) -> list:
    value = data.get(key)
    if not isinstance(value, list) or len(value) != size:
        raise ProtocolError(f"{key} phải có đúng {size} phần tử")
    return value
