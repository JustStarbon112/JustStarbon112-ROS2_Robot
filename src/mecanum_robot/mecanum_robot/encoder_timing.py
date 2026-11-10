"""Timing helpers for cumulative ESP32 encoder telemetry."""

from typing import Mapping, Optional


UINT32_MASK = 0xFFFFFFFF


def encoder_sample_interval(
    previous: Optional[Mapping],
    current: Mapping,
    nominal_period_s: float,
    max_interval_s: float = 0.75,
) -> Optional[float]:
    """Return time covered by a cumulative encoder delta, or None if invalid.

    New ESP32 firmware reports its sample sequence and ``millis()``. Older
    firmware can use the Pi gateway's sequence number to account for frames
    dropped between Pi and laptop. The nominal period is the compatibility
    fallback for gateways that do not yet attach a sequence number.
    """
    nominal = float(nominal_period_s)
    if nominal <= 0.0:
        return None
    if previous is None:
        return nominal

    sequence_key = next(
        (key for key in ("encoder_sample_seq", "bridge_seq")
         if key in previous and key in current),
        None,
    )
    sequence_delta = 1
    if sequence_key is not None:
        try:
            old_seq = int(previous[sequence_key]) & UINT32_MASK
            new_seq = int(current[sequence_key]) & UINT32_MASK
        except (TypeError, ValueError, OverflowError):
            return None
        sequence_delta = (new_seq - old_seq) & UINT32_MASK
        # A large modular delta means a process/firmware restart or corrupt
        # metadata. Rebaseline instead of interpreting it as real travel.
        if not 1 <= sequence_delta <= 32:
            return None

    # Firmware time is captured with the encoder snapshot and is independent
    # of USB buffering, DDS delivery, and the Wi-Fi tunnel's burstiness.
    if (
        "encoder_sample_ms" in previous
        and "encoder_sample_ms" in current
        and sequence_key == "encoder_sample_seq"
    ):
        try:
            old_ms = int(previous["encoder_sample_ms"]) & UINT32_MASK
            new_ms = int(current["encoder_sample_ms"]) & UINT32_MASK
        except (TypeError, ValueError, OverflowError):
            return None
        elapsed_ms = (new_ms - old_ms) & UINT32_MASK
        dt = elapsed_ms / 1000.0
        if elapsed_ms == 0 or dt > max_interval_s:
            return None
        return dt

    # A Pi-side sequence detects missing DDS/tunnel frames. Its nominal sample
    # period is calibrated from the encoder loop (about 64 ms on this robot).
    dt = nominal * sequence_delta
    if dt > max_interval_s:
        return None
    return dt

