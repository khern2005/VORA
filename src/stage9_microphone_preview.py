"""Bridge live Vosk station speech to Stage 9 *offline* mathematical path planning.

No RobotController instance, serial port, motion execution, automatic HOME
confirmation, mesh preflight, or hardware control exists in this module.
The hypothetical starting pose is explicitly supplied by the operator via an
environment variable, not inferred from open-loop counts or speech.
"""
from __future__ import annotations

import math
import os

from stage9_offline_preview import preview_spoken_station


START_ENV = "VORA_OFFLINE_START_DEGREES"


def parse_hypothetical_start(value: str | None):
    """Require a visible, explicit five-joint hypothetical start in degrees."""
    if not value or not value.strip():
        raise ValueError(
            f"Set {START_ENV}='0 0 0 0 0' for a HYPOTHETICAL HOME preview. "
            "This is never a verified physical pose."
        )
    pieces = value.replace(",", " ").split()
    if len(pieces) != 5:
        raise ValueError(f"{START_ENV} must contain exactly five joint angles")
    try:
        result = tuple(float(v) for v in pieces)
    except (ValueError, OverflowError) as exc:
        raise ValueError(f"{START_ENV} must contain five finite numbers") from exc
    if not all(math.isfinite(v) for v in result):
        raise ValueError(f"{START_ENV} must contain five finite numbers")
    return result


def preview_voice_station(text: str, *, start_text: str | None = None, library=None):
    """Audio transcript -> existing speech router -> Stage 9 station math.

    `start_text=None` reads from the environment, never assumes HOME.
    Returns review data with execution_authorized=False. Never calls execute().
    """
    raw = os.environ.get(START_ENV) if start_text is None else start_text
    start = parse_hypothetical_start(raw)
    return preview_spoken_station(text, assumed_start_degrees=start, library=library)
