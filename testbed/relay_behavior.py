"""Python adapter for the shared native/QEMU relay error model."""

from __future__ import annotations

import ctypes
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
from typing import Any


ROOT = Path(__file__).resolve().parent
RELAY_COUNT = 6
NORMAL = "Normal"
STAY_OPEN = "Stay OPEN"
STAY_CLOSE = "Stay CLOSE"


class _RelayModel(ctypes.Structure):
    _fields_ = [
        ("relay_count", ctypes.c_size_t),
        ("modes", ctypes.c_int * 8),
    ]


def _load_model() -> ctypes.CDLL:
    source = ROOT / "relay_model" / "relay_model.c"
    header = ROOT / "relay_model" / "relay_model.h"
    configured = os.environ.get("GARTENNODE_RELAY_MODEL_LIBRARY")
    if configured:
        library_path = Path(configured)
    else:
        digest = hashlib.sha256(source.read_bytes() + header.read_bytes()).hexdigest()[:16]
        cache = Path(tempfile.gettempdir()) / "zephyr-relay-model"
        cache.mkdir(parents=True, exist_ok=True)
        library_path = cache / f"librelay_model-{digest}.so"
        if not library_path.is_file():
            subprocess.run(
                [
                    os.environ.get("CC", "cc"), "-std=c99", "-O2", "-fPIC",
                    "-shared", str(source), "-o", str(library_path),
                ],
                check=True,
                capture_output=True,
                text=True,
            )

    lib = ctypes.CDLL(str(library_path))
    lib.gartennode_relay_model_init.argtypes = [
        ctypes.POINTER(_RelayModel), ctypes.c_size_t,
    ]
    lib.gartennode_relay_model_init.restype = ctypes.c_int
    lib.gartennode_relay_model_parse_mode.argtypes = [
        ctypes.c_char_p, ctypes.POINTER(ctypes.c_int),
    ]
    lib.gartennode_relay_model_parse_mode.restype = ctypes.c_int
    lib.gartennode_relay_model_set_mode.argtypes = [
        ctypes.POINTER(_RelayModel), ctypes.c_size_t, ctypes.c_int,
    ]
    lib.gartennode_relay_model_set_mode.restype = ctypes.c_int
    lib.gartennode_relay_model_update.argtypes = [
        ctypes.POINTER(_RelayModel), ctypes.POINTER(ctypes.c_bool),
        ctypes.c_size_t, ctypes.POINTER(ctypes.c_bool),
    ]
    lib.gartennode_relay_model_update.restype = ctypes.c_int
    return lib


_MODEL = _load_model()
_MODE_NAMES = {0: NORMAL, 1: STAY_OPEN, 2: STAY_CLOSE}


class RelayBehavior:
    """Keep the existing Python API while delegating relay behavior to C."""

    def __init__(self) -> None:
        self._model = _RelayModel()
        if _MODEL.gartennode_relay_model_init(
            ctypes.byref(self._model), RELAY_COUNT
        ):
            raise RuntimeError("could not initialize relay model")

    @property
    def modes(self) -> list[str]:
        return [_MODE_NAMES[int(mode)] for mode in self._model.modes[:RELAY_COUNT]]

    def configure(self, configuration: dict[str, Any]) -> None:
        """Atomically set any specified relay1..relayN modes."""
        if not isinstance(configuration, dict):
            raise ValueError("relay error configuration must be a JSON object")
        candidate = _RelayModel()
        ctypes.memmove(ctypes.byref(candidate), ctypes.byref(self._model),
                       ctypes.sizeof(_RelayModel))
        for key, value in configuration.items():
            if not isinstance(key, str) or not key.startswith("relay") or not key[5:].isdigit():
                raise ValueError(f"unknown relay configuration key: {key}")
            index = int(key[5:]) - 1
            if not 0 <= index < RELAY_COUNT:
                raise ValueError(f"relay index out of range: {key}")
            if key != f"relay{index + 1}":
                raise ValueError(f"unknown relay configuration key: {key}")
            mode = ctypes.c_int()
            if not isinstance(value, str) or _MODEL.gartennode_relay_model_parse_mode(
                value.encode("utf-8"), ctypes.byref(mode)
            ):
                raise ValueError(
                    f"relay mode must be one of {NORMAL}, {STAY_OPEN}, {STAY_CLOSE}"
                )
            if _MODEL.gartennode_relay_model_set_mode(
                ctypes.byref(candidate), index, mode.value
            ):
                raise ValueError(f"invalid relay mode for {key}")
        self._model = candidate

    def update(self, commanded: list[bool] | tuple[bool, ...]) -> list[bool]:
        """Return effective logical contact closure; True means closed."""
        if len(commanded) != RELAY_COUNT:
            raise ValueError(f"expected {RELAY_COUNT} relay commands")
        commands = (ctypes.c_bool * RELAY_COUNT)(*(bool(value) for value in commanded))
        contacts = (ctypes.c_bool * RELAY_COUNT)()
        if _MODEL.gartennode_relay_model_update(
            ctypes.byref(self._model), commands, RELAY_COUNT, contacts
        ):
            raise ValueError("invalid relay model update")
        return list(contacts)
