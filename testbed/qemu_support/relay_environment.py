"""QMP adapter for abstract Relais-module relay-contact faults."""

from __future__ import annotations

import json
from pathlib import Path
import sys
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from relay_behavior import RelayBehavior  # noqa: E402


class QemuRelayAdapter:
    """Configure the QEMU relay-bank model and read effective contacts."""

    OBJECT_PATH = "/objects/relaismodul_relays"

    def __init__(self, qmp: Any, configuration: dict[str, Any] | None = None):
        self.qmp = qmp
        self.behavior = RelayBehavior()
        self.qmp.execute(
            "object-add",
            {
                "qom-type": "gartennode-relaismodul-relay-bank",
                "id": "relaismodul_relays",
            },
        )
        if configuration:
            self.configure(configuration)

    def configure(self, configuration: dict[str, Any]) -> None:
        self.behavior.configure(configuration)
        self.qmp.set_property(
            self.OBJECT_PATH,
            "error-configuration",
            json.dumps(configuration),
        )

    def configure_json(self, configuration: str) -> None:
        parsed = json.loads(configuration)
        self.configure(parsed)

    def contact_states(self) -> list[bool]:
        return [
            bool(
                self.qmp.get_property(
                    self.OBJECT_PATH, f"contact-state-{relay}"
                )
            )
            for relay in range(1, 7)
        ]

    def contact_state(self, relay: int) -> str:
        if not 1 <= relay <= 6:
            raise ValueError("relay number must be in 1..6")
        closed = bool(
            self.qmp.get_property(
                self.OBJECT_PATH, f"contact-state-{relay}"
            )
        )
        return "CLOSED" if closed else "OPEN"
