"""Native-sim adapter for six-relay contact behavior and dashboard state."""

from __future__ import annotations

import json
import logging
import os
import socket
import sys
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import paho.mqtt.client as mqtt

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from relay_behavior import RelayBehavior  # noqa: E402

LOG = logging.getLogger("relaismodul-native-sim-adapter")


class NativeSimAdapter:
    """Translate dashboard configuration and native GPIO snapshots to the model."""

    def __init__(
        self,
        client,
        garden_id: str = "garden-1",
        module_id: str = "relais-1",
    ):
        self.client = client
        self.base = f"garden/{garden_id}/modules/{module_id}"
        self.configuration_topic = f"{self.base}/input/relay_error_configuration"
        self.behavior = RelayBehavior()
        self.lock = threading.RLock()
        self.latest_snapshot: tuple[str, bytes] | None = None
        self.last_gpio_payload: bytes | None = None
        self.last_contacts: tuple[bool, ...] | None = None
        client.on_connect = self.on_connect
        client.on_message = self.on_message

    def on_connect(self, client, _userdata, _flags, reason_code, _properties=None):
        if int(getattr(reason_code, "value", reason_code)) != 0:
            LOG.error("Dashboard MQTT connection failed: %s", reason_code)
            return
        client.subscribe(self.configuration_topic, qos=1)
        LOG.info("Subscribed to relay error configuration %s", self.configuration_topic)

    def on_message(self, _client, _userdata, message):
        if message.topic != self.configuration_topic:
            return
        try:
            configuration = json.loads(bytes(message.payload).decode("utf-8"))
            with self.lock:
                self.behavior.configure(configuration)
            self.tick()
            LOG.info("Applied dashboard relay error configuration")
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
            LOG.warning("Ignoring invalid relay error configuration: %s", exc)

    def process_output_snapshot(self, topic: str, payload: bytes) -> bool:
        """Publish the raw GPIO state and separately modeled contact states."""
        if len(payload) != 6 or any(value not in (0, 1) for value in payload):
            return False
        raw = bytes(payload)
        with self.lock:
            self.latest_snapshot = (topic, raw)
            publish_gpio = raw != self.last_gpio_payload
            self.last_gpio_payload = raw
        if publish_gpio:
            self.client.publish(topic, raw, qos=1, retain=True)
        self.tick()
        return True

    def tick(self) -> None:
        """Recalculate effective relay contacts from the latest GPIO input."""
        with self.lock:
            if self.latest_snapshot is None:
                return
            _topic, payload = self.latest_snapshot
            contacts = tuple(self.behavior.update([bool(value) for value in payload]))
            if contacts == self.last_contacts:
                return
            self.last_contacts = contacts
        for relay, closed in enumerate(contacts, start=1):
            self.client.publish(
                f"{self.base}/state/relay/{relay}/contact",
                "CLOSED" if closed else "OPEN",
                qos=1,
                retain=True,
            )


def receive(port: int, topic: str, adapter: NativeSimAdapter, stop: threading.Event) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.5)
    LOG.info("Receiving native GPIO UDP port %d for %s", port, topic)
    try:
        while not stop.is_set():
            try:
                payload, _ = sock.recvfrom(64)
            except TimeoutError:
                continue
            if not adapter.process_output_snapshot(topic, payload):
                LOG.warning("Ignoring invalid GPIO snapshot on UDP port %d", port)
    finally:
        sock.close()


def main() -> None:
    import paho.mqtt.client as mqtt

    logging.basicConfig(level=logging.INFO)
    garden = os.environ.get("GARDEN_ID", "garden-1")
    module = os.environ.get("MODULE_ID", "relais-1")
    specs = os.environ["GPIO_TOPICS"].split(",")
    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=os.environ["MQTT_CLIENT_ID"],
        clean_session=True,
    )
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    adapter = NativeSimAdapter(client, garden, module)
    client.connect(
        os.environ.get("MQTT_HOST", "dashboard-mqtt"),
        int(os.environ.get("MQTT_PORT", "1883")),
        keepalive=30,
    )
    client.loop_start()
    stop = threading.Event()
    workers = []
    try:
        def recalculate_model() -> None:
            while not stop.wait(0.01):
                adapter.tick()

        model_worker = threading.Thread(target=recalculate_model, daemon=True)
        model_worker.start()
        workers.append(model_worker)
        for spec in specs:
            port_text, topic_path = spec.split("=", 1)
            topic = topic_path.replace("{garden}", garden)
            worker = threading.Thread(
                target=receive,
                args=(int(port_text), topic, adapter, stop),
                daemon=True,
            )
            worker.start()
            workers.append(worker)
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for worker in workers:
            worker.join(timeout=1)
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
