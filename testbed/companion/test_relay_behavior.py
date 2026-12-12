import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "companion"))
from relay_behavior import RelayBehavior  # noqa: E402
from companion import NativeSimAdapter  # noqa: E402


class RelayBehaviorTests(unittest.TestCase):
    def test_normal_and_stuck_contact_modes(self):
        behavior = RelayBehavior()
        behavior.configure({"relay2": "Stay OPEN", "relay3": "Stay CLOSE"})
        self.assertEqual(
            behavior.update([True, True, False, False, True, False]),
            [True, False, True, False, True, False],
        )

    def test_mode_aliases_are_normalized_by_shared_model(self):
        behavior = RelayBehavior()
        behavior.configure({"relay1": "stay_closed", "relay2": "  stay   open "})
        self.assertEqual(
            behavior.update([False] * 6),
            [True, False, False, False, False, False],
        )

    def test_invalid_configuration_is_atomic(self):
        behavior = RelayBehavior()
        behavior.configure({"relay1": "Stay CLOSE"})
        with self.assertRaises(ValueError):
            behavior.configure({"relay2": "Stay OPEN", "relay7": "Normal"})
        self.assertEqual(behavior.modes[0], "Stay CLOSE")
        self.assertEqual(behavior.modes[1], "Normal")


class NativeSimAdapterTests(unittest.TestCase):
    def setUp(self):
        self.client = Mock()
        self.adapter = NativeSimAdapter(self.client, "garden-test", "relays-test")
        self.topic = "garden/garden-test/modules/relays-test/state/gpio/outputs"

    def test_dashboard_configuration_is_received_by_adapter_then_model(self):
        self.adapter.on_connect(self.client, None, None, SimpleNamespace(value=0))
        self.client.subscribe.assert_called_once_with(
            "garden/garden-test/modules/relays-test/input/relay_error_configuration",
            qos=1,
        )
        self.adapter.on_message(
            None,
            None,
            SimpleNamespace(
                topic="garden/garden-test/modules/relays-test/input/relay_error_configuration",
                payload=b'{"relay1":"Stay OPEN","relay2":"Stay CLOSE"}',
            ),
        )
        self.adapter.process_output_snapshot(self.topic, bytes((1, 0, 0, 1, 0, 1)))
        self.client.publish.assert_any_call(
            "garden/garden-test/modules/relays-test/state/relay/1/contact",
            "OPEN",
            qos=1,
            retain=True,
        )
        self.client.publish.assert_any_call(
            "garden/garden-test/modules/relays-test/state/relay/2/contact",
            "CLOSED",
            qos=1,
            retain=True,
        )

    def test_raw_gpio_is_separate_and_invalid_snapshots_are_rejected(self):
        payload = bytes((0, 1, 0, 1, 0, 1))
        self.assertTrue(self.adapter.process_output_snapshot(self.topic, payload))
        self.client.publish.assert_any_call(self.topic, payload, qos=1, retain=True)
        self.assertFalse(self.adapter.process_output_snapshot(self.topic, b"\x01"))


if __name__ == "__main__":
    unittest.main()
