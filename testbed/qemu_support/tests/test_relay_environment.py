import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "qemu_support"))
from relay_environment import QemuRelayAdapter  # noqa: E402


class QemuRelayAdapterTests(unittest.TestCase):
    def setUp(self):
        self.qmp = Mock()
        self.adapter = QemuRelayAdapter(self.qmp)

    def test_adds_qom_model_and_sets_per_relay_modes(self):
        self.adapter.configure({"relay1": "Stay OPEN", "relay6": "Stay CLOSE"})
        self.qmp.execute.assert_called_once_with(
            "object-add",
            {
                "qom-type": "gartennode-relaismodul-relay-bank",
                "id": "relaismodul_relays",
            },
        )
        self.qmp.set_property.assert_called_once_with(
            "/objects/relaismodul_relays",
            "error-configuration",
            '{"relay1": "Stay OPEN", "relay6": "Stay CLOSE"}',
        )

    def test_reads_six_qemu_contact_states(self):
        self.qmp.get_property.side_effect = lambda _path, name: name in {
            "contact-state-2", "contact-state-4"
        }
        self.assertEqual(
            self.adapter.contact_states(),
            [False, True, False, True, False, False],
        )

    def test_rejects_relay_outside_six_channel_bank(self):
        with self.assertRaises(ValueError):
            self.adapter.contact_state(7)


if __name__ == "__main__":
    unittest.main()
