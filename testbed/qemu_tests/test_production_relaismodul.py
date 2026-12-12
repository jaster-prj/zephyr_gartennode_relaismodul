"""Standalone production Relais module tests using GartenNode QEMU."""

import os
from contextlib import contextmanager
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
QEMU_REPO = ROOT.parent / "zephyr_gartennode_qemu"
sys.path.insert(0, str(QEMU_REPO / "tools"))
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from qmp_client import QMPClient  # noqa: E402
from udp_can_protocol import CanFrame, decode, encode  # noqa: E402
from relay_environment import QemuRelayAdapter  # noqa: E402

QEMU = Path(os.environ.get("QEMU_SYSTEM_ARM", QEMU_REPO / "build/qemu-system-arm"))
FIRMWARE = os.environ.get("GARTENNODE_FIRMWARE")
NODE_ID = int(os.environ.get("GARTENNODE_NODE_ID", "11"), 0)
BOOT_VECTOR_OFFSET = os.environ.get("GARTENNODE_BOOT_VECTOR_OFFSET", "0x10400")
RELAY_COUNT = 6
RELAY_PINS = (2, 1, 0, 5, 4, 3)
PCF8575 = "/machine/peripheral/pcf8575"


class ProductionRelaisModuleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not FIRMWARE or not Path(FIRMWARE).is_file():
            raise unittest.SkipTest("set GARTENNODE_FIRMWARE to a Relais module ELF")
        if not QEMU.is_file():
            raise unittest.SkipTest(f"QEMU binary not found: {QEMU}")

    @contextmanager
    def _running_firmware(self):
        with tempfile.TemporaryDirectory(prefix="relais-prod-", dir="/tmp") as temp:
            flash = Path(temp) / "w25q128.img"
            flash.write_bytes(b"\xff" * (16 * 1024 * 1024))
            qmp_path = Path(temp) / "qmp.sock"

            peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            peer.bind(("127.0.0.1", 0))
            peer.settimeout(0.1)
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            probe.bind(("127.0.0.1", 0))
            local_port = probe.getsockname()[1]
            probe.close()

            qemu = subprocess.Popen(
                [
                    str(QEMU), "-M",
                    f"gartennode,canbus=bus0,boot-vector-offset={BOOT_VECTOR_OFFSET}",
                    "-object", "can-bus,id=bus0",
                    "-object",
                    f"can-host-udp,id=udp0,canbus=bus0,host=127.0.0.1,"
                    f"port={peer.getsockname()[1]},local-port={local_port}",
                    "-drive", f"if=pflash,index=0,format=raw,file={flash}",
                    "-kernel", FIRMWARE, "-nographic", "-monitor", "none",
                    "-qmp", f"unix:{qmp_path},server=on,wait=off",
                    "-S", "-icount", "shift=0,sleep=off",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            qmp = None
            try:
                deadline = time.monotonic() + 5
                while not qmp_path.exists() and time.monotonic() < deadline:
                    if qemu.poll() is not None:
                        self.fail(f"QEMU exited: {qemu.stderr.read().decode(errors='replace')}")
                    time.sleep(0.01)
                self.assertTrue(qmp_path.exists(), "QMP socket did not appear")
                qmp = QMPClient(str(qmp_path))
                qmp.execute("cont")
                self._wait_bootup(peer)
                yield peer, local_port, qmp
            finally:
                if qmp is not None:
                    qmp.close()
                qemu.terminate()
                try:
                    qemu.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    qemu.kill()
                    qemu.wait()
                qemu.stderr.close()
                peer.close()

    def test_each_relay_command_accepts_on_and_off(self):
        """Each 0x2102 command subindex accepts ON and OFF SDO writes."""
        for relay in range(RELAY_COUNT):
            subindex = relay + 1
            with self._running_firmware() as (peer, port, qmp):
                for value in (1, 0, 1):
                    with self.subTest(relay=subindex, value=value):
                        self._download(peer, port, 0x2102, subindex, value)
                        self._wait_output_latch(
                            qmp, 1 << RELAY_PINS[relay], value
                        )

    def test_error_modes_override_contacts_without_changing_firmware_outputs(self):
        with self._running_firmware() as (peer, port, qmp):
            relays = QemuRelayAdapter(qmp)
            relays.configure({
                "relay1": "Stay OPEN",
                "relay2": "Stay CLOSE",
                "relay3": "Normal",
            })
            for relay in (1, 2, 3):
                self._download(peer, port, 0x2102, relay, 1)
            mask = sum(1 << pin for pin in RELAY_PINS[:3])
            self._wait_output_latch(qmp, mask, mask)

            self.assertEqual(relays.contact_state(1), "OPEN")
            self.assertEqual(relays.contact_state(2), "CLOSED")
            self.assertEqual(relays.contact_state(3), "CLOSED")
            self.assertEqual(qmp.get_property(PCF8575, "output-latch") & mask, mask)

            self._download(peer, port, 0x2102, 2, 0)
            self._wait_output_latch(qmp, 1 << RELAY_PINS[1], 0)
            self.assertEqual(relays.contact_state(2), "CLOSED")

    def _wait_bootup(self, peer):
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id == 0x700 + NODE_ID and frame.data == b"\0":
                return
        self.fail(f"CANopen boot-up not observed for node {NODE_ID}")

    def _exchange(self, peer, port, index, subindex, request, upload=False):
        packet = encode(CanFrame(0x600 + NODE_ID, 8, 0, request.ljust(8, b"\0")))
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            peer.sendto(packet, ("127.0.0.1", port))
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id != 0x580 + NODE_ID or frame.dlc != 8:
                continue
            if frame.data[1:4] != index.to_bytes(2, "little") + bytes((subindex,)):
                continue
            if frame.data[0] == 0x80:
                abort = int.from_bytes(frame.data[4:8], "little")
                self.fail(f"SDO abort 0x{abort:08x} at {index:04x}:{subindex:02x}")
            if upload and frame.data[0] & 0xE0 == 0x40:
                return frame.data
            if not upload and frame.data[0] == 0x60:
                return frame.data
        self.fail(f"SDO timeout at {index:04x}:{subindex:02x}")

    def _download(self, peer, port, index, subindex, value):
        request = bytes((0x2F,)) + index.to_bytes(2, "little") + bytes((subindex,))
        self._exchange(peer, port, index, subindex, request + bytes((value,)))

    def _upload(self, peer, port, index, subindex):
        request = b"\x40" + index.to_bytes(2, "little") + bytes((subindex,))
        response = self._exchange(peer, port, index, subindex, request, upload=True)
        size = 4 - ((response[0] >> 2) & 3) if response[0] & 1 else 4
        return int.from_bytes(response[4:4 + size], "little")

    def _wait_output_latch(self, qmp, mask, value):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            latch = qmp.get_property(PCF8575, "output-latch")
            expected = mask if value else 0
            if (latch & mask) == expected:
                return
            time.sleep(0.01)
        self.fail(f"PCF8575 output latch 0x{latch:04x} did not match {value}")

if __name__ == "__main__":
    unittest.main()
