# Production Relais-module tests under GartenNode QEMU

The standalone tests in `testbed/qemu_tests` boot the production GartenNode
firmware (CANopen node ID 11) and verify that each of the six relay command
subindices changes its corresponding PCF8575 output pin for ON and OFF.
The [relay test diagram](relais-module-relay-test-environment.svg) shows the
QEMU and native-sim behavior paths, including isolated contact fault injection.

The six relay contacts support `Normal`, `Stay OPEN`, and `Stay CLOSE` modes.
For native-sim, publish a JSON object to
`garden/{garden}/modules/relais-1/input/relay_error_configuration`, for example
`{"relay1":"Stay OPEN","relay4":"Stay CLOSE"}`. Effective contacts are reported
separately at `state/relay/{channel}/contact`; raw GPIO and firmware CANopen
outputs remain the commanded state.

Build the production image in the Zephyr development container:

```sh
docker run --rm \
  -v "$PWD:/workspace/application" \
  -v /path/to/gartennode.pem:/workspace/bootloader/mcuboot/gartennode.pem:ro \
  -w /workspace ghcr.io/jaster-prj/devcontainer-zephyr:latest \
  /opt/venv/bin/west build -b gartennode application \
    --build-dir application/build/gartennode-qemu-prod
```

Install the QEMU relay behavior model into the shared QEMU source tree and
rebuild QEMU:

```sh
bash testbed/qemu_device/install-qemu-device.sh \
  ../zephyr_gartennode_qemu/qemu-src
ninja -C ../zephyr_gartennode_qemu/build/qemu qemu-system-arm
```

Run only the production tests:

```sh
QEMU_SYSTEM_ARM=../zephyr_gartennode_qemu/build/qemu-system-arm \
GARTENNODE_FIRMWARE="$PWD/build/gartennode-qemu-prod/zephyr/zephyr.elf" \
python3 -m unittest discover -s testbed/qemu_tests \
  -p 'test_production*.py' -v
```

The shared QEMU model connects a PCF8575 at I2C address `0x27`. Production
tests inspect its QMP `output-latch` and the `gartennode-relaismodul-relay-bank`
QOM contact states. Fault injection changes only modeled contact state, not the
PCF8575 latch, firmware outputs, or CANopen object dictionary.
