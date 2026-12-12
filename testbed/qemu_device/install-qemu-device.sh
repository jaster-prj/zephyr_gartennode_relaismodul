#!/usr/bin/env bash
set -euo pipefail

qemu_source="${1:?usage: install-qemu-device.sh QEMU_SOURCE_DIR}"
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
model_dir="$script_dir/../relay_model"
device_target="$qemu_source/backends/gartennode_relaismodul_relay_behavior.c"
model_target="$qemu_source/backends/gartennode_relay_model.c"
meson_file="$qemu_source/backends/meson.build"
qom_schema="$qemu_source/qapi/qom.json"

[[ -f "$qemu_source/meson.build" && -f "$meson_file" && -f "$qom_schema" ]] || {
  echo "Not a QEMU source tree: $qemu_source" >&2
  exit 1
}

cp "$script_dir/relay_behavior.c" "$device_target"
cp "$model_dir/relay_model.c" "$model_target"
cp "$model_dir/relay_model.h" "$qemu_source/backends/relay_model.h"
grep -q "gartennode_relaismodul_relay_behavior.c" "$meson_file" || \
  sed -i "/^), numa])/a system_ss.add(files('gartennode_relaismodul_relay_behavior.c'))" "$meson_file"
grep -q "gartennode_relay_model.c" "$meson_file" || \
  sed -i "/^), numa])/a system_ss.add(files('gartennode_relay_model.c'))" "$meson_file"

python3 - "$qom_schema" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")
qom_type = "gartennode-relaismodul-relay-bank"
struct_name = "GartenNodeRelaismodulRelayBankProperties"

if f"'{qom_type}'," not in text:
    marker = "    'filter-buffer',"
    if marker not in text:
        raise SystemExit(f"QEMU ObjectType enum layout not recognized: {path}")
    text = text.replace(marker, f"    '{qom_type}',\n" + marker, 1)

if f"'{qom_type}':" not in text:
    marker = "      'filter-buffer':"
    if marker not in text:
        raise SystemExit(f"QEMU QOM schema layout not recognized: {path}")
    text = text.replace(
        marker, f"      '{qom_type}': '{struct_name}',\n" + marker, 1
    )

marker = "##\n# @ObjectOptions:"
definition = f"""##
# @{struct_name}:
#
# Configuration for the abstract six-relay contact behavior.
#
# @error-configuration: JSON relay1..relay6 mode configuration.
##
{{ 'struct': '{struct_name}',
   'data': {{
       '*error-configuration': 'str'
   }} }}

"""
if marker not in text:
    raise SystemExit(f"QEMU ObjectOptions marker not found: {path}")
begin = text.find(f"##\n# @{struct_name}:")
if begin >= 0:
    end = text.index(marker, begin)
    text = text[:begin] + definition + text[end:]
else:
    text = text.replace(marker, definition + marker, 1)
path.write_text(text, encoding="utf-8")
PY
