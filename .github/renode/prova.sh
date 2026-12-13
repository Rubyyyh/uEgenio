#!/bin/bash
# Accende un firmware nell'emulatore Renode e lo prova (firmware.robot).
# Uso: .github/renode/prova.sh <file .bin> <versione attesa, es. 71557e5>
set -euo pipefail
bin=$(realpath "$1")
versione="$2"
tmp="${RUNNER_TEMP:-/tmp}"
renode="$tmp/renode"

if [ ! -x "$renode/renode-test" ]; then
  curl -fsSL --retry 3 -o "$tmp/renode.tar.gz" https://builds.renode.io/renode-latest.linux-portable-dotnet.tar.gz
  mkdir -p "$renode"
  tar -xzf "$tmp/renode.tar.gz" -C "$renode" --strip-components=1
  /usr/bin/python3 -m venv "$renode/venv"
  "$renode/venv/bin/pip" install -q -r "$renode/tests/requirements.txt"
fi
"$renode/renode" --version

echo "Firmware: $bin, versione attesa: $versione"
PATH="$renode/venv/bin:$PATH" FW_BIN="$bin" FW_VERSIONE="$versione" \
  "$renode/renode-test" --results-dir "$tmp/risultati-renode" "$(dirname "$0")/firmware.robot"
