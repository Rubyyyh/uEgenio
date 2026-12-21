#!/bin/bash
# Accende un firmware nell'emulatore Renode e lo prova (firmware.robot).
# Uso: .github/renode/prova.sh <file .bin> <versione attesa, es. 71557e5>
set -euo pipefail
bin=$(realpath "$1")
versione="$2"
tmp="${RUNNER_TEMP:-/tmp}"
renode="$tmp/renode"

# Versione fissa e controllata: "latest" cambierebbe da sola sotto la prova.
# Per aggiornarla: cambia la versione, lancia la prova e copia l'impronta che stampa.
RENODE_VERSION=1.16.1
RENODE_SHA256=00e113cdbd0f5354cf2f64bbe3f5a070d8958409542fca66e45ac97d982938c0

if [ ! -x "$renode/renode-test" ]; then
  curl -fsSL --retry 3 -o "$tmp/renode.tar.gz" \
    "https://github.com/renode/renode/releases/download/v$RENODE_VERSION/renode-$RENODE_VERSION.linux-portable-dotnet.tar.gz"
  got=$(sha256sum "$tmp/renode.tar.gz" | cut -d' ' -f1)
  if [ "$got" != "$RENODE_SHA256" ]; then
    echo "::error::Renode $RENODE_VERSION scaricato con impronta $got, attesa $RENODE_SHA256"
    exit 1
  fi
  mkdir -p "$renode"
  tar -xzf "$tmp/renode.tar.gz" -C "$renode" --strip-components=1
  /usr/bin/python3 -m venv "$renode/venv"
  "$renode/venv/bin/pip" install -q -r "$renode/tests/requirements.txt"
fi
"$renode/renode" --version

echo "Firmware: $bin, versione attesa: $versione"
PATH="$renode/venv/bin:$PATH" FW_BIN="$bin" FW_VERSIONE="$versione" \
  "$renode/renode-test" --results-dir "$tmp/risultati-renode" "$(dirname "$0")/firmware.robot"
