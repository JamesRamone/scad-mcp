#!/usr/bin/env bash
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="${PRINT_EVALS_BIN:-/var/home/james/code/print-evals/target/release/print-evals}"
if [[ ! -x "$BIN" ]]; then
  BIN="$(command -v print-evals || true)"
fi
if [[ -z "$BIN" || ! -x "$BIN" ]]; then
  echo "Building print-evals..." >&2
  cargo build --release --manifest-path /var/home/james/code/print-evals/Cargo.toml
  BIN="/var/home/james/code/print-evals/target/release/print-evals"
fi
exec "$BIN" --suite "$DIR/tasks.json" "$@"
