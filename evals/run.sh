#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIBLING_DIR="$DIR/../../print-evals"

if [[ -n "${PRINT_EVALS_BIN:-}" ]]; then
  BIN="$PRINT_EVALS_BIN"
  if [[ ! -x "$BIN" ]]; then
    echo "PRINT_EVALS_BIN is set to '$BIN', but it is not executable." >&2
    exit 1
  fi
elif BIN="$(command -v print-evals 2>/dev/null)" && [[ -x "$BIN" ]]; then
  :
elif [[ -x "$SIBLING_DIR/target/release/print-evals" ]]; then
  BIN="$SIBLING_DIR/target/release/print-evals"
elif [[ -f "$SIBLING_DIR/Cargo.toml" ]]; then
  echo "Building print-evals..." >&2
  cargo build --release --manifest-path "$SIBLING_DIR/Cargo.toml"
  BIN="$SIBLING_DIR/target/release/print-evals"
else
  echo "print-evals binary not found. Set PRINT_EVALS_BIN, install print-evals in PATH, or clone it at '$SIBLING_DIR'." >&2
  exit 1
fi

exec "$BIN" --suite "$DIR/tasks.json" "$@"
