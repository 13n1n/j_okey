#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
for p in $(podman pod ls -q --filter name=j_okey 2>/dev/null) \
         $(podman pod ls --format '{{.Name}}' 2>/dev/null | grep -E '^[a-z]+-[a-z]+-[0-9]+$' || true); do
  podman pod rm -f "$p" >/dev/null 2>&1 || true
done
podman pod rm -f j_okey-dispatch >/dev/null 2>&1 || true
echo "stopped"
