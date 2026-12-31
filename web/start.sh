#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
test -f frontend/dist/index.html || { echo 'Missing frontend/dist. Run npm ci && npm run build in web/frontend.' >&2; exit 1; }
exec "${NV_PYTHON:-.venv/bin/python}" -m daemon.server
