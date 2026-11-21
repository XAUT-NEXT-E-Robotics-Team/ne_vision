#!/usr/bin/env bash
set -euo pipefail

preset="${1:-reality_default}"
case "$preset" in
    reality_trt|reality_rknn|reality_ov|reality_default) ;;
    *)
        echo "Usage: $0 [reality_trt|reality_rknn|reality_ov|reality_default]" >&2
        exit 1
        ;;
esac

cmake --preset "$preset"
cmake --build --preset "$preset"
cmake --install build
