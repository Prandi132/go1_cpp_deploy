#!/usr/bin/env bash
# Start or check the Go1 controller from the copied deployment directory.
# Offline check: ./run.sh check
set -euo pipefail

bundle="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
mode="${1:-check}"
if (( $# )); then
    shift
fi

case "$mode" in
    check|hardware) ;;
    -h|--help)
        printf 'Usage: %s [check [up|down|left|right|POLICY_DIR] | hardware [GO1_CTRL_OPTIONS]]\n' "$0"
        exit 0
        ;;
    *)
        printf 'Unknown mode: %s. Use check or hardware.\n' "$mode" >&2
        exit 2
        ;;
esac

case "$(uname -s)-$(uname -m)" in
    Linux-aarch64|Linux-arm64) ;;
    *) printf 'This package runs on Linux ARM64 (aarch64).\n' >&2; exit 2 ;;
esac

controller="$bundle/bin/go1_ctrl"
export LD_LIBRARY_PATH="$bundle/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ ! -x "$controller" ]]; then
    printf 'Controller missing or not executable: %s\n' "$controller" >&2
    exit 1
fi

case "$mode" in
    check)
        if (( $# > 1 )); then
            printf 'Usage: %s check [up|down|left|right|POLICY_DIR]\n' "$0" >&2
            exit 2
        fi
        if (( $# == 0 )); then
            for direction in up down left right; do
                printf '%s: ' "$direction"
                "$controller" --check-slot "$direction" --config "$bundle/config/config.yaml"
            done
            exit 0
        fi
        case "$1" in
            up|down|left|right) exec "$controller" --check-slot "$1" --config "$bundle/config/config.yaml" ;;
            /*) policy="$1" ;;
            *) policy="$bundle/$1" ;;
        esac
        exec "$controller" --check-policy "$policy"
        ;;
    hardware)
        exec "$controller" --hardware --config "$bundle/config/config.yaml" "$@"
        ;;
esac
