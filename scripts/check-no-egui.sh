#!/usr/bin/env bash
# Layering guard (crate-restructure round): the GUI-free crates must not pull
# in egui / eframe / winit / wgpu, directly or transitively.
#   usage: scripts/check-no-egui.sh
set -euo pipefail
cd "$(dirname "$0")/.."
status=0
for c in nx-i18n section-properties structural-analysis design-codes structural-model; do
    hits=$(cargo tree -p "$c" -e normal --prefix none 2>/dev/null | grep -E '^(egui|eframe|epaint|winit|wgpu|glow)[ -]' | sort -u || true)
    if [ -n "$hits" ]; then
        echo "FAIL $c depends on GUI crates:"; echo "$hits"; status=1
    else
        echo "ok   $c (no egui/eframe/winit/wgpu)"
    fi
done
exit $status
