#!/usr/bin/env bash
set -eu
revision_dir="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
exec uv run --project "$revision_dir" python -B "$revision_dir/Gui/climber_gui.py"
