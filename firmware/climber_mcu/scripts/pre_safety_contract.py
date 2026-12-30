"""PlatformIO pre-build hook: keep safety_contract.h synced with safety_contract.json."""
from pathlib import Path
import sys

Import("env")  # noqa: F821  (injected by PlatformIO SCons)

_repo_root = Path(env["PROJECT_DIR"]).resolve().parents[1]  # noqa: F821
if str(_repo_root) not in sys.path:
    sys.path.insert(0, str(_repo_root))

import generate_safety_contract  # noqa: E402

generate_safety_contract.sync_header(check_only=False)
