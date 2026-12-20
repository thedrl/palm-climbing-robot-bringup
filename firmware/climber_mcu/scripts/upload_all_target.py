"""Adds a PlatformIO 'Upload All Units' custom target (sidebar: <env> > Custom)."""
import os

Import("env")  # noqa: F821  (provided by SCons)

_root = os.path.abspath(os.path.join(env.subst("$PROJECT_DIR"), "..", ".."))
_script = os.path.join(_root, "flash_all.py")

env.AddCustomTarget(
    name="upload_all",
    dependencies=None,
    actions=['"$PYTHONEXE" "%s" --yes' % _script],
    title="Upload All Units",
    description="Build bringup_unit0..3 then DFU-upload all four Nano ESP32s concurrently (by USB serial)",
    always_build=True,
)
