Import("env")
import subprocess

try:
    version = subprocess.check_output(
        ["git", "describe", "--tags", "--always", "--dirty"],
        stderr=subprocess.DEVNULL
    ).strip().decode()
except Exception:
    version = "unknown"

env.Append(CPPDEFINES=[("FW_VERSION", '\\"%s\\"' % version)])
