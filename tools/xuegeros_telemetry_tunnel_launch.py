"""Launch the read-only SSH tunnel without a Windows console."""

import os
from pathlib import Path
import subprocess


def main() -> int:
    script = Path(__file__).with_name("xuegeros_telemetry_tunnel.ps1")
    powershell = Path(os.environ["SystemRoot"]) / "System32/WindowsPowerShell/v1.0/powershell.exe"
    log_dir = script.parent.parent / "tmp"
    log_dir.mkdir(exist_ok=True)
    with (log_dir / "telemetry-ssh.log").open("ab") as log:
        result = subprocess.run(
            [str(powershell), "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(script)],
            creationflags=subprocess.CREATE_NO_WINDOW,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=False,
        )
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
