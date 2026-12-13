"""Exercise both simulated buses, fusion, the director and the FCC in the application."""

import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time


# Exercise model initialization and the first rollover of the metrics history.
MINIMUM_CYCLES = 450


def run_application(binary, directory):
    environment = {k: v for k, v in os.environ.items() if not k.startswith("AP_")}
    environment.update(
        AP_HARDWARE_MODE="simulation",
        AP_AUDIO_BACKEND="simulator",
        SDL_AUDIODRIVER="dummy",
        SDL_VIDEODRIVER="dummy",
    )
    log = directory / "application.log"
    with log.open("wb") as output, subprocess.Popen(
        [str(binary), "narrow_body"],
        cwd=directory,
        env=environment,
        stdout=output,
        stderr=subprocess.STDOUT,
    ) as process:
        try:
            deadline = time.monotonic() + 18
            while process.poll() is None and time.monotonic() < deadline:
                text = log.read_text(errors="replace")
                if any(int(c) >= MINIMUM_CYCLES for c in re.findall(r"Application update cycle (\d+)", text)):
                    process.terminate()
                    break
                time.sleep(0.05)
            else:
                raise RuntimeError("Application stopped or failed to sustain the control loop")
            if process.wait(timeout=12) != 0:
                raise RuntimeError("Application reported a fault during the simulation")
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
    return log.read_text(errors="replace")


def verify(text):
    report = re.search(
        r"Simulation recorded (\d+) application cycles, (\d+) state publications, "
        r"(\d+) successful director validations, (\d+) rejected director inputs, "
        r"(\d+) sensor to actuator samples, (\d+) delay violations, "
        r"([\d.]+) ms maximum delay and (\d+) lost observations\.",
        text,
    )
    if not report or "Autopilot System shutting down" not in text:
        raise RuntimeError("Application did not finish reporting control measurements")
    print(report.group())
    cycles, states, accepted, rejected, outputs, violations, delay, lost = map(float, report.groups())
    if min(cycles, states, outputs) < MINIMUM_CYCLES or accepted < 40:
        raise RuntimeError("Application control or guidance stopped processing new samples")
    if rejected or lost:
        raise RuntimeError("Director rejected a nominal input or monitoring lost data")
    if re.search(r"\[(?:ERROR|CRITICAL)\]|Primary sensor failure detected|Frozen value detected", text):
        raise RuntimeError("Nominal cruise reported a sensor or application fault")
    if violations or delay > 40:
        raise RuntimeError("Nominal sensor to actuator latency exceeded 40 ms")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        try:
            verify(run_application(Path(sys.argv[1]).resolve(), root))
        except Exception:
            console = root / "application.log"
            if console.exists():
                lines = console.read_text(errors="replace").splitlines()
                faults = [line for line in lines if re.search(r"ERROR|CRITICAL|failed|violation", line)]
                print("\n".join(faults[:12] + lines[-15:]), file=sys.stderr)
            raise
