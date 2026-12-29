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
    if not report or "Pepe Autopilot shutting down" not in text:
        raise RuntimeError("Application did not finish reporting control measurements")
    print(report.group())
    cycles, states, accepted, rejected, outputs, violations, delay, lost = map(float, report.groups())
    protection = re.search(
        r"FCC recorded (\d+) envelope and (\d+) stall update failures\.", text
    )
    if not protection:
        raise RuntimeError("Missing protection update diagnostics")
    print(protection.group())
    for task in re.findall(r"\w+ recorded \d+ budget overruns and \d+ missed releases\.", text):
        print(task)
    if states - max(map(int, protection.groups())) < MINIMUM_CYCLES:
        raise RuntimeError("Too few fresh protection updates reached the FCC")
    measurements = re.search(r"FCC accepted (\d+) fresh sensor measurements\.", text)
    if not measurements or int(measurements[1]) != states:
        raise RuntimeError("FCC acceptance did not match the stream of published sensor measurements")
    print(measurements.group())
    envelope = re.search(r"FEP processed (\d+) distinct state publications\.", text)
    if not envelope or not MINIMUM_CYCLES <= int(envelope[1]) <= states:
        raise RuntimeError("Envelope protection did not track fresh publications independently")
    print(envelope.group())
    rate = re.search(r"FCC accepted (\d+) fresh sensor measurements in the final second\.", text)
    if not rate or int(rate[1]) < 50:
        raise RuntimeError("Fresh sensor delivery to the FCC fell below 50 Hz in the final second")
    print(rate.group())
    vote = re.search(r"SPS accepted the AoA vote with 2 valid probes and 2 contributing buses\.", text)
    if not vote:
        raise RuntimeError("The two simulated AoA probes did not produce a valid SPS vote")
    print(vote.group())
    if min(cycles, states, outputs) < MINIMUM_CYCLES or accepted < 40:
        raise RuntimeError("Application control or guidance stopped processing new samples")
    commands = re.search(r"FCC received (\d+) director commands and rejected (\d+) frames\.", text)
    if not commands or int(commands[1]) < 40 or int(commands[2]) != 0:
        raise RuntimeError("The FCC did not receive a valid stream of director commands")
    print(commands.group())
    cockpit = re.search(
        r"FCC transmitted (\d+) cockpit updates in ([\d.]+) seconds with (\d+) failures\.", text
    )
    if not cockpit or float(cockpit[2]) <= 0 or int(cockpit[3]) != 0:
        raise RuntimeError("Cockpit status transmission did not complete successfully")
    print(cockpit.group())
    if int(cockpit[1]) < 10 * float(cockpit[2]):
        raise RuntimeError("Cockpit status delivery fell below 10 Hz")
    # The simulation starts in manual flight without a pilot input producer.
    caution = "VISUAL WARNING: MANUAL INPUT DEGRADED (Color: amber,"
    if text.count(caution) != 1:
        raise RuntimeError("Expected one amber caution for unavailable manual controls")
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
                diagnostic = re.compile(
                    r"\[(?:ERROR|CRITICAL)\]|\blate\b.{0,40}\bcycle\b|"
                    r"Validation rejected|Frozen value detected|Primary sensor failure detected|"
                    r"\bcycle\b.{0,40}\blate\b|\bcontrol\b.{0,40}\bunavailable\b|"
                    r"\bunavailable\b.{0,40}\bcontrol\b|Simulation recorded|"
                    r"FCC (?:accepted|received|transmitted|recorded)|budget overruns|"
                    r"SPS .*?the AoA vote|MANUAL INPUT DEGRADED|failed|violation",
                    re.IGNORECASE,
                )
                faults = [line for line in lines[:-15] if diagnostic.search(line)]
                print("\n".join(faults[:20] + faults[20:][-5:] + lines[-15:]), file=sys.stderr)
            raise
