"""Run the firmware's night lifecycle and recording code across simulated cold boots."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile

here = Path(__file__).resolve().parent
repo = here.parents[1]
src = repo / "src"
json_headers = repo / ".pio/libdeps/esp32/ArduinoJson/src"
units = ["actuators", "storage", "pid", "custom_profile", "thermal_alarm", "temp_history",
         "scheduler", "temp_safety", "temperature", "ff_scan", "recording", "history_stream", "sleep_session"]
with tempfile.TemporaryDirectory(prefix="sleep-test-") as tmp:
    root = Path(tmp)
    # Compile the actual HTTP handlers against a request that records the response code.
    web = (src / "web_server.cpp").read_text()
    handlers = []
    for name in ("number_in", "minutes_valid", "handleSetSettings", "handleSetAlarm", "handleShiftAlarm", "handleSetProfile"):
        pattern = rf"^static (?:void|bool) {name}\([^;{{]*\) \{{.*?^\}}"
        definition, = re.findall(pattern, web, re.M | re.S)
        handlers.append(definition)
    (root / "settings_handlers.inc").write_text("\n".join(handlers))
    exe = root / "check"
    subprocess.run(["g++", "-std=c++17", "-g", "-Wall", "-pthread",
                    "-I", root, "-I", here / "stubs", "-I", json_headers, "-I", src,
                    *(src / (unit + ".cpp") for unit in units),
                    here / "session_regression.cpp", "-o", exe], check=True)

    def run(case, *steps):
        base = root / case
        for directory in ("flash", "nvs"):
            (base / directory).mkdir(parents=True, exist_ok=True)
        for step in steps:
            subprocess.run([exe, step], cwd=base, env={**os.environ, "TZ": "UTC"}, check=True)

    for case in ("inhibit", "alarm", "dst", "probes", "bounds", "stopretry", "rotation", "profilecheck",
                 "snapshots", "legacy_partition", "weekly", "api", "scan", "pid", "ring", "backup"):
        run(case, case)
    run("postwake", "poststart", "postresume")
    run("alarmshift", "alarmshift", "alarmshiftresume")
    run("interruption", "startfail", "startfailboot")
    run("clockfix", "clockfix", "clockresume")
    run("night", "start")
    for step in ("expired", "afterwake", "backward", "early"):
        shutil.copytree(root / "night", root / step)
        run(step, step)
    run("night", "inbed")
    shutil.copytree(root / "night", root / "torn")
    with (root / "torn/flash/session_0.part").open("ab") as interrupted:
        interrupted.write(b"\x01\x02")
    run("torn", "torn", "torn_again")
    run("night", "resume", "off")
    run("switch", "switch", "shiftresume")
    run("migration", "migration")
    run("unverified", "offline", "cannotresume")
    for step in ("steady", "storage", "legacy", "overnight"):
        run(step, step)

    # Exercise the firmware journal across separate processes, with real file I/O.
    import struct
    log_exe = root / "log-check"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-pthread", "-I", here / "stubs",
                    "-I", json_headers, "-I", src, src / "sys_log.cpp",
                    here / "log_regression.cpp", "-lz", "-o", log_exe], check=True)
    flash = root / "flash"
    flash.mkdir()
    header = struct.pack("<III", 0x504c4f47, 2, 2)
    row = struct.Struct("<HIB80s")
    (flash / "sys_log.bin").write_bytes(header + row.pack(8, 5000, 1, b"prior warning")
                                         + row.pack(9, 3000, 2, b"prior error"))
    subprocess.run([log_exe, "first"], cwd=root, check=True)
    with (flash / "events.bin").open("ab") as interrupted:
        interrupted.write(b"torn")
    subprocess.run([log_exe, "second"], cwd=root, check=True)
    data = bytearray((flash / "events.bin").read_bytes())
    assert len(data) == 50 * 104
    data[30] ^= 0xff
    (flash / "events.bin").write_bytes(data)
    for scenario in ("unmounted", "damaged"):
        subprocess.run([log_exe, scenario], cwd=root, check=True)
    print("Persistent log cold boots, interrupted writes, concurrent writers and pagination passed")
