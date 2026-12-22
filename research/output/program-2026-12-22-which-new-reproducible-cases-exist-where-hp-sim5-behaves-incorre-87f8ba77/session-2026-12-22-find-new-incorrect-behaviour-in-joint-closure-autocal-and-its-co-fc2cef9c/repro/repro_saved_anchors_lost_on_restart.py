"""Autocal reports success after M500, but with the shipped configs the calibration is gone after a firmware restart."""
import tempfile
from _rrf import Firmware, anchors, autocal, recording
from autocal.firmware_apply import apply_calibration

def trial(extra):
    fw = Firmware("config_hp3.g", extra)
    try:
        stock = anchors(fw.send("M669"))
        with tempfile.TemporaryDirectory(dir="/tmp") as d: code, console = autocal("hangprinter_3", recording(d), fw.url)
        applied, reply = anchors(fw.send("M669")), fw.send("M500")
        report = {}  # The same production call, repeated to read the report that headless runs put in manifest.json
        apply_calibration(fw.send, ["M669 " + " ".join(f"{k}{x}:{y}:{z}" for k, (x, y, z) in applied.items())], report)
        fw.restart()
        loaded = anchors(fw.send("M669"))
    finally: fw.close()
    lost = max(abs(a - b) for k in applied for a, b in zip(applied[k], loaded[k]))
    print(f"  autocal exit {code}, saved_parameters_permanent={report['saved_parameters_permanent']}, M500 reply {reply!r}, console mentions M501: {'M501' in console}")
    print(f"  stock {stock['A']}  calibrated {applied['A']}  after restart {loaded['A']}  largest coordinate loss {lost:.2f} mm")
    return code == 0 and lost <= .05

print("control: shipped HP3 config plus a final M501 line")
control = trial("M501")
print("  PASS" if control else "  FAIL")
print("shipped HP3 config")
ok = trial("")
print("  expected: calibrated anchors survive a restart (tolerance 0.05 mm):", "PASS" if ok else "FAIL")
raise SystemExit(0 if ok and control else 1)
