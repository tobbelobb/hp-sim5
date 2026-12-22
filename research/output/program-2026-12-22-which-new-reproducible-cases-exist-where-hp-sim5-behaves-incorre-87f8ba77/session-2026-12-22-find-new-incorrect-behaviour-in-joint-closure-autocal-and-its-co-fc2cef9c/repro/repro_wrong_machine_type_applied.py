"""An HP3 recording replayed with --machine-type hangprinter_5 overwrites one of the HP5's low anchors and saves it."""
import tempfile
from _rrf import Firmware, anchors, autocal, recording

def trial(machine, config):
    fw = Firmware(config)
    try:
        with tempfile.TemporaryDirectory(dir="/tmp") as d:
            before = anchors(fw.send("M669"))
            code, console = autocal(machine, recording(d), fw.url)
            log = next(iter(__import__("pathlib").Path(d).glob("*.full_auto.log")), None)
            logged = bool(log and "does not match --machine-type" in log.read_text())
        after = anchors(fw.send("M669"))
        return code, console, logged, before, after, (fw.dir / "sys/config-override.g").is_file()
    finally: fw.close()

code, *_ , saved = trial("hangprinter_3", "config_hp3.g")
control = code == 0 and saved
print(f"control: HP3 recording, --machine-type hangprinter_3, HP3 firmware: exit {code}, saved {saved}: {'PASS' if control else 'FAIL'}")
code, console, logged, before, after, saved = trial("hangprinter_5", "config_hp5.g")
moved = max(sum((a - b)**2 for a, b in zip(before[k], after[k]))**.5 for k in before)
print(f"HP3 recording, --machine-type hangprinter_5, HP5 firmware: exit {code}")
for k in before: print(f"  {k}: {before[k]} -> {after[k]}")
print(f"  M500 file written: {saved}. Mismatch named on console: {'match' in console}. Mismatch in the .log file: {logged}")
ok = code != 0 and moved == 0 and not saved
print(f"expected: refused, 0 mm change. measured: largest anchor change {moved:.0f} mm (tolerance 0): {'PASS' if ok else 'FAIL'}")
raise SystemExit(0 if ok and control else 1)
