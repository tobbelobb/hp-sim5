"""D1 cause test, D2 recoverability test. Uses the researchers' fixture for the firmware process only."""
import sys,glob,tempfile,re
sys.dont_write_bytecode=True
sys.path.insert(0,glob.glob("/home/torbjorn/repos/hp-sim5/research/output/program-2026-12-22-which-new-reproducible-cases-exist-where-hp-sim5-behaves-incorre-87f8ba77/*fc2cef9c/repro")[0])
from pathlib import Path
from _rrf import Firmware,anchors,autocal,recording,cli
import autocal.autocal as M
from autocal import _autocal_common as C
def wrong(label):
    fw=Firmware("config_hp5.g")
    try:
        with tempfile.TemporaryDirectory(dir="/tmp") as d:
            b=anchors(fw.send("M669")); code,con=autocal("hangprinter_5",recording(d),fw.url); a=anchors(fw.send("M669"))
            log=next(Path(d).glob("*.full_auto.log")).read_text()
        f=(fw.dir/"sys/config-override.g").is_file()
        print(f"D1 {label}: exit {code}, D {b['D']} -> {a['D']}, override written {f}")
        print("   console:",[l for l in con.splitlines() if re.search('machine|M669|original|match',l)][:4])
        if f:
            fw.restart(); r=anchors(fw.send("M669")); print("   after a restart with the shipped config: D",r['D'],"(stock again:",r==b,")")
    finally: fw.close()
wrong("as shipped")
orig=M._require_machine_type
M._require_machine_type=lambda data,*,expected=None,context="",mismatch="error": orig(data,expected=expected,context=context,mismatch="error")
try: wrong("mismatch='error' at line 310")
except Exception as e: print("D1 mismatch='error':",type(e).__name__,e)
M._require_machine_type=lambda data,*,expected=None,**k: C._normalize_machine_type(expected)
wrong("requested type kept, so guard at 584 sees both")
M._require_machine_type=orig
for cfg in ["config_hp3.g"]:
    fw=Firmware(cfg)
    try:
        stock=anchors(fw.send("M669"))
        with tempfile.TemporaryDirectory(dir="/tmp") as d:
            code,con=autocal("hangprinter_3",recording(d),fw.url); logs="".join(p.read_text() for p in Path(d).glob("*log*") if p.is_file())
        good=anchors(fw.send("M669")); fw.restart(); r=anchors(fw.send("M669")); rep=fw.send("M501"); back=anchors(fw.send("M669"))
        print(f"D2 {cfg}: exit {code}; stock A {stock['A']}, calibrated {good['A']}, after restart {r['A']}, then M501 -> {back['A']} (all calibrated anchors back: {back==good}), M501 reply {rep!r}")
        print("   'M501' on console:", 'M501' in con, " in dataset logs:", 'M501' in logs); print("   console tail:", con.splitlines()[-5:])
        print("   override file keeps:", [l for l in (fw.dir/'sys/config-override.g').read_text().splitlines() if 'M669' in l or 'M666' in l][:4])
    finally: fw.close()
