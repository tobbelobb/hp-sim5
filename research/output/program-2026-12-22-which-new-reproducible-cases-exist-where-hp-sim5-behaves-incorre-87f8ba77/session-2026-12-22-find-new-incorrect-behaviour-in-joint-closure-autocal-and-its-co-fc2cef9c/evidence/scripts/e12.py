import sys,os; sys.path.insert(0,"/home/torbjorn/repos/hp-sim5/research/output/program-2026-12-22-which-new-reproducible-cases-exist-where-hp-sim5-behaves-incorre-87f8ba77/session-2026-12-22-find-new-incorrect-behaviour-in-joint-closure-autocal-and-its-co-fc2cef9c/repro")
from _rrf import *
from autocal.firmware_apply import apply_calibration
def show(fw,t):
    print(t); 
    for c in('M669','M666','M666.1'): print('  ',c,fw.send(c).split('---MOTION')[0][:700].replace('\n',' | '))
for cfg in ('config_hp3.g','config_hp5_pulley_reduced.g','config_slideprinter.g'):
    n={'config_hp3.g':4,'config_hp5_pulley_reduced.g':5,'config_slideprinter.g':3}[cfg]
    fw=Firmware(cfg,'M501'); print('#####',cfg); show(fw,'initial')
    a=[f'{l}{x}' for l,x in zip('ABCDI',['1.23:-1950.55:-281.17','1640.05:950.11:-277.77','-1640.05:950.11:-277.77','3.33:4.44:1911.11','0.00:0.00:2020.02'])][:n]
    cmds=['M669 '+' '.join(a),'M666 S25000.0 V1 F1','M666.1 C'+':'.join(['0.012345']*n)]
    r={}
    try: apply_calibration(fw.send,cmds,r); print('applied',r['saved_parameters_permanent'])
    except Exception as e: print('ERR',e,getattr(e,'__notes__',''),r.get('configuration_restored'))
    show(fw,'after'); fw.restart(); show(fw,'restart'); fw.close()
# failed save
fw=Firmware('config_hp3.g','M501'); os.chmod(fw.dir/'sys',0o500); show(fw,'ro initial'); r={}
try: apply_calibration(fw.send,['M669 A1.23:-1950.55:-281.17 B1640.05:950.11:-277.77 C-1640.05:950.11:-277.77 D0.00:0.00:1911.11','M666 S25000.0 V1 F1'],r); print('applied?!',r)
except Exception as e: print('ERR',str(e)[:200],getattr(e,'__notes__',''),r.get('configuration_restored'))
show(fw,'ro after'); os.chmod(fw.dir/'sys',0o700); fw.close()
