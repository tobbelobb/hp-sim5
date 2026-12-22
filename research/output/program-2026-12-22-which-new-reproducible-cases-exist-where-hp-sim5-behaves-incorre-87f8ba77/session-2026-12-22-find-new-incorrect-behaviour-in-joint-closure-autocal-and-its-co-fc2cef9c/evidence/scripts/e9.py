import sys; sys.path.insert(0,'/tmp/ac-hunt'); sys.path.insert(0,'.')
from e4 import *
import json,io,contextlib,tempfile,traceback
from autocal import autocal as cli
raw=json.load(open(R+'benchmark_923c2baa_hangprinter_3.json')); tr=truth('hangprinter_3')
def P(d,i=1,j=2): return d['sweeps'][i]['data_points'][j]
def allp(f):
    def g(d):
        for s in d['sweeps']:
            for p in s['data_points']: f(s,p)
    return g
def C(k,v): 
    def g(d):
        if v is None: d['config'].pop(k,None)
        else: d['config'][k]=v
    return g
def M(k,v):
    def g(d):
        m=d['config']['m666_before_data_collection']
        if v is None: m.pop(k,None)
        else: m[k]=v
    return g
def swap(d):
    for s in d['sweeps'][:1]:
        s['drive_anchor'],s['sensor_anchor']=s['sensor_anchor'],s['drive_anchor']
ops={
 'base':lambda d:None,'no mm_per_degree':C('mm_per_degree',None),'mm_per_degree x2':C('mm_per_degree',[2*x for x in raw['config']['mm_per_degree']]),
 'mm_per_degree neg':C('mm_per_degree',[-x for x in raw['config']['mm_per_degree']]),'mm_per_degree len3':C('mm_per_degree',raw['config']['mm_per_degree'][:3]),
 'no fixed_error':allp(lambda s,p:(p.pop('fixed_error_angles_deg',None),p.pop('fixed_error_angles_mu_deg',None))),
 'R x1.1':M('R',[33]*4),'U x2':M('U',[2]*4),'N1':M('N',[1]*4),'no U':M('U',None),'no N':M('N',None),'no W':M('W',None),'no Y':M('Y',None),'S str':M('S','20000'),'W str':M('W','abc'),
 'U len3':M('U',[1,1,1]),'Y len3':M('Y',[1,1,1]),'X null':M('X',None),'J0':M('J',[0]*4),
 'l_sensor null':lambda d:P(d).update(l_sensor=None,l_sensor_mu=None),'l_sensor missing':lambda d:(P(d).pop('l_sensor'),P(d).pop('l_sensor_mu',None)),
 'l_sensor str':lambda d:P(d).update(l_sensor='1.5',l_sensor_mu='1.5'),'force null':lambda d:P(d).update(sensor_force_n=None),'force neg':allp(lambda s,p:p.update(sensor_force_n=-p['sensor_force_n'])),'force 0':allp(lambda s,p:p.update(sensor_force_n=0)),
 'force x1000':allp(lambda s,p:p.update(sensor_force_n=1000*p['sensor_force_n'])),
 'raw len3':lambda d:P(d).update(raw_angles_deg=P(d)['raw_angles_deg'][:3]),
 'one sweep swapped':swap,'anchor idx 7':lambda d:d['sweeps'][0].update(sensor_anchor=7),'anchor idx -1':lambda d:d['sweeps'][0].update(sensor_anchor=-1),
 'drive==sensor':lambda d:d['sweeps'][0].update(sensor_anchor=d['sweeps'][0]['drive_anchor']),
 'fixed len1':lambda d:d['sweeps'][0].update(fixed_lengths=d['sweeps'][0]['fixed_lengths'][:1]),
 'empty sweep':lambda d:d['sweeps'][0].update(data_points=[]),'no sweeps':lambda d:d.update(sweeps=[]),
 'empty all':lambda d:[s.update(data_points=[]) for s in d['sweeps']],
 'dims 2':lambda d:d.update(dimensions=2),'force_mid null':lambda d:d['config']['force_tuning'].update(force_mid_n=None),
 'force_mid x10':lambda d:d['config']['force_tuning'].update(force_mid_n=10*d['config']['force_tuning']['force_mid_n']),
 'units inch':C('lengths_unit','inch'),'angles rad':C('angles_unit','rad'),
}
for k,o in ops.items():
    d=copy.deepcopy(raw); 
    with tempfile.TemporaryDirectory(dir='/tmp/ac-hunt') as t:
        out=io.StringIO(); 
        try:
            o(d); p=Path(t)/'d.json'; p.write_text(json.dumps(d))
            with contextlib.redirect_stdout(out),contextlib.redirect_stderr(out): rc=cli.main(['--machine-type','hp3','--dataset',str(p),'--research-replay'])
            m=''
            if rc==0:
                ev=[json.loads(l) for l in (Path(t)/'d.full_auto_log.jsonl').read_text().splitlines()]
                a=[e for e in ev if e.get('anchors')][0]; m='err %.2f ext %.2f'%(np.abs(np.array(a['anchors'])-tr).max(),a['checks']['effective_extension_scale'])
            else: m=out.getvalue().strip().splitlines()[-1][:170]
        except SystemExit as e: rc=f'exit{e.code}'; m=out.getvalue().strip().splitlines()[-1][:170]
        except Exception as e: rc='CRASH'; m=type(e).__name__+' '+str(e)[:100]+' @'+traceback.extract_tb(e.__traceback__)[-1].name
    print(f'{k:20s} {rc} {m}',flush=True)
