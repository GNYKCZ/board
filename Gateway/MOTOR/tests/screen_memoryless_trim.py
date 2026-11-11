"""Offline candidate screening only; never changes firmware or generated shares."""
import json
import sys
from pathlib import Path
import numpy as np

BOARD = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(BOARD/'tests'), str(BOARD/'Gateway/MOTOR/tests')]
from ip570_fixed_delay import build_fixed_delay, with_effective_motor
from analyze_adc_tuning import simulate
from export_ip570_state3 import project


def main(*, consistent=False, damping=False):
    folder = 'consistent-actuator-screen' if consistent else 'memoryless-screen'
    if damping:
        folder = 'damping-actuator-screen'
    out = BOARD/'Gateway/MOTOR/tests/Build/ip570-drive'/folder
    out.mkdir(parents=True, exist_ok=True)
    factory = json.loads((BOARD/'tests/ip570_voltage_model.json').read_bytes())
    ref = json.loads((BOARD/'Gateway/TEST/three_session_ip570_drive.json').read_bytes())
    plant = with_effective_motor(factory, ref['effective_velocity_damping_per_s'], ref['effective_drive_accel_per_v'])
    calibration = json.loads((BOARD/'Gateway/MOTOR/tests/Build/ip570-drive/capture-calibration.json').read_bytes())
    fitted = np.array(list(calibration['fitted'].values()))
    history=[]
    for run, variant in [('163116',''),('170706',''),('183424','qx38000'),('192713',''),('195257','s0'),('200130','vendor_aug'),('212421','')]:
        profile=project(**({variant: True} if variant else {}))
        packet=(BOARD/f'Gateway/MOTOR/runs/20261109-{run}/g.packet').read_bytes()
        history.append(dict(run=run,variant=variant or 'baseline',q=profile['lqr_q_diagonal'],r=profile['lqr_r'],s=profile.get('voltage_change_weight',0),observer=profile['observer_decay_per_second'],manifest=profile['manifest_sha256'],manifest_present=bytes.fromhex(profile['manifest_sha256']) in packet))
    cases=[]
    for br in (0.,2.6,3.1):
        for x,a,bias in [(.06155,0.,0.),(-.06155,0.,0.),(0.,.6,0.),(.0474,0.,.3)]:
            cases.append((f'x{x}/a{a}/bias{bias}/break{br}',x,a,0.,12.,1.,(.55 if consistent else 0.),bias,1.,0.,br,0.))
    specs=[]
    for qx,s in [(22000,6),(22000,12),(12000,6),(12000,12)]:
        specs.append(dict(qx=qx,s=s,lift=0.,width=1.,gate_mm=0.))
        for lift in ((1.,2.,3.,3.5) if consistent else (1.,2.,3.)):
            for width in (.5,1.5):
                for gate in ((0.,) if consistent else (0.,10.)):
                    specs.append(dict(qx=qx,s=s,lift=lift,width=width,gate_mm=gate))
    if damping:
        specs=[dict(qx=qx,qv=qv,qomega=qw,s=6,lift=3.,width=.5,gate_mm=0.)
               for qx in (12000,22000,38000)
               for qv in (1000,10000,50000)
               for qw in (100,1000,5000)]
    designs=[build_fixed_delay(plant,lqr_q=(p['qx'],p.get('qv',0),800,p.get('qomega',0),0),lqr_r=3,voltage_change_weight=p['s'],observer_decay=(48,60)) for p in specs]
    n=len(cases)
    lift=np.repeat([p['lift'] for p in specs],n)
    width=np.repeat([p['width'] for p in specs],n)
    gates=np.repeat([p['gate_mm'] for p in specs],n)
    def mapping(u,yq):
        position=np.abs(yq[:,0])/65.536
        factor=np.where(gates==0,1.,np.clip((position-2.5)/np.maximum(gates,1.),0.,1.))
        return u+lift*np.tanh(u/width)*factor
    def effective(applied):
        lo=applied-lift; hi=applied+lift
        for _ in range(24):
            mid=(lo+hi)*.5
            residual=mid+lift*np.tanh(mid/width)-applied
            lo=np.where(residual<0,mid,lo); hi=np.where(residual>=0,mid,hi)
        return (lo+hi)*.5
    report=dict(consistent_actuator=consistent, cases=cases, seconds=40,
                sample_period_ms=20, nominal_apply_delay_ms=10,
                scope='Screen only. Fixed-point recurrence; correction uses physical terminal voltage by default and equivalent drive with consistent_actuator. No new state. Cart stiction model omits pivot friction; no hardware guarantee.',
                history=history,specs=specs,models={})
    for model,coeff in [('nominal',None),('fitted',fitted)]:
        _,trace=simulate(designs,plant,nonlinear=True,seconds=40,cases=cases,capture_model=coeff,adc15=True,supplement=mapping,correction_input=effective if consistent else None)
        series=np.asarray(trace).reshape(-1,len(specs),n,6)
        results=[]
        for i,p in enumerate(specs):
            z=series[:,i]; x=z[:,:,1]*1000; a=np.rad2deg(z[:,:,3]); t=z[:,0,0]
            entries=[]
            for j,c in enumerate(cases):
                ok=(abs(x[:,j])<=10)&(abs(a[:,j])<=.5)
                suffix=np.logical_and.accumulate(ok[::-1])[::-1]
                indices=np.flatnonzero(suffix)
                settled=float(t[indices[0]]) if len(indices) and t[-1]-t[indices[0]]>=5 else None
                entries.append(dict(name=c[0],p95_mm=float(np.quantile(abs(x[-100:,j]),.95)),pp_mm=float(np.ptp(x[-100:,j])),peak_angle_deg=float(abs(a[:,j]).max()),peak_position_mm=float(abs(x[:,j]).max()),settle_s=settled))
            results.append(entries)
        report['models'][model]=results
        (out/'screen.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        ranked=sorted(range(len(specs)),key=lambda i:(sum(c['peak_angle_deg']>10 or c['peak_position_mm']>200 for c in results[i]),max(c['p95_mm'] for c in results[i])))
        print(model,[(i,specs[i],round(max(c['p95_mm'] for c in results[i]),2),sum(c['settle_s'] is not None for c in results[i])) for i in ranked[:5]],flush=True)
    print(out/'screen.json')


if __name__=='__main__':
    main()
