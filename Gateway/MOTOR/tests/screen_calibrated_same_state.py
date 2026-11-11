"""Same-state sensitivity screen separating hanging pulse fit and upright holds."""
import json
import sys
from hashlib import sha256
from pathlib import Path
import numpy as np

BOARD = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(BOARD/'tests'), str(BOARD/'Gateway/MOTOR/tests')]
from ip570_fixed_delay import build_fixed_delay, with_effective_motor
from analyze_adc_tuning import simulate


def main(*, dither=False):
    pulse_path=BOARD.parent/'board/Gateway/MOTOR/runs/motor-pulse-calibration/motor-calibration-analysis.json'
    upright_path=BOARD/'Gateway/MOTOR/tests/Build/ip570-drive/capture-calibration.json'
    pulse=json.loads(pulse_path.read_bytes()); upright=json.loads(upright_path.read_bytes())
    mc=pulse['powered_fit']['short_fit_parameters']
    gain=(mc['drive_positive_m_s2_per_v']+mc['drive_negative_m_s2_per_v'])/2
    plant=with_effective_motor(json.loads((BOARD/'tests/ip570_voltage_model.json').read_bytes()),mc['damping_s_inv'],gain)
    fit=np.array([upright['fitted'][key] for key in ('drive_accel_per_v','velocity_decay_per_s','angle_to_cart_accel','sliding_accel','gravity_rate_per_s2','angular_decay_per_s','cart_accel_to_angular')])
    specs=[dict(q=q,mapping=m,width=w) for q in [(22000,0,800,0,0),(22000,1000,800,100,0),(12000,1000,800,100,0)]
           for m,w in [('none',.5),('kinetic',.1),('kinetic',.5),('old_3v',.5)]]
    if dither:
        specs=[dict(q=q,mapping='dither',width=.5,amplitude=amp,period=period)
               for q in [(22000,0,800,0,0),(22000,1000,800,100,0),(12000,1000,800,100,0)]
               for amp,period in [(0.,4)]+[(a,p) for a in (1.4,2.2,2.8,3.4) for p in (10,6,4)]]
    designs=[build_fixed_delay(plant,lqr_q=p['q'],lqr_r=3,voltage_change_weight=6,observer_decay=(48,60)) for p in specs]
    # These are sensitivity envelopes, NOT measurements of breakaway voltage.
    envelopes=[('hanging_reference_only',1.4,1.4),('upright_hold_sensitivity',2.6,2.479),('upright_stress',3.1,3.1)]
    cases=[]; negative=[]
    for label,pos,neg in envelopes:
        for x,a in [(.06155,0.),(-.06155,0.),(0.,.6)]:
            cases.append((f'{label}/x{x}/a{a}',x,a,0.,12.,1.,0.,0.,1.,0.,pos,0.))
            negative.append(neg)
    n=len(cases)
    mode=np.repeat([p['mapping'] for p in specs],n)
    width=np.repeat([p['width'] for p in specs],n)
    def forward(u):
        kinetic=np.where(u>=0,mc['kinetic_voltage_offset_positive_v'],mc['kinetic_voltage_offset_negative_v'])
        slope=gain/np.where(u>=0,mc['drive_positive_m_s2_per_v'],mc['drive_negative_m_s2_per_v'])
        return np.where(mode=='none',u,np.where(mode=='old_3v',u+3*np.tanh(u/width),slope*u+kinetic*np.tanh(u/width)))
    def inverse(voltage):
        lo=np.full_like(voltage,-32.); hi=np.full_like(voltage,32.)
        for _ in range(28):
            mid=(lo+hi)*.5; low=forward(mid)<voltage
            lo=np.where(low,mid,lo); hi=np.where(low,hi,mid)
        return (lo+hi)*.5
    out=BOARD/'Gateway/MOTOR/tests/Build/ip570-drive'/('dither-5mm-screen' if dither else 'calibrated-same-state')
    out.mkdir(parents=True,exist_ok=True)
    report=dict(angle_zero_adc=3127,angle_bias_deg=0,period_ms=20,apply_ms=10,seconds=81.92,
                target_position_mm=5 if dither else 10,
                source_hashes={str(p):sha256(p.read_bytes()).hexdigest() for p in (pulse_path,upright_path)},
                motor_fit=mc,breakaway_success=pulse['breakaway_success'],
                scope='Sensitivity only. 1.4 V is a hanging 5/5 pulse result, not an upright threshold. Upright holds are lower-bound evidence on particular windows, not universal static thresholds. No pivot friction model. No hardware validation.',
                envelopes=envelopes,cases=cases,specs=specs,models={})
    for name,coeff in [('pulse_calibrated_nominal',None),('upright_fitted',fit)]:
        tick=0
        amplitudes=np.repeat([p.get('amplitude',0.) for p in specs],n)
        periods=np.repeat([p.get('period',4) for p in specs],n)
        def command(u,y):
            nonlocal tick
            if dither:
                # Firmware would derive this directly from the existing row
                # number; this simulator counter is not a controller state.
                result=u+amplitudes*np.where(tick % periods < periods//2,1.,-1.)
                tick+=1
                return result
            return forward(u)
        _,trace=simulate(designs,plant,nonlinear=True,seconds=81.92,cases=cases,capture_model=coeff,
                         adc15=True,supplement=command,correction_input=None if dither else inverse,
                         motor_calibration=mc if coeff is None else None,negative_breakaway=negative,trace_every=1)
        series=np.asarray(trace).reshape(-1,len(specs),n,6)
        assert len(series)==4096
        result=[]
        for i in range(len(specs)):
            z=series[:,i]; x=z[:,:,1]*1000; a=np.rad2deg(z[:,:,3]); t=z[:,0,0]; entries=[]
            for j,c in enumerate(cases):
                ok=(abs(x[:,j])<=(5 if dither else 10))&(abs(a[:,j])<=.5)
                ix=np.flatnonzero(np.logical_and.accumulate(ok[::-1])[::-1])
                settle=float(t[ix[0]]) if len(ix) and t[-1]-t[ix[0]]>=5 else None
                entries.append(dict(name=c[0],p95_mm=float(np.quantile(abs(x[-500:,j]),.95)),max_abs_tail_mm=float(abs(x[-500:,j]).max()),pp_mm=float(np.ptp(x[-500:,j])),mean_mm=float(x[-500:,j].mean()),peak_angle_deg=float(abs(a[:,j]).max()),peak_position_mm=float(abs(x[:,j]).max()),settle_s=settle))
            result.append(entries)
        report['models'][name]=result
        (out/'screen.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        rank=sorted(range(len(specs)),key=lambda i:max(c['p95_mm'] for c in result[i][3:]))
        print(name,[(i,round(max(c['p95_mm'] for c in result[i][3:]),2),sum(c['settle_s'] is not None for c in result[i][3:])) for i in rank],flush=True)
    print(out/'screen.json')


if __name__=='__main__':
    main()
