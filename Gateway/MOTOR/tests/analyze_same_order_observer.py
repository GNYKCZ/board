"""Audit stationary observer bias and screen same-order derivative filters."""
import json
import sys
from pathlib import Path
import numpy as np
from scipy.linalg import expm

BOARD=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(BOARD/'tests'),str(BOARD/'Gateway/MOTOR'),str(BOARD/'Gateway/MOTOR/tests')]
from ip570_fixed_delay import build_fixed_delay,with_effective_motor
from export_ip570_state3 import project
from plot_full_trace import load_trace


def main():
    ref=json.loads((BOARD/'Gateway/TEST/three_session_ip570_drive.json').read_bytes())
    plant=with_effective_motor(json.loads((BOARD/'tests/ip570_voltage_model.json').read_bytes()),ref['effective_velocity_damping_per_s'],ref['effective_drive_accel_per_v'])
    mat=np.array(project()['matrix_q16'])/65536
    j=np.array(ref['observer_j_q16'])/65536
    static=[]; replay=[]
    for run,start,end in [('170706',500,2500),('192713',3596,4096),('212421',3596,4096)]:
        rows=np.array(load_trace(BOARD/f'Gateway/MOTOR/runs/20261109-{run}/g-console.txt',4096))
        y=rows[start:end,1:3].mean(axis=0)/65536; voltage=rows[start:end,3].mean()/1000
        state=np.linalg.solve(np.eye(2)-mat[:2,:2],mat[:2,2]*voltage+mat[:2,3:]@y)
        velocity=state+j@y
        static.append(dict(run=run,position_mm=float(y[0]*1000),position_pp_mm=float(np.ptp(rows[start:end,1])*1000/65536),voltage_v=voltage,inferred_equilibrium_velocity_mm_s=float(velocity[0]*1000),inferred_equilibrium_omega_deg_s=float(np.rad2deg(velocity[1]))))
        state=np.zeros(3); velocities=[]; requests=[]
        h=np.array(project()['drive_correction_q30'])/2**30
        for row in rows[start:end]:
            measured=row[1:3]/65536; applied=row[3]/1000
            velocities.append(state[:2]+j@measured)
            raw=mat@np.r_[state,measured]; requests.append(raw[3])
            state=raw[:3]+h*(applied-raw[3]);state[2]=applied
        speeds=np.array(velocities)[200:]
        replay.append(dict(run=run,scope='Float offline replay, first 200 rows discarded; CSV voltage resolution 1 mV, not firmware state reconstruction',mean_velocity_mm_s=float(speeds[:,0].mean()*1000),mean_omega_deg_s=float(np.rad2deg(speeds[:,1].mean())),mean_request_v=float(np.mean(requests[200:])),mean_applied_v=float(rows[start+200:end,3].mean()/1000)))
    ac,bc,ap,bp,cp=(np.array(plant['matrices'][k]) for k in ('Ac','Bc','Ap','Bp','Cp'))
    bn=expm(np.block([[ac,bc],[np.zeros((1,5))]])*.01)[:4,4:]; bo=bp-bn
    candidates=[]
    for qx in (22000,100000,500000,2000000):
        for qv in (1000,10000):
            d=build_fixed_delay(plant,lqr_q=(qx,qv,800,100,0),lqr_r=3,voltage_change_weight=6,observer_decay=(48,60))
            old=np.array(d['matrix_q16'])/65536; J=np.array(d['observer_j_q16'])/65536
            kv=-old[4,:2]; kr=-old[4,2]; ky=-old[4,4:]-kv@J
            for wx in (15,30,60):
                for wa in (15,30,60):
                    a=np.exp(-.02*np.array([wx,wa])); beta=(1-a)/.02
                    request=np.r_[kv*beta,-kr,0,-ky-kv*beta]
                    m=np.zeros((5,6)); m[0,0]=a[0];m[0,4]=1-a[0];m[1,1]=a[1];m[1,5]=1-a[1];m[2]=m[4]=request
                    mq=np.rint(m*65536).astype(int);m=mq/65536
                    assert np.array_equal(mq[2],mq[4])
                    assert mq[0,0]+mq[0,4]==65536 and mq[1,1]+mq[1,5]==65536
                    oldv=np.array([[0.,0.,1.,0.]])
                    transition=np.block([[ap+bn@m[4:,4:]@cp,bn@m[4:,:4]+bo@oldv],[m[:4,4:]@cp,m[:4,:4]]])
                    radius=float(max(abs(np.linalg.eigvals(transition))))
                    # At constant measurement the derivative filters have
                    # zero output. This is a small-signal static stiffness.
                    stiffness=float(ky[0]/(1+kr))
                    entry=dict(qx=qx,qv=qv,wx=wx,wa=wa,nominal_radius=radius,static_abs_v_per_m=abs(stiffness),park_at_2p6v_mm=2600/abs(stiffness),matrix_q16=mq.tolist(),drive_correction_q30=[0,0,1073741824,0])
                    candidates.append(entry)
    out=BOARD/'Gateway/MOTOR/tests/Build/ip570-drive/same-order-observer'
    out.mkdir(parents=True,exist_ok=True)
    stable=[x for x in candidates if x['nominal_radius']<1]
    report=dict(scope='Equilibrium inference from public mean measurements, not a direct firmware state dump. Filter candidate is nominal linear screen only, not robust or nonlinear validation.',static_inference=static,screened=len(candidates),stable_count=len(stable),candidates=candidates)
    (out/'analysis.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    (out/'replay.json').write_text(json.dumps(replay,indent=2),encoding='utf-8')
    print(json.dumps(static,indent=2));print('stable',len(stable),'of',len(candidates))
    print('best static among stable', [{k:v for k,v in c.items() if k not in ('matrix_q16','drive_correction_q30')} for c in sorted(stable,key=lambda x:x['park_at_2p6v_mm'])[:3]])


if __name__=='__main__':main()
