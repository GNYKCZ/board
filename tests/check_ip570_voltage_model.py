"""Independent floating/fixed closed-loop comparison for the frozen IP570 model."""
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np
from scipy.linalg import expm

from m127_reference import bounded_masks, centered, controller_digest

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'tests/Build/ip570-voltage'
SCALE=1<<16


def encode(x):
    return np.floor(x*SCALE+.5).astype(np.int64)


def main():
    model_raw=(ROOT/'tests/ip570_voltage_model.json').read_bytes()
    model=json.loads(model_raw)
    session=json.loads((ROOT/'Gateway/TEST/three_session_ip570.json').read_text())
    kat=json.loads((ROOT/'tests/ip570_m127_long_kat.json').read_text())
    assert sha256(model_raw).hexdigest()==session['plant_model_sha256']==kat['plant_model_sha256']
    q=np.array(model['matrix_q16'],dtype=np.int64)
    assert controller_digest(q.ravel(),kat['initial_state_q16'],period_us=20000).hex()==session['controller_sha256']
    assert all(rounds==expected for rounds,expected in zip(kat['rounds'],session['expected_rounds'],strict=True))
    assert max(abs(centered(int(r['output_be_hex'],16))) for r in kat['rounds']) < session['output_limit_q32']

    mat={name:np.array(value) for name,value in model['matrices'].items()}
    ap,bp,cp,a,b,c,d=(mat[n] for n in ('Ap','Bp','Cp','A','B','C','D'))
    aug=np.zeros((5,5)); aug[:4,:4],aug[:4,4:]=mat['Ac'],mat['Bc']
    key=bytes.fromhex(session['mask_key'])
    trace=[]
    cases=[]
    for delay in (0,8,12):
        new=expm(aug*((20-delay)/1000.))[:4,4:]
        old=bp-new
        x=np.array([0.,0.,math.radians(1),0.])
        x_float, estimate_float, estimate=x.copy(),x.copy(),encode(x)
        last=last_float=0.
        case=[]
        for step in range(400):
            y=cp@x
            y_float=cp@x_float
            raw=q@np.r_[estimate,encode(y)]
            u=float(raw[4])/SCALE**2
            u_float=(c@estimate_float+d@y_float).item()
            assert abs(u)<6 and abs(u_float)<6
            assert all(abs(int(v))<1<<60 for v in raw)
            row=dict(delay_ms=delay,step=step,time_ms=step*20,position_m=float(x[0]),
                     angle_deg=math.degrees(x[2]),voltage_v=u,voltage_q32=int(raw[4]),float_voltage_v=u_float)
            case.append(row)
            x=ap@x+new[:,0]*u+old[:,0]*last
            x_float=ap@x_float+new[:,0]*u_float+old[:,0]*last_float
            noise=np.array([rp for _,rp in bounded_masks(key,session['first_step']+step)])
            estimate=(raw[:4]+noise+SCALE//2)//SCALE
            estimate_float=a@estimate_float+b@y_float
            last,last_float=u,u_float
        angle=max(abs(r['angle_deg']) for r in case[-50:])
        position=max(abs(r['position_m']) for r in case[-50:])
        assert angle<.2 and position<.005
        cases.append(dict(delay_ms=delay,first_voltages_v=[r['voltage_v'] for r in case[:5]],
                          peak_abs_voltage_v=max(abs(r['voltage_v']) for r in case),
                          peak_abs_position_mm=1000*max(abs(r['position_m']) for r in case),
                          tail_abs_angle_deg=angle,tail_abs_position_mm=1000*position,
                          max_fixed_float_voltage_difference_v=max(abs(r['voltage_v']-r['float_voltage_v']) for r in case)))
        trace.extend(case)
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'closed-loop.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=trace[0].keys()); writer.writeheader(); writer.writerows(trace)
    summary=dict(passed=True,plant_model_sha256=session['plant_model_sha256'],
        controller_sha256=session['controller_sha256'],cases=cases,
        scope='Nominal linear plant, 1 degree near-stationary seeded capture, Q16 measurement/state and Q32 voltage, no hardware or saturation')
    (OUT/'closed-loop.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
