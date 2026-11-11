"""Reconstruct retained public-test states; no new device logging or firmware."""
import json
import math
import sys
from pathlib import Path
from statistics import mean

BOARD=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(BOARD/'tests'))
from archive_board_records import decode_dump,parse
from archive_gateway_records import drive_correction,round_signed
from export_ip570_state3 import project
from verify_three_gateway_records import verify_packets


def main():
    profile=project(); q=int(profile['modulus']); j=profile['observer_j_q16']
    kat_raw=(BOARD/'tests/ip570_p25519_drive_kat.json').read_bytes(); kat=json.loads(kat_raw)
    out=BOARD/'Gateway/MOTOR/tests/Build/ip570-drive/same-order-observer'
    out.mkdir(parents=True,exist_ok=True)
    results=[]
    for run in ('192713','212421'):
        folder=BOARD/f'Gateway/MOTOR/runs/20261109-{run}'
        packets=[(folder/f'{name}.packet').read_bytes() for name in ('g','p1','p2')]
        verified,_,timeline=verify_packets(*packets,profile,kat_raw,transport_period_us=20000)
        assert verified['passed']
        peers=[parse(decode_dump(raw),role,kat,kat_raw) for role,raw in enumerate(packets[1:],1)]
        lookups=[{r['step']:r for r in peer['rows']} for peer in peers]
        previous=None; rows=[]
        for row in timeline:
            step=row['step']
            pending=[sum(l[step]['values'][i] for l in lookups)%q for i in range(3)]
            pending=[v if v<=q//2 else v-q for v in pending]
            if previous is not None:
                assert previous[0]+1==step
                state=previous[1]; y=[row['y0_q16'],row['y1_q16']]
                reconstructed=sum(a*b for a,b in zip(profile['matrix_q16'][3],state+y))
                assert reconstructed==row['output_q32']
                velocity=[state[i]+round_signed(sum(a*b for a,b in zip(j[i],y)),16) for i in range(2)]
                rows.append(dict(step=step-profile['first_step']+1,position_mm=y[0]/65.536,
                                 velocity_mm_s=velocity[0]/65.536,omega_deg_s=math.degrees(velocity[1]/65536),
                                 request_v=row['output_q32']/2**32,pre_state_q16=state,measurement_q16=y))
            delta=drive_correction(row['output_q32'],row['applied_pwm'],row['supply_mv'],gain_q30=profile['drive_correction_q30'],pending_r=pending[2])
            previous=(step,[a+b for a,b in zip(pending,delta)])
        result=dict(run=run,scope='23 pre-update states reconstructed from retained P1/P2 public-run shares plus prior exact actuator correction; output dot products match bit-for-bit. Physical velocities are not directly measured.',verified=verified['passed'],rows=rows,
                    mean_velocity_mm_s=mean(r['velocity_mm_s'] for r in rows),mean_omega_deg_s=mean(r['omega_deg_s'] for r in rows),position_pp_mm=max(r['position_mm'] for r in rows)-min(r['position_mm'] for r in rows))
        results.append(result)
        print({k:v for k,v in result.items() if k!='rows'})
    (out/'retained-state-audit.json').write_text(json.dumps(results,indent=2),encoding='utf-8')


if __name__=='__main__':main()
