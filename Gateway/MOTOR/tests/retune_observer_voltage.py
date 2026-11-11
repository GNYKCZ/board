"""Screen the IP570 observer for voltage variation without weakening safety gates."""
import argparse
import csv
from itertools import product
import json
from pathlib import Path
import re
import sys

import numpy as np
from scipy.linalg import expm
from scipy.signal import savgol_filter

BOARD = Path(__file__).resolve().parents[3]
RUNS = BOARD / "Gateway/MOTOR/runs"
sys.path.insert(0, str(BOARD / "tests"))
from analyze_adc_tuning import simulate
from ip570_fixed_delay import build_fixed_delay, with_effective_motor as model


def physical_blocks(plant, delay):
    ac, bc, ap, bp, cp = [np.asarray(plant["matrices"][name])
                         for name in ("Ac", "Bc", "Ap", "Bp", "Cp")]
    bn = expm(np.block([[ac, bc], [np.zeros((1, 5))]])*(.020-delay))[:4, 4:]
    return ap, bp-bn, bn, cp


def pole_radius(design, blocks):
    ap, bo, bn, cp = blocks
    m = np.asarray(design["matrix_q16"])/65536
    r = np.array([[0,0,1,0]])
    cl = np.block([[ap+bn@m[4:,4:]@cp,bn@m[4:,:4]+bo@r],
                   [m[:4,4:]@cp,m[:4,:4]]])
    return float(max(abs(np.linalg.eigvals(cl))))


def load_history():
    result = {}
    for run, name, path in [
        ("20261108-141216", "pass_607", "analysis-roughness/console.txt"),
        ("20261108-140809", "fault_626", "analysis/telemetry.csv"),
    ]:
        if path.endswith(".csv"):
            records = list(csv.DictReader((RUNS/run/path).open(encoding="utf-8-sig")))
            rows = np.array([[float(row[key]) for key in ("step", "position_mm", "angle_mdeg",
                "request_mv", "applied_mv", "supply_mean_mv")] for row in records])
            y = np.column_stack((rows[:,1]/1000, np.radians(rows[:,2]/1000)))
        else:
            trace = np.loadtxt(RUNS/run/"analysis-roughness/trace.csv",delimiter=",",skiprows=1)
            # Exact Q16 measurements were reconstructed from the text and
            # matched against the corresponding binary tail.
            y = trace[:,2:4]
            data = re.findall(r"\bT ((?:-?\d+\s+){17}-?\d+)",(RUNS/run/path).read_text(encoding="utf-8-sig"))
            values = np.array([list(map(int,line.split())) for line in data])
            assert np.array_equal(values[:,0],trace[:,0])
            rows = values[:,[0,1,2,7,8,10]]
        assert np.all(np.diff(rows[:,0])==1)
        result[name] = (y,rows[:,3]/1000,rows[:,4]/1000,rows[:,5])
    return result


def voltage_stats(request, applied, supply, y, warmup=20):
    near = abs(y[:,1])<=np.radians(5)
    near[:warmup] = False
    paired = near[1:] & near[:-1]
    delta = np.diff(applied)[paired]
    limit = np.minimum(11.5,6900*supply/7200000)
    direction, flips = 0, 0
    for enabled, value in zip(near,applied):
        if not enabled:
            direction = 0
        elif abs(value)>=.5:
            sign = 1 if value>0 else -1
            flips += direction*sign<0
            direction = sign
    return dict(near_pairs=int(sum(paired)), delta_v_rms=float(np.sqrt(np.mean(delta**2))),
                delta_above_5v=int(sum(abs(delta)>5)), reversals=flips,
                limited=int(sum((abs(request)>limit)&near)),
                peak_request_v=float(max(abs(request[near]))))


def replay(designs, history):
    y, _, actual, supply = history
    matrix = np.array([d["matrix_q16"] for d in designs])/65536
    j = np.array([d["observer_j_q16"] for d in designs])/65536
    correction = np.array([d["drive_correction_q30"] for d in designs])/2**30
    v0 = savgol_filter(y,7,2,deriv=1,delta=.02,axis=0)[0]
    state = np.zeros((len(designs),4))
    state[:,:2] = v0-j@y[0]
    state[:,2] = actual[0]
    req = []
    for measurement, u in zip(y,actual):
        inputs = np.column_stack((state,np.broadcast_to(measurement,(len(designs),2))))
        raw = np.einsum("nij,nj->ni",matrix,inputs)
        req.append(raw[:,4])
        state = raw[:,:4]+correction*(u-raw[:,4,None])
        state = np.round(state*65536)/65536
        state[:,2] = round(u*65536)/65536
    req = np.asarray(req).T
    pwm = np.sign(req)*np.minimum(6900,np.floor(np.minimum(abs(req),11.5)*7200000/supply))
    applied = pwm*supply/7200000
    return [voltage_stats(r,a,supply,y) for r,a in zip(req,applied)]


CASES = [
    ("noise",0.,.15,0.,12.3,1.,0.,0.,1.,0.,0.,0.),
    ("offset",.05,-1.5,0.,12.3,1.,.55,0.,1.,0.,1.,0.),
    ("friction",-.055,2.,0.,12.0,1.,.7,0.,1.,0.,1.4,0.),
    ("bias",.035,-1.,0.,12.0,1.,.55,-.3,1.,0.,1.2,0.),
    ("start",0.,-5.52,0.,12.3,1.,.55,0.,1.,-15.,1.2,0.),
    ("opposite",0.,5.52,0.,11.7,1.,.55,0.,1.,15.,1.2,0.),
    ("spike",0.,.2,0.,12.3,1.,.55,0.,1.,0.,1.2,29.),
]


def evaluate(designs, models, cases, seconds, step_us=500):
    outputs = [[] for _ in designs]
    for name, plant in models.items():
        result,_ = simulate(designs,plant,nonlinear=True,cases=cases,seconds=seconds,step_us=step_us)
        for row, evaluated in zip(outputs,result):
            row.extend(dict(case,model=name) for case in evaluated["cases"])
    return outputs


def summary(cases):
    usable = [c for c in cases if not c["failed"]]
    normal = [c for c in usable if c["name"]!="bias"]
    return dict(failures=len(cases)-len(usable), cases=len(cases),
        worst_peak_mm=max((c["peak_position_mm"] for c in usable),default=9999),
        worst_tail_mm=max((c["tail_position_mm"] for c in normal),default=9999),
        worst_angle_deg=max((c["tail_angle_deg"] for c in usable),default=9999),
        within10=sum(c["tail_position_mm"]<=10 for c in usable),
        delta_v_rms=float(np.mean([c["near_applied_step_rms_v"] for c in usable])) if usable else 9999,
        reversals=sum(c["near_reversals"] for c in usable),
        limited=sum(c["near_limited_steps"] for c in usable),
        longest_limit_run=max((c["longest_limit_run"] for c in usable),default=9999))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=RUNS/"motor-pulse-calibration/quiet-observer-screen.json")
    parser.add_argument("--position-sweep",action="store_true",help="extend the search towards recentering")
    parser.add_argument("--model-sweep",action="store_true",help="search intermediate observer models")
    args=parser.parse_args()
    plant=json.loads((BOARD/"tests/ip570_voltage_model.json").read_bytes())
    fit=json.loads((RUNS/"motor-pulse-calibration/motor-calibration-analysis.json").read_bytes())["powered_fit"]
    short=fit["short_fit_parameters"]; pooled=fit["pooled_parameters"]
    parameters={
        "short":(short["damping_s_inv"],(short["drive_positive_m_s2_per_v"]+short["drive_negative_m_s2_per_v"])/2),
        "pooled_low":(pooled["damping_s_inv"],pooled["drive_positive_m_s2_per_v"]),
        "upright_damped":(37.,1.53), "upright_low_damping":(24.,1.44),
        "long_positive":(22.87,2.44)}
    models={k:model(plant,*v) for k,v in parameters.items()}
    histories=load_history()
    observed={name:voltage_stats(req,u,supply,y) for name,(y,req,u,supply) in histories.items()}
    baseline=build_fixed_delay(plant)
    candidates=[baseline]; configs=[dict(model="nominal",q=baseline["lqr_q_diagonal"],r=1.,decay=[40,35],s=0.)]
    design_plants = models.copy()
    design_parameters = parameters.copy()
    if args.model_sweep:
        intermediate = {"bridge28": (28.,1.64), "bridge32": (32.,1.6), "bridge35": (35.,1.6)}
        design_parameters.update(intermediate)
        design_plants.update({key:model(plant,*pair) for key,pair in intermediate.items()})
        grid=product(("bridge28","bridge32","bridge35"),(12000,30000,65000,115000),
             (0,250), (1000,3600,7600), ((30,50),(40,55),(50,70),(68,50)),(1.,),(.5,2.,5.))
    elif args.position_sweep:
        grid=product(("short","upright_damped","pooled_low"),(16000,28000,48000,76000),
             (0,200), (1400,4000,8000), ((40,48),(48,60),(62,75)),(1.,2.),(.4,1.,3.,6.))
    else:
        grid=product(("short","upright_damped","pooled_low"),(2000,4000,8000,12000),
             (0,), (800,1600,3000,5000),((22,28),(30,38),(38,48),(48,60)),(1.,2.,4.),(1.,3.,8.,20.))
    for source,qp,qv,qa,decay,r,s in grid:
        q=(qp,qv,qa,0,0)
        candidates.append(build_fixed_delay(design_plants[source],lqr_q=q,lqr_r=r,observer_decay=decay,voltage_change_weight=s))
        configs.append(dict(model=source,q=q,r=r,decay=decay,s=s))
    blocks=[physical_blocks(p,delay) for p in models.values() for delay in (.010,.01015)]
    radii=[max(pole_radius(d,b) for b in blocks) for d in candidates]
    viable=[0,*[i for i in range(1,len(candidates)) if radii[i]<.995]]
    replayed={name:dict(zip(viable,replay([candidates[i] for i in viable],hist))) for name,hist in histories.items()}
    def replay_pass(i):
        return all(all(replayed[name][i][m]<=replayed[name][0][m] for m in
                       ("delta_v_rms","reversals","limited")) for name in histories)
    def replay_score(i):
        return float(np.mean([np.mean([replayed[name][i][m]/max(1e-3,replayed[name][0][m])
                                     for m in ("delta_v_rms","reversals","limited")]) for name in histories]))
    possible=[i for i in viable[1:] if replay_pass(i)]
    print(f"Screened {len(candidates)-1}; stable {len(viable)-1}; voltage replay gate {len(possible)}",flush=True)
    # Keep every weight region represented in the physical shortlist.
    if args.model_sweep:
        shortlists=[sorted([i for i in possible if configs[i]["model"]==model_name and configs[i]["q"][0]==qp],
                           key=replay_score)[:8]
                    for model_name,qp in product(("bridge28","bridge32","bridge35"),(12000,30000,65000,115000))]
    elif args.position_sweep:
        shortlists=[sorted([i for i in possible if configs[i]["q"][0]==qp and configs[i]["s"]==weight],
                           key=replay_score)[:8]
                    for qp,weight in product((16000,28000,48000,76000),(.4,1.,3.,6.))]
    else:
        shortlists=[sorted([i for i in possible if configs[i]["s"]==weight],key=replay_score)[:24]
                    for weight in (1.,3.,8.,20.)]
    shortlist=[0,*dict.fromkeys(i for group in shortlists for i in group)]
    initial=evaluate([candidates[i] for i in shortlist],
                     {k:models[k] for k in ("short","upright_damped","long_positive")},CASES,6)
    def order(i, s):
        return (s["failures"],s["worst_peak_mm"]>150,s["worst_tail_mm"]>25,
                .45*replay_score(i)+.2*s["delta_v_rms"]+.001*s["reversals"]+.003*s["limited"]+
                (.035 if args.model_sweep else .01)*s["worst_tail_mm"])
    screened=sorted(zip(shortlist[1:],map(summary,initial[1:])),key=lambda p:order(*p))
    finalists=[0,*[i for i,_ in screened[:24]]]
    finals=evaluate([candidates[i] for i in finalists],models,CASES,12)
    ranking=sorted(zip(finalists[1:],map(summary,finals[1:])),key=lambda p:order(*p))
    print("Baseline",summary(finals[0]),flush=True)
    for i,s in ranking[:8]:
        print(configs[i],s,[replayed[name][i] for name in histories],flush=True)
    verified={}
    if ranking:
        checks=[0,*[i for i,_ in ranking[:4]]]
        verified=dict(zip(checks,evaluate([candidates[i] for i in checks],models,CASES,12,250)))
    output=dict(model_parameters=parameters, design_model_parameters=design_parameters,
        observed_historical=observed, trials=len(candidates)-1,
        stable_trials=len(viable)-1,replay_pass_trials=len(possible),
        rules=dict(near_angle_deg=5,reversal_deadband_v=.5,replay_warmup_samples=20,
                   note="Replay holds the physical trajectory and prior applied voltage fixed; candidate output is counterfactual. Simulations use nominal coupling, assumed breakaway/friction/bias, and one measured-magnitude ADC mean spike."),
        finalists=[dict(index=i,config=configs[i],design=candidates[i],worst_pole=radii[i],
                        replay={name:replayed[name][i] for name in histories},simulation=summary(cases),
                        cases=cases,refined_step_cases=verified.get(i))
                   for i,cases in zip(finalists,finals)],
        ranking=[i for i,_ in ranking])
    args.out.write_text(json.dumps(output,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
