# Last modified: 2026-11-08 12:21:33 UTC+8.
"""Verify a 20 ms transport run against the unchanged 25 ms numerical KAT."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import struct

BOARD=Path(__file__).resolve().parents[2]
sys.dont_write_bytecode=True
sys.path.insert(0,str(BOARD/"tests"))
import archive_gateway_records as base
import verify_three_gateway_records as joint
from export_ip570_state3 import M_NETDRIVE_PROFILE, OBSERVER_24_PROFILE, REQUEST_ONLY_PROFILE, VENDOR_MATCH_PROFILE

LOW_SPEED_PROFILE = 0x4950443A
BDF2_V1_PROFILE = 0x4950443B
BDF2_PROFILE = 0x4950443C
DRIVE_PWM_PROFILES = (0x49504434, 0x49504435, 0x49504436, 0x49504439, LOW_SPEED_PROFILE,
                      BDF2_V1_PROFILE, BDF2_PROFILE, VENDOR_MATCH_PROFILE, REQUEST_ONLY_PROFILE, OBSERVER_24_PROFILE, M_NETDRIVE_PROFILE)
DRIVE_TIMING_PROFILES = DRIVE_PWM_PROFILES[1:]

def parse_packet(raw,session):
    image,rows,summary=base.parse_packet(raw,session,transport_period_us=20000)
    describe(summary,session)
    return image,rows,summary

def describe(summary,session):
    summary["actual_transport_period_us"]=20000
    summary["reference_controller_period_us"]=session["period_us"]
    summary["output_unit"]=session.get("output_unit","N")
    summary["note"]="Public IP570 voltage regression at 20 ms." if session.get("output_unit")=="V" else "Public open-loop vector regression at 20 ms; CTMS numerical KAT remains 25 ms."
    if session.get('input_source')=='live':
        summary['note']='Live IP570 input with virtual application; no physical drive.'
    if 'drive_warmup_steps' in session:
        summary['note']='IP570 physical PWM acknowledgements and board-local actuation timestamps.'

def verify_packets(g,p1,p2,session,kat):
    summary,fields,timeline=joint.verify_packets(g,p1,p2,session,kat,transport_period_us=20000)
    describe(summary['gateway'],session)
    return summary,fields,timeline

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("g","p1","p2"):
        parser.add_argument("--"+name,type=Path,required=True)
    parser.add_argument("--m",type=Path)
    parser.add_argument("--long-run",action="store_true")
    parser.add_argument("--ip570",action="store_true",help="verify the four-board IP570 voltage fixture")
    parser.add_argument("--shadow",action="store_true",help="verify IP570 live-input, no-drive validation")
    parser.add_argument("--drive",action="store_true",help="verify actual motor profile")
    parser.add_argument("--state3",action="store_true",help="use the IP570 three-state drive fixture")
    variant=parser.add_mutually_exclusive_group()
    variant.add_argument("--qx20000",action="store_true",help="use the Qx=20000 R=3 three-state drive fixture")
    variant.add_argument("--qx24000-r32",action="store_true",help="use the Qx=24000 R=3.2 three-state drive fixture")
    variant.add_argument("--qx38000",action="store_true",help="use the Qx=38000 three-state drive fixture")
    variant.add_argument("--s0",action="store_true",help="use the three-state drive fixture with S=0")
    variant.add_argument("--s4",action="store_true",help="use the Qx=22000 R=3 S=4 three-state drive fixture")
    variant.add_argument("--qomega400-s4",action="store_true",help="use the Qomega=400 R=3 S=4 three-state drive fixture")
    variant.add_argument("--vendor-match",action="store_true",help="use the vendor voltage response fixture")
    variant.add_argument("--vendor-match-qx22000",action="store_true",help="use the vendor response fixture at Qx=22000")
    variant.add_argument("--vendor-aug",action="store_true",help="use the vendor-weight delayed three-state drive fixture")
    variant.add_argument("--bdf2",action="store_true",help="use the unfiltered three-point difference drive fixture")
    parser.add_argument("--session",type=Path,help="session manifest saved with an archived run")
    parser.add_argument("--kat",type=Path,help="known-answer vectors saved with an archived run")
    parser.add_argument("--request-only",action="store_true",help="verify the 12 V Qx=22000 trial without applied-voltage state correction")
    request_trial=parser.add_mutually_exclusive_group()
    request_trial.add_argument("--observer-24",action="store_true",help="verify the request-only observer at 24/24 per second")
    request_trial.add_argument("--r4",action="store_true",help="verify the R=4 trial with the 19.8/19.8 observer")
    request_trial.add_argument("--m-netdrive",action="store_true",help="verify the Qx19500 local M feedforward trial")
    request_trial.add_argument("--m-netdrive-qx22500",action="store_const",const=22500,dest="m_netdrive",
                               help="verify the Qx22500 local M feedforward trial")
    request_trial.add_argument("--m-netdrive-qx26480",action="store_const",const=26480,dest="m_netdrive",
                               help="verify the Qx26480 R=5.21 local M feedforward trial")
    args=parser.parse_args()
    if args.m_netdrive:
        args.vendor_match_qx22000=True
        args.request_only=True
    if args.request_only and not args.vendor_match_qx22000:
        parser.error("--request-only requires --vendor-match-qx22000")
    if (args.observer_24 or args.r4) and not args.request_only:
        parser.error("--observer-24 and --r4 require --request-only")
    if (args.qomega400_s4 or args.s4 or args.qx20000 or args.qx24000_r32 or args.qx38000
            or args.s0 or args.vendor_aug or args.bdf2 or args.vendor_match or args.vendor_match_qx22000):
        if args.session:
            parser.error("choose either a retuned fixture or an archived --session")
        args.state3=True
    if args.state3:
        args.drive=True
    if args.drive:
        args.shadow=True
    if (args.ip570 or args.shadow) and not args.drive and args.m is None:
        parser.error("IP570 verification requires the same-run M dump (--m)")
    long_run=args.long_run or args.ip570 or args.shadow
    suffix="_ip570_drive" if args.drive else "_ip570_shadow" if args.shadow else "_ip570" if args.ip570 else "_long" if long_run else ""
    kat_name="ip570_p25519_drive_kat.json" if args.drive else "ip570_p25519_shadow_kat.json" if args.shadow else "ip570_p25519_long_kat.json" if args.ip570 else f"cart_pole_p25519{suffix}_kat.json"
    if args.state3 and not args.session:
        from export_ip570_state3 import project
        session=project(qx38000=args.qx38000, s0=args.s0, vendor_aug=args.vendor_aug,
                        bdf2=args.bdf2, qx24000_r32=args.qx24000_r32, qx20000=args.qx20000,
                        s4=args.s4, qomega400_s4=args.qomega400_s4, vendor_match=args.vendor_match,
                        vendor_match_qx22000=args.vendor_match_qx22000, request_only=args.request_only,
                        observer_24=args.observer_24, r4=args.r4, m_netdrive=args.m_netdrive)
    else:
        session=json.loads((args.session or BOARD/f"Gateway/TEST/three_session{suffix}.json").read_text())
    if (args.ip570 or args.shadow) and sha256((BOARD/"tests/ip570_voltage_model.json").read_bytes()).hexdigest()!=session['plant_model_sha256']:
        raise ValueError("IP570 plant model digest differs from the replay manifest")
    result,_,timeline=verify_packets(args.g.read_bytes(),args.p1.read_bytes(),args.p2.read_bytes(),
                             session,(args.kat or BOARD/"tests"/kat_name).read_bytes())
    if args.drive:
        fields=("step","sample_ms","output_ms","result_ready_ms","applied_ms","prepared_ms",
                "g_ready_margin_ms","m_sample_tick","m_result_tick","m_pwm_tick",
                "m_sample_to_command_us","m_sample_to_pwm_us","output_q32","sent_q32","integral_trim_q14",
                "pwm_command_q32","low_speed_trim_q14")
        result["drive_timing"]=[{name: row[name] for name in fields if name in row} for row in timeline]
    if args.m:
        lines=args.m.read_text().splitlines()
        length=2432 if long_run else 2368
        capture=next((line.strip() for line in reversed(lines) if len(line.strip())==length),None)
        if capture is None:
            raise ValueError(f"M capture lacks a {length}-character terminal dump")
        blob=bytes.fromhex(capture)
        state,fault,ticks,count,edges,errors,transport_session=struct.unpack_from("<6IQ",blob)
        profile=struct.unpack_from("<I",blob,1184)[0] if long_run else None
        g_rows={row['step']-session['first_step']: row for row in timeline}
        latencies=[]
        intervals=[]
        compared=0
        mismatches=[]
        last_sample=None
        completed=count==session['steps'] and state==8 and fault==0 and errors==0
        if count>session['steps']:
            raise ValueError('M completed step count exceeds session length')
        start=max(0,count-24)
        if long_run:
            profile,steps,max_ack,max_boundary,min_interval,max_interval,overwritten,active_step=struct.unpack_from("<8I",blob,1184)
            # An uncompleted fault sample can overwrite the oldest completed row.
            start=max(start,overwritten)
        for i in range(start,count):
            fields=struct.unpack_from("<I8Hii4xqI4x",blob,32+48*(i%24))
            step,sample,adc_done,sent,ready,received,boundary,encoder,adc,yp,ya,u,why=fields
            g_row=g_rows.get(i)
            match=step==i and why==0
            if args.drive:
                pwm=struct.unpack_from('<i',blob,32+48*(i%24)+28)[0]
                supply=struct.unpack_from('<I',blob,32+48*(i%24)+44)[0]
                if not 7000<=supply<=14000:
                    match=False
                elif profile in DRIVE_PWM_PROFILES:
                    pwm_command = g_row.get('pwm_command_q32', u) if g_row else u
                    match &= profile != LOW_SPEED_PROFILE or (g_row is not None and 'pwm_command_q32' in g_row)
                    ff = (session.get("actuator_ff_limit_mv", 0) << 32) // 1000
                    limit = session.get("drive_voltage_limit_q32", 23 << 31)
                    lower = base.drive_pwm(pwm_command - ff, supply, limit_q32=limit)
                    upper = base.drive_pwm(pwm_command + ff, supply, limit_q32=limit)
                    match &= lower <= pwm <= upper and abs(pwm)<=6900
                else:
                    expected_pwm=(abs(u)*7200000//(supply*(1<<32)))*(1 if u>=0 else -1)
                    match &= pwm==expected_pwm and abs(pwm)<=6172
            if g_row is not None and (g_row['flags'] & 12)==12:
                compared+=1
                match &= u==g_row.get('sent_q32',g_row['output_q32']) and [yp,ya]==[g_row['y0_q16'],g_row['y1_q16']]
                if args.drive and profile in DRIVE_PWM_PROFILES:
                    match &= (pwm,supply)==(g_row.get('applied_pwm'),g_row.get('supply_mv'))
                    if profile in DRIVE_TIMING_PROFILES:
                        match &= (sample,received,boundary)==(g_row.get('m_sample_tick'),
                            g_row.get('m_result_tick'),g_row.get('m_pwm_tick'))
                elif args.drive:
                    match &= 'applied_pwm' not in g_row
            if not match:
                mismatches.append(i)
            latencies.append((boundary-sample)&65535)
            if last_sample is not None:
                intervals.append((sample-last_sample)&65535)
            last_sample=sample
        result["motor"]=dict(passed=completed and not mismatches and compared==min(count,24),
            state=state,fault=fault,count=count,frame_errors=errors,ready_edges=edges,
            session=transport_session,first_retained_completed_step=start,
            compared_gateway_rows=compared,mismatched_steps=mismatches,
            sample_to_virtual_boundary_us=latencies,
            sample_intervals_us=intervals)
        if args.drive:
            result['motor']['sample_to_pwm_us']=latencies
        if long_run:
            result['motor'].update(profile=hex(profile),run_steps=steps,full_run_max_ack_us=max_ack,
                full_run_max_boundary_us=max_boundary,full_run_min_interval_us=min_interval,
                full_run_max_interval_us=max_interval,overwritten_rows=overwritten,active_step=active_step)
            expected_profiles=(session.get("transport_profile",0x49504436),) if args.drive else (
                0x49505330 if args.shadow else 0x49503230 if args.ip570 else 0x4c32304d,)
            if args.drive and result['gateway']['record_schema'] == 6:
                expected_profiles=(LOW_SPEED_PROFILE,)
            result['motor']['passed'] &= (profile in expected_profiles and steps==4096 and ticks==4096 and
                overwritten==4072 and active_step==4095 and
                ((10000<=max_boundary<=10150 and max_boundary<=max_ack<12000) if args.drive
                 else (0<max_boundary<=max_ack<9000)) and
                0<min_interval<=20000<=max_interval<40000)
        result["passed"]=result["passed"] and result["motor"]["passed"]
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["passed"] else 1)
