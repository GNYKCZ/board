# Last modified: 2026-11-07 22:01:13 UTC+8.
"""Cross-check frozen G, P1 and P2 USB packets from the same public run."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil

from archive_board_records import compare, decode_dump, parse, select_kat
from archive_gateway_records import drive_correction, parse_packet

BOARD=Path(__file__).resolve().parents[1]

def verify_packets(g_packet,p1_packet,p2_packet,session,kat_raw,*,transport_period_us=None):
    kat=json.loads(kat_raw)
    _,timeline,g=parse_packet(g_packet,session,transport_period_us=transport_period_us)
    peers=[parse(decode_dump(packet),role,kat,kat_raw)
           for role,packet in enumerate((p1_packet,p2_packet),1)]
    if any(peer["run_id"]!=session["manifest_sha256"][:32] for peer in peers):
        raise ValueError("P1/P2 record belongs to a different three-board profile")
    live=session.get("input_source")=="live"
    n=session.get("state_dim",4)
    if live:
        if int(session["modulus"]).bit_length() == 255:
            from p25519_reference import bounded_masks
        else:
            from m127_reference import bounded_masks
        fields=[]
        peer_pass=all(p['status']==3 and p['first_error']==0 and p['total_count']==session['steps']
                      and len(p['rows'])==24 and all(r['flags']==5 for r in p['rows']) for p in peers)
    else:
        fields,peer_pass=compare(*peers,kat)
    q=int(session["modulus"])
    peer_rows = [{row["step"]: row for row in peer["rows"]} for peer in peers]
    retained_steps = [{row["step"] for row in timeline}, *(set(lookup) for lookup in peer_rows)]
    observed_steps = set.union(*retained_steps)
    missing = {role: sorted(observed_steps - steps) for role, steps in zip(("G", "P1", "P2"), retained_steps)}
    cross=[]
    previous=None
    for row in timeline:
        if any(row["step"] not in lookup for lookup in peer_rows):
            continue
        residues=[lookup[row["step"]] for lookup in peer_rows]
        output=sum(item["values"][4] for item in residues)%q
        output=output if output<=q//2 else output-q
        cross.append(all(item["step"]==row["step"] for item in residues) and output==row["output_q32"])
        if live:
            step=row['step']
            state=[(a+b)%q for a,b in zip(*(lookup[step]['values'][:n] for lookup in peer_rows))]
            state=[v if v<=q//2 else v-q for v in state]
            if previous is not None and previous[0]+1==step:
                inputs=previous[1]+[row['y0_q16'],row['y1_q16']]
                masks=bounded_masks(bytes.fromhex(session['mask_key']),step)
                index=step-session['first_step']
                matrix=(session['startup_matrix_q16'] if index==0 else session['warmup_matrix_q16']) if index<session.get('drive_warmup_steps',0) else session['matrix_q16']
                for i,coeff in enumerate(matrix):
                    value=sum(a*b for a,b in zip(coeff,inputs))
                    expected=(value+masks[i][1]+32768)//65536 if i<n else value
                    actual=state[i] if i<n else output
                    fields.append(dict(step=step,field=f'state{i}' if i<n else 'output',
                                       expected=expected,actual=actual,match=expected==actual))
            if 'applied_pwm' in row:
                gain=session.get('drive_correction_q30')
                delta=drive_correction(output,row['applied_pwm'],row['supply_mv'],
                                       gain_q30=gain,pending_r=state[2] if gain else None)
                state=[a+b for a,b in zip(state,delta)]
            previous=(step,state)
    if live:
        peer_pass=peer_pass and len(fields)==23*(n+1) and all(row['match'] for row in fields)
    summary=dict(passed=g["passed"] and peer_pass and len(cross)==24 and all(cross),
        manifest=session["manifest_sha256"],compared_fields=len(fields),
        compared_gateway_outputs=len(cross),gateway_outputs_match_peers=all(cross) and len(cross)==24,
        missing_retained_steps=missing,
        gateway=g,boards=[{key:value for key,value in peer.items() if key!="rows"} for peer in peers],
        peer_record_modes=[sorted(set(row["flags"] for row in peer["rows"])) for peer in peers],
        run_steps=session["steps"], archived_window_steps=len(timeline),
        verification_scope=g["verification_scope"],
        period_25ms_accepted=False,
        note=("Live-input drive records. Board-local clocks cannot be subtracted across boards."
              if 'drive_warmup_steps' in session else
              "Public no-motor functional acceptance. Board-local clocks cannot be subtracted across boards."))
    return summary,fields,timeline

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("g","p1","p2","out"):
        parser.add_argument("--"+name,type=Path,required=True)
    parser.add_argument("--session",type=Path,default=BOARD/"Gateway/TEST/three_session.json")
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    files={f"{role}-original.packet":getattr(args,role) for role in ("g","p1","p2")}
    kat_path=select_kat(args.p1.read_bytes())
    if select_kat(args.p2.read_bytes())!=kat_path:
        raise ValueError("P1/P2 use different arithmetic profiles")
    files.update({"three_session.json":args.session,"reference_kat.json":kat_path})
    for name,path in files.items():
        shutil.copyfile(path,args.out/name)
    summary=dict(passed=False)
    try:
        summary,fields,timeline=verify_packets(args.g.read_bytes(),args.p1.read_bytes(),args.p2.read_bytes(),
            json.loads(args.session.read_text()),(args.out/"reference_kat.json").read_bytes())
        for name,rows in (("peer-fields.csv",fields),("gateway-timeline.csv",timeline)):
            if rows:
                with (args.out/name).open("w",newline="",encoding="utf-8") as stream:
                    writer=csv.DictWriter(stream,fieldnames=dict.fromkeys(key for row in rows for key in row))
                    writer.writeheader(); writer.writerows(rows)
    except ValueError as error:
        summary["error"]=str(error)
    (args.out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
    hashes={path.name:sha256(path.read_bytes()).hexdigest() for path in args.out.iterdir() if path.is_file()}
    (args.out/"manifest.json").write_text(json.dumps(dict(files_sha256=hashes),indent=2)+"\n")
    print(json.dumps(summary,indent=2))
    if not summary["passed"]:
        raise SystemExit(1)

if __name__=="__main__":
    main()
