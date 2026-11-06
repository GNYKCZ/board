"""Cross-check frozen G, P1 and P2 USB packets from the same public run."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil

from archive_board_records import compare, decode_dump, parse, select_kat
from archive_gateway_records import parse_packet

BOARD=Path(__file__).resolve().parents[1]

def verify_packets(g_packet,p1_packet,p2_packet,session,kat_raw):
    kat=json.loads(kat_raw)
    _,timeline,g=parse_packet(g_packet,session)
    peers=[parse(decode_dump(packet),role,kat,kat_raw)
           for role,packet in enumerate((p1_packet,p2_packet),1)]
    if any(peer["run_id"]!=session["manifest_sha256"][:32] for peer in peers):
        raise ValueError("P1/P2 record belongs to a different three-board profile")
    fields,peer_pass=compare(*peers,kat)
    q=int(session["modulus"])
    cross=[]
    for index,row in enumerate(timeline):
        if any(index>=peer["count"] for peer in peers):
            cross.append(False)
            continue
        residues=[peer["rows"][index] for peer in peers]
        output=sum(item["values"][4] for item in residues)%q
        output=output if output<=q//2 else output-q
        cross.append(all(item["step"]==row["step"] for item in residues) and output==row["output_q32"])
    summary=dict(passed=g["passed"] and peer_pass and len(cross)==24 and all(cross),
        manifest=session["manifest_sha256"],compared_fields=len(fields),
        compared_gateway_outputs=len(cross),gateway_outputs_match_peers=all(cross) and len(cross)==24,
        gateway=g,boards=[{key:value for key,value in peer.items() if key!="rows"} for peer in peers],
        peer_record_modes=[sorted(set(row["flags"] for row in peer["rows"])) for peer in peers],
        period_25ms_accepted=False,
        note="Public no-motor functional acceptance. Board-local clocks cannot be subtracted across boards.")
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
                    writer=csv.DictWriter(stream,fieldnames=rows[0].keys())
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
