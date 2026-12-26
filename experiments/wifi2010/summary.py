"""Extract M/G counters and tail timestamps, checking complete runs."""
import csv,json,re,statistics,datetime
from pathlib import Path
from paths import base
def nums(s):return {k:int(v) for k,v in re.findall(r'\b(\w+)=(\d+)\b',s)}
def collect():
    rows=[]
    for p in sorted((base/'runs').glob('*/report.json'),key=lambda f:f.stat().st_mtime):
        x=json.loads(p.read_text())
        pre=json.loads((p.parent/'pre.json').read_text())
        m=nums(x['J'])
        g=nums(x['post']['G'])
        gp=nums(x['stats']['G'].split('link G->P2')[0])
        peers=[nums(x['post'][k]) for k in ['P1','P2']]
        complete=m['n']==g['m_cnt']==4096 and g['gw_st']==7 and g['m_ph']==7 and all(a['row']==4096 and a['term']==1 and not a['fail'] for a in peers)
        ok=complete and not any([g['fault'],m['fault'],g['gerr'],g['berr'],g['ref_emp']]) and m['wl_miss']==g['wl_miss'] and m['boundary_us']<=10150 and m['ack_us']<12000 and m['checked_us']<9000 and x['timing'][4:6]==[20000,20000]
        n=m['n']
        miss=m['wl_miss']
        row=dict(run=p.parent.name,start=datetime.datetime.fromtimestamp(pre['start']).strftime('%H-%M-%S'),channel=g['ch'],rate=g['rate'],complete=int(ok),n=n,miss=miss,percent=round(100*miss/max(1,n),3),streak=m['wl_cmax'],stashed=m['wl_stash'],lateMax=m['wl_late'],fault=m['fault'],Gerror=g['gerr'],inputBlocked=gp['inputBehindAck'],Q500=gp['inputQ500'],Qmax=gp['inputQMax'],acks=gp['ackOnly'],ackMax=m['ack_us'],boundaryMax=m['boundary_us'],Gmiss=g['wl_miss'],refEmpty=g['ref_emp'],resends=m['resent'],MACmax=max(int(v) for st in x['stats'].values() for v in re.findall(r'macMax=(\d+)',st)))
        # Only compare percentages on full runs. A third consecutive late
        # command can increment M's counter without completing its row.
        if not ok:row['percent']=''
        row.update(power=g['pwr'],pair_us=nums(pre.get('pairwait','')).get('pairwait',900),
                   paired=nums(x['stats']['P2']).get('pairs'),deferred=gp.get('lateRefillD',''),
                   session=pre['G'].split('sid=')[1].split()[0])
        rows.append(row)
    return rows
if __name__=='__main__':
    rows=collect()
    with (base/'results.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print(*rows[0])
    for row in rows: print(*row.values())
