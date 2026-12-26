"""C uses B's gateway and changes P1 only. Build locally, never flash."""
from paths import base, fw
import json, shutil, sys
import os
src=fw("B")
dst=base/'C'
dst.mkdir(exist_ok=True)
root=base/'stage'
sys.path.insert(0,str(root/'Esp32FourBoard'))
import build_idf as idf
b=idf.bld
assert b.ROOT==root
b.OUT=base/'c_objects'
b.WORK=base/'work'
idf.IDF_PROJ=b.WORK/'idf_proj'
os.environ['TMP']=os.environ['TEMP']=str(b.WORK)
idf.ACK_AB=0
f='Esp32FourBoard/radio_link.cpp'
orig=(root/f).read_text()
key='bool doFresh = pl.hasStaged && !waitingBundle && (pl.count < FlightCap) && (pl.staged.urgent || !busy);'
assert orig.count(key)==1
extra='''
#if FC_ROLE == 1
        // Do not let the *next* P1 prefix enter the driver while this
        // round's P1 result is still queued or awaiting the MAC callback.
        if (doFresh && i == 2 && pl.staged.tag == TAG_P1P2 && pl.staged.len == 581U &&
            pl.staged.data[0] == 0x02U &&
            ((busy & 1U) || g_links[0].hasStaged || uxQueueMessagesWaiting(g_txOutQ[0]))) {
            doFresh = false;
            if (nextWakeUs > 300U) nextWakeUs = 300U;
        }
#endif'''
out=base/'radio_c.cpp'
out.write_text(orig.replace(key,key+extra).replace('rate_err=%u pairs=', 'prefixGuard=1 rate_err=%u pairs='))
b.SHIM_SRCS=[str(out) if name==f else name for name in b.SHIM_SRCS]
p=idf.compile_role_idf('P1',True,True,13,78,1,wireless_20_13=True)
m=json.loads((src/'manifest.json').read_text())
for name in m['sha256']:shutil.copyfile(p if name=='P1.bin' else src/name,dst/name)
assert b'prefixGuard=1' in (dst/'P1.bin').read_bytes()
m['sha256']['P1.bin']=b.sha256(dst/'P1.bin')
m['prefix_guard']=True
(dst/'manifest.json').write_text(json.dumps(m,indent=2)+'\n')
fw('C')
