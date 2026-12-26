"""Compare B with late-row refill deferral. G only. Bench only."""
from paths import base, fw
import json, shutil, sys
import os
src=fw("B")
dst=base/'D'
dst.mkdir(exist_ok=True)
root=base/'stage'
sys.path.insert(0,str(root/'Esp32FourBoard'))
import build_idf as idf
b=idf.bld
assert b.ROOT==root
b.OUT=base/'d_objects'
b.WORK=base/'work'
idf.IDF_PROJ=b.WORK/'idf_proj'
os.environ['TMP']=os.environ['TEMP']=str(b.WORK)
idf.ACK_AB=1
f='Gateway/APP/gateway.c'
orig=(root/f).read_text()
key='    if (!business.refill_active) { return 0; }'
assert orig.count(key)==1
extra='''
#if !LIVE52_BENCH || !FC_WIRELESS_BENCH_20_10
#error bench-only
#endif
    /* Keep P2 free for the actuator receipt on late rounds. Only delay a
     * brand new future refill, never a pending transfer, permit or credit.
     * No change to confirmed credit, sequence or voltage acknowledgement. */
    if ((business.state == GW_FLOW_APPLY || business.state == GW_FLOW_ROUND)
        && now - g_gateway_business_records.sample_ms >= 7U
        && cache->stock > 0U && cache->fragment == 0U && !business.prequery
        && !cache->provisional && cache->stock < business.target_stock) {
        extern volatile uint32_t d_deferred, d_last_row;
        if (d_last_row != (uint32_t)business.round.step + 1U) {
            ++d_deferred;
            d_last_row = (uint32_t)business.round.step + 1U;
        }
        return 0;
    }
'''
out='Gateway/APP/gateway_d.c'
(root/out).write_text(orig.replace(key,key+extra)+'\nvolatile uint32_t d_deferred, d_last_row;\n')
b.GATEWAY_SRCS=[out if name==f else name for name in b.GATEWAY_SRCS]
r='Esp32FourBoard/radio_link.cpp'
x=(root/r).read_text().replace('static void printStats() {','''extern "C" volatile uint32_t d_deferred;
static void printStats() {
    Serial.printf("lateRefillD=%u\\n", unsigned(d_deferred));''')
(root/'Esp32FourBoard/radio_d.cpp').write_text(x)
b.SHIM_SRCS=['Esp32FourBoard/radio_d.cpp' if name==r else name for name in b.SHIM_SRCS]
p=idf.compile_role_idf('G',True,True,13,78,1,wireless_20_13=True)
m=json.loads((src/'manifest.json').read_text())
for name in m['sha256']:shutil.copyfile(p if name=='G.bin' else src/name,dst/name)
assert b'lateRefillD=' in (dst/'G.bin').read_bytes()
m['sha256']['G.bin']=b.sha256(dst/'G.bin')
m['late_refill_ms']=7
(dst/'manifest.json').write_text(json.dumps(m,indent=2)+'\n')
fw('D')
