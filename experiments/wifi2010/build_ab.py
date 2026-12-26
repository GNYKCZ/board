"""Build two motor-disabled 20/10 candidates, isolated from boardwifi and its cached build.
No serial device access. Run with Python 3.11 -B. Both variants use the same wire format."""
from pathlib import Path
import sys, shutil, json, os
from paths import base as BASE, project as SOURCE
ROOT = BASE/'stage'
ROOT.mkdir(exist_ok=True)
for tree in ('Common','Platform','Gateway','P1','P2','motor','Esp32FourBoard','Build/receipt','experiments/p25519'):
    for f in (SOURCE/tree).rglob('*'):
        if not f.is_file() or f.suffix.lower() not in {'.h','.c','.cpp','.inc','.s','.uvprojx','.sct','.py','.hpp'}: continue
        rel=f.relative_to(SOURCE)
        if 'Build' in rel.parts and tree!='Build/receipt': continue
        if rel.name in ('drive_correction_private.h','BenchPmk.h'): continue
        out=ROOT/rel
        out.parent.mkdir(parents=True,exist_ok=True)
        if not out.exists() or out.read_bytes()!=f.read_bytes(): shutil.copyfile(f,out)
(ROOT/'ESP32').mkdir(exist_ok=True)
(ROOT/'ESP32/BenchPmk.h').write_text('#include "'+(SOURCE/'ESP32/BenchPmk.h').as_posix()+'"\n')
def edit(file,pairs):
    path=ROOT/file
    s=path.read_text(encoding='utf-8')
    for old,new in pairs:
        if s.count(old)!=1: raise RuntimeError((file,old,s.count(old)))
        s=s.replace(old,new)
    path.write_text(s,encoding='utf-8')
edit('motor/REMOTE/motor_remote.h',[
    ('#define MR_WIRE_PROFILE 0x52585736UL','#define MR_WIRE_PROFILE 0x52585730UL'),
    ('#define MR_COMMAND_DEADLINE_US 12500U','#if !LIVE52_BENCH\n#error Wireless 20/10 experiment requires a motor-disabled bench\n#endif\n#define MR_COMMAND_DEADLINE_US 9000U'),
    ('#define MR_APPLY_US 13000U','#define MR_APPLY_US 10000U'),
    ('#define MR_ACK_DEADLINE_US 15000U','#define MR_ACK_DEADLINE_US 12000U')])
edit('Esp32FourBoard/build_idf.py',[
    ('profile = 0x52585736 if bench else 0x5258574C','profile = 0x52585730 if bench else 0x5258574C'),
    ('"Live52WBench2013"','"Live52WBench2010"'),
    ('f"FC_ROLE={role}",','f"FC_ROLE={role}",\n        f"FC_ACK_AB={ACK_AB}",'),
    ('def main():','def main():\n    raise RuntimeError("Use build_ab.py only")')])
# Keep the wireless late-command handling but give it a separate build flag.
for name in ('motor/REMOTE/motor_remote.h','motor/REMOTE/motor_remote.c','Gateway/MOTOR/motor_test.c',
             'Gateway/TEST/three_board_test.c','Esp32FourBoard/hal_shim.c','Esp32FourBoard/build_idf.py'):
    path=ROOT/name
    path.write_bytes(path.read_bytes().replace(b'FC_WIRELESS_20_13',b'FC_WIRELESS_BENCH_20_10'))
edit('Esp32FourBoard/radio_link.cpp',[
    ('#include "radio_link.h"','''#include "radio_link.h"
#if !LIVE52_BENCH || !FC_WIRELESS_BENCH_20_10 || FC_WIRE_PROFILE != 0x52585730UL
#error Only for the 20/10 wireless bench
#endif'''),
    ('constexpr unsigned TraceCap = 96;', '''constexpr unsigned TraceCap = 96;
static std::atomic<uint32_t> g_inputBlocks{0}, g_inputMaxUs{0}, g_inputOver500{0};
static bool g_countedBlock = false;'''),
    ('pl.ackHoldUs = (tag == TAG_GP2_BOOT) ? AckHoldBootUs : AckHoldPiggyUs;', '''pl.ackHoldUs = (tag == TAG_GP2_BOOT) ? AckHoldBootUs : AckHoldPiggyUs;
#if FC_ACK_AB && FC_ROLE == 0
        // Give next 20 ms input first chance to carry cumulative transport ack.
        // Existing urgent duplicate/gap handling still overrides this timer.
        if (src == 1 && tag == TAG_GP1 && plen == 37U && body[0] == 0x06U)
            pl.ackHoldUs = 21000U;
#endif'''),
    ('if (busy & (1U << i)) { continue; }','''if (busy & (1U << i)) {
            if (g_role == 0 && i == 1 && !g_countedBlock && !pl.hasStaged &&
                !g_flightSeq[i].load(std::memory_order_relaxed)) {
                uint8_t next;
                if (xQueuePeek(g_txOutQ[i], &next, 0) == pdTRUE &&
                    g_txPool[i][next].tag == TAG_GP1 && g_txPool[i][next].data[0] == 0x01U) {
                    g_countedBlock = true;
                    g_inputBlocks.fetch_add(1, std::memory_order_relaxed);
                }
            }
            continue;
        }'''),
    ('if (qage > 0 && uint32_t(qage) > g_qMaxUs', '''if (g_role == 0 && chosen == 1 && f.tag == TAG_GP1 && f.bytes[HeaderBytes] == 0x01U) {
                g_countedBlock = false;
                if (qage >= 500) ++g_inputOver500;
                if (qage > 0 && uint32_t(qage) > g_inputMaxUs.load()) g_inputMaxUs.store(uint32_t(qage));
            }
            if (qage > 0 && uint32_t(qage) > g_qMaxUs'''),
    ('static void printStats() {','''static void printStats() {
    if (g_role == 0) Serial.printf("bench2010 ackB=%u inputBehindAck=%u inputQ500=%u inputQMax=%u\\n",
        unsigned(FC_ACK_AB), unsigned(g_inputBlocks.load()), unsigned(g_inputOver500.load()), unsigned(g_inputMaxUs.load()));'''),
    ('void RadioLink_ResetStats(void) {','void RadioLink_ResetStats(void) {\n    g_inputBlocks = 0; g_inputMaxUs = 0; g_inputOver500 = 0;')])
sys.path.insert(0,str(ROOT/'Esp32FourBoard'))
import build_idf as idf
b=idf.bld
assert b.ROOT==ROOT
b.OUT=BASE/'objects'
b.WORK=BASE/'work'
idf.IDF_PROJ=b.WORK/'idf_proj'
idf.IDF_PROJ.mkdir(parents=True,exist_ok=True)
os.environ['TMP']=os.environ['TEMP']=str(b.WORK)
b.ensure_receipt()
a=BASE/'A_17500'
c=BASE/'B_21000'
a.mkdir(exist_ok=True)
c.mkdir(exist_ok=True)
idf.build_m_wireless(True,a)
shutil.copyfile(a/'M.hex',c/'M.hex')
for role,flag in [('G',0),('G',1),('P1',0),('P2',0)]:
    idf.ACK_AB=flag
    img=idf.compile_role_idf(role,True,True,13,78,1,wireless_20_13=True)
    shutil.copyfile(b.WORK/f'idf-wbench-{role}.log', BASE/f'{role}_{flag}.log')
    for dst in ([a if not flag else c] if role=='G' else [a,c]):
        for name in [img.name,'bootloader.bin','partitions.bin']:
            shutil.copyfile(img.parent/name,dst/name)
for dst,us in [(a,17500),(c,21000)]:
    names=['G.bin','P1.bin','P2.bin','bootloader.bin','partitions.bin','M.hex']
    m=dict(mode='wireless_bench_2010',motor_enabled=False,wire_profile='0x52585730',period_us=20000,
           command_us=9000,apply_us=10000,ack_us=12000,g_p1_output_hold_us=us,channel=13,tx_power=78,rate_id=1,
           sha256={n:b.sha256(dst/n) for n in names})
    (dst/'manifest.json').write_text(json.dumps(m,indent=2)+'\n')
print('Built both bench variants. No hardware access.')
