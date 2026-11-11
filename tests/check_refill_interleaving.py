"""Exercise P1 arrivals and application acknowledgements during real C refill flows."""
import ctypes as c
from binascii import crc_hqx
import json
from pathlib import Path
import shutil

import check_three_gateway as three

ROOT = three.BOARD
OUT = three.OUT / "refill-interleaving"


def build():
    OUT.mkdir(parents=True, exist_ok=True)
    owner = OUT / "manual_gateway.c"
    owner.write_text(r'''
#define ThreeBoardTest_Poll host_replay_disabled
#include "''' + (three.G / "APP/gateway.c").as_posix() + r'''"
#undef ThreeBoardTest_Poll
#include "hardware_links.h"
#include "three_session.inc"
static uint64_t random_step;
static int public_masks(void *context, uint8_t *out, size_t length)
{
    WireSeedStream stream;
    (void)context;
    if (length != 64U || wire_seed_stream_init_id(&stream,three_mask_key,random_step++,4U) != 0) { return -1; }
    return wire_seed_read(&stream,out,64U);
}
int host_replay_disabled(uint32_t now) { (void)now; return 0; }
int host_manual_init(void)
{
    GatewaySessionConfig config = {0};
    Gateway_Init(); Gateway_StopSession();
    config.run=three_run; config.identity=three_identity; config.epoch=three_epoch;
    config.first_step=three_first; config.steps=24U; config.output_limit_q32=10LL<<32;
    config.round_budget_ms=25U; config.startup_budget_ms=30000U; config.maintenance_budget_ms=1000U;
    memcpy(config.dealer_keys,three_keys,sizeof(three_keys));
    memcpy(config.measurement_key,three_measurement_key,32U);
    config.random=public_masks; random_step=three_first;
    if (GatewayLinks_Configure(three_binding,three_first,three_boot) != 0) { return -1; }
    {
        int result=Gateway_LoadSession(&config,GatewayLinks_Driver(),0U);
        if (result==0) { Records_Metadata(three_binding,three_manifest,three_controller,three_first); }
        return result;
    }
}
int host_submit(unsigned row, uint32_t now)
{ return Gateway_SubmitMeasurement(three_first+row,three_y[row],now,now); }
int host_take(unsigned row, uint32_t now)
{
    uint64_t step; int64_t value;
    int result=Gateway_TakeOutput(&step,&value,now);
    if (result==1 && (step!=three_first+row || value!=three_expected[row])) { return -2; }
    return result;
}
int host_refill_stage(void)
{
    GatewayPending *lane=&business.links[GW_PORT_P2];
    if (!business.refill_active && !lane->pending) { return 7; }
    if (lane->pending && lane->request.kind==GW_IO_MATERIAL) { return (int)business.cache.fragment; }
    if (lane->pending && lane->request.kind==GW_IO_QUERY) { return 4; }
    if (lane->pending && lane->request.kind==GW_IO_CREDIT) { return 5; }
    return 6;
}
unsigned host_received_mask(void) { return business.round.received; }
unsigned host_fault_phase(void) { return g_gateway_business_records.fault_phase; }
int host_apply(unsigned row, int accepted, uint32_t now)
{
    unsigned target=business.target_stock, prequery=business.prequery;
    unsigned fragment=business.cache.fragment, provisional=business.cache.provisional;
    unsigned awaiting=business.cache.awaiting_credit, active=business.refill_active;
    unsigned pending=business.links[GW_PORT_P2].pending;
    uint32_t token=business.links[GW_PORT_P2].request.token;
    int result=Gateway_ConfirmApplied(three_first+row,accepted,now);
    if (accepted==1 && result==0 && Gateway_State()!=GW_FLOW_DONE &&
        (target!=business.target_stock || prequery!=business.prequery || fragment!=business.cache.fragment ||
         provisional!=business.cache.provisional || awaiting!=business.cache.awaiting_credit ||
         active!=business.refill_active || pending!=business.links[GW_PORT_P2].pending ||
         token!=business.links[GW_PORT_P2].request.token)) { return -2; }
    return result;
}
''')
    three.OUT = OUT
    three.build(gateway_owner=owner)


def scenario(name, arrival_stage=None, apply_stage=None, fault=None, p2_first=True):
    folder = OUT / name
    folder.mkdir(exist_ok=True)
    libs = []
    for role in ("gateway", "p1", "p2"):
        target = folder / (role + ".dll")
        shutil.copyfile(OUT / (role + ".dll"), target)
        libs.append(c.CDLL(str(target)))
    gateway, p1, p2 = libs
    three.configure_abi(gateway, (p1, p2))
    assert gateway.host_manual_init() == 0
    for peer in (p1, p2):
        peer.host_init()
    requested = started = submitted = taken = released = hit = reset_done = False
    row = applied = 0
    stage_seen = set()
    target_row = 2
    for now in range(10000):
        for _ in range(8):
            gateway.host_poll(now)
            state = gateway.Gateway_State()
            if state == 9:
                assert fault, (name, row, "unexpected failure")
                assert hit, (name, "failure before injected condition")
                assert gateway.host_spi_length() == gateway.host_uart_tx_length() == gateway.host_uart_rx_length() == 0
                if fault == "credit_loss":
                    assert taken and gateway.host_fault_phase() == 5
                return dict(name=name, passed=True, fault_closed=True, stages=sorted(stage_seen))
            if state == 3 and not requested:
                gateway.GatewayLinks_RequestStart(now)
                requested = True
            if requested and not started and gateway.GatewayLinks_ReadyToRun():
                gateway.GatewayLinks_CommitStartup()
                started = True
            if started and state == 3 and not submitted:
                assert gateway.host_submit(row, now) == 0
                submitted = True
                state = gateway.Gateway_State()
            if row == target_row and submitted:
                stage = gateway.host_refill_stage()
                stage_seen.add(stage)
                if not released and arrival_stage is not None:
                    assert state == 4, (name, "advanced before P1 arrived", state)
                if taken:
                    assert state == 5, (name, "READY before application acknowledgement", state)
            if submitted and not taken:
                status = gateway.host_take(row, now)
                assert status >= 0, (name, row, status)
                taken = status == 1
            if taken:
                stage = gateway.host_refill_stage()
                if row != target_row or apply_stage is None or stage == apply_stage:
                    if row == target_row:
                        hit = True
                    accepted = 0 if row == target_row and fault == "reject" else 1
                    result = gateway.host_apply(row, accepted, now)
                    assert result == (0 if accepted else -1), (name, "refill progress changed", result)
                    if not accepted:
                        assert gateway.Gateway_State() == 9
                        return dict(name=name, passed=True, fault_closed=True, stages=sorted(stage_seen))
                    row += 1
                    applied += 1
                    submitted = taken = False
                    if applied == 6:
                        assert hit, (name, "interleaving not reached")
                        return dict(name=name, passed=True, applied=applied, stages=sorted(stage_seen))
            p1.host_poll(now)
            p2.host_poll(now)
            if row == target_row and submitted and not reset_done and gateway.host_refill_stage() == 2 and fault in ("reset_p1", "reset_p2"):
                role = "p1" if fault == "reset_p1" else "p2"
                reset_path = folder / (role + "-reset.dll")
                shutil.copyfile(OUT / (role + ".dll"), reset_path)
                replacement = c.CDLL(str(reset_path))
                if role == "p1":
                    p1 = replacement
                else:
                    p2 = replacement
                three.configure_abi(gateway, (p1, p2))
                replacement.host_init()
                reset_done = hit = True
            if p1.host_peer_length() and p2.host_peer_length():
                length = p1.host_peer_length()
                assert length == p2.host_peer_length()
                a = c.string_at(p1.host_peer_data(), length)
                b = c.string_at(p2.host_peer_data(), length)
                p1.host_peer_deliver(b, length)
                p2.host_peer_deliver(a, length)
            if (length := p1.host_uart_tx_length()):
                raw = c.string_at(p1.host_uart_tx_data(), length)
                hold = row == target_row and raw[0] == 6 and not released and arrival_stage is not None
                if hold:
                    hold = gateway.host_refill_stage() != arrival_stage
                    if not hold:
                        released = hit = True
                if not hold:
                    if row == target_row and raw[0] == 6 and fault == "crc":
                        raw = raw[:-1] + bytes((raw[-1] ^ 1,))
                        hit = True
                    gateway.host_uart_deliver(raw, length)
                    p1.host_uart_tx_done()
            if (length := gateway.host_uart_tx_length()):
                p1.host_uart_deliver(c.string_at(gateway.host_uart_tx_data(), length), length)
                gateway.host_uart_tx_done()
            if (length := gateway.host_spi_length()) and p2.host_spi_ready():
                raw = c.string_at(gateway.host_spi_tx_data(), length)
                if not p2_first and row == target_row and submitted and p2.host_spi_transmitting() and length == 51 and not taken:
                    if not (gateway.host_received_mask() & 1):
                        hit = True
                        continue
                if row == target_row and submitted and fault == "credit_loss" and p2.host_spi_transmitting() and length == 31:
                    hit = True
                    continue
                if p2.host_spi_transmitting():
                    reply = c.string_at(p2.host_spi_tx_data(), length)
                    if row == target_row and submitted and fault == "credit_base" and length == 31:
                        changed = bytearray(reply)
                        changed[24] ^= 1
                        changed[-2:] = crc_hqx(changed[:-2], 0xffff).to_bytes(2, "big")
                        reply = bytes(changed)
                        hit = True
                    gateway.host_spi_complete(reply, length)
                    p2.host_spi_tx_done(length)
                else:
                    p2.host_spi_deliver(raw, length)
                    reply_length = min(length, three.BOOT_BYTES)
                    reply = c.string_at(p2.host_spi_tx_data(), reply_length)
                    gateway.host_spi_complete(reply + bytes(length-reply_length), length)
    raise AssertionError((name, row, gateway.Gateway_State(), sorted(stage_seen)))


def main():
    build()
    results = []
    for stage in (0, 1, 2, 3, 4, 5, 7):
        results.append(scenario(f"p1_at_stage_{stage}", arrival_stage=stage))
    for stage in (0, 1, 2, 3, 4, 5, 7):
        results.append(scenario(f"apply_at_stage_{stage}", apply_stage=stage))
    results.append(scenario("p1_bad_crc_during_refill", arrival_stage=1, fault="crc"))
    results.append(scenario("apply_rejected_during_credit", apply_stage=5, fault="reject"))
    results.append(scenario("credit_lost_with_p1_received", apply_stage=7, fault="credit_loss"))
    results.append(scenario("invalid_credit_with_p1_received", apply_stage=7, fault="credit_base"))
    results.append(scenario("p1_reset_during_refill", arrival_stage=5, fault="reset_p1"))
    results.append(scenario("p2_reset_during_refill", arrival_stage=5, fault="reset_p2"))
    results.append(scenario("p1_before_p2", p2_first=False))
    (OUT / "summary.json").write_text(json.dumps(dict(passed=True, scenarios=results), indent=2) + "\n")
    for result in results:
        print(result)


if __name__ == "__main__":
    main()
