# Last modified: 2026-11-07 18:01:41 UTC+8.
"""Decode the frozen D response from M USART1. Print CSV to stdout."""
import argparse
import csv
import struct
import sys
from pathlib import Path

FAULT_NAMES = (
    'MR_OK', 'MR_CLOCK_ERROR', 'MR_ADC_ERROR', 'MR_DEADLINE', 'MR_SPI_ERROR',
    'MR_FRAME_ERROR', 'MR_SEQUENCE_ERROR', 'MR_RANGE_ERROR', 'MR_LOCAL_STOP',
    'MR_OVERRUN', 'MR_CAPTURE_ERROR', 'MR_TRAVEL_ERROR',
)


def fault_name(code):
    return FAULT_NAMES[code] if code < len(FAULT_NAMES) else 'UNKNOWN'


parser = argparse.ArgumentParser()
parser.add_argument("capture", type=Path)
args = parser.parse_args()
lines = args.capture.read_text(encoding="ascii", errors="ignore").splitlines()
payloads = [line.strip() for line in lines if len(line.strip()) in (2368,2432)]
if not payloads:
    parser.error("Expected a 2368- or 2432-character hexadecimal D response")
blob = bytes.fromhex(payloads[-1])
state, fault, ticks, count, edges, errors, session = struct.unpack_from("<6IQ", blob)
print(f"state={state} fault={fault} fault_name={fault_name(fault)} ticks={ticks} count={count} ready_edges={edges} "
      f"frame_errors={errors} session={session}", file=sys.stderr)
writer = csv.writer(sys.stdout)
writer.writerow(["step", "encoder", "adc", "position_m", "angle_rad", "u_q32_decoded", "applied_pwm", "supply_mv",
                 "sample_to_adc_us", "sample_to_y_sent_us", "sample_to_ready_us",
                 "sample_to_result_us", "sample_to_virtual_boundary_us", "fault", "fault_name", "completed",
                 "sample_tick_us", "boundary_tick_us"])
if len(blob)==1216:
    profile,steps,ack,boundary,min_interval,max_interval,overwritten,active=struct.unpack_from("<8I",blob,1184)
    print(f"profile={profile:#x} run_steps={steps} max_ack_us={ack} max_boundary_us={boundary} "
          f"min_interval_us={min_interval} max_interval_us={max_interval} overwritten_rows={overwritten}",file=sys.stderr)
    first=overwritten
    end=count+int(fault!=0 and active==count and count<steps)
else:
    first=0
    end=min(count+int(fault!=0),24)
for i in range(first,end):
    row = struct.unpack_from("<I8Hii4xqI4x", blob, 32 + 48*(i%24))
    step, sample, adc_done, y_sent, ready, result, boundary, encoder, adc, yp, ya, u, why = row
    pwm=struct.unpack_from('<i',blob,32+48*(i%24)+28)[0]
    supply=struct.unpack_from('<I',blob,32+48*(i%24)+44)[0]
    completed = i < count
    # These events are required for a completed row, so a zero tick can be a
    # real timer rollover. READY may have been observed only as a pin level.
    def latency(tick, required=False):
        return (tick-sample)&65535 if tick or (required and completed) else None

    writer.writerow([step, encoder, adc, yp/65536, ya/65536, u/4294967296, pwm, supply,
                     latency(adc_done, True), latency(y_sent, True), latency(ready), latency(result, True),
                     latency(boundary, True), why, fault_name(why), completed, sample, boundary])
