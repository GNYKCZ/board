# Four-Board Wireless Live52 (`wlive11`, 20/11 ms) Real-Motor Verification Summary

Hardware: STM32F103C8 `M` (`COM14`, wired 6-wire SPI1+READY to `G`) + 3× ESP32-S3-WROOM-1-N16R8 `G/P1/P2` (`COM17/18/19`, encrypted ESP-NOW v2, NVS namespace `boardwifi`).
Controller: Frozen Live52 Profile 52 (`LIVE52_RECEIPT=1`, `LIVE52_COMPACT=1`, `LIVE52_GUARD=1`, `LIVE52_SHARED_RETRY=1`, `LIVE52_MG1125=1`, `LIVE52_ESP32_FAST=1`, `FC_WIRELESS_20_13=1`, `FC_WIRELESS_APPLY_MS=11`, wire profile `0x5258574A`).

## 1. Real-Motor Closed-Loop Progression (Physical 12.3 V Inverted Pendulum)

| Run | Firmware / RF Config | Steps Completed | Faults (`M/G/P1/P2`) | On-Time Rate (`wl_miss`) | `pairs` (P2→P1) | `bundle` (G→P2) | 6-Link TX / `retry` / `macfail` | Steady-State Cart / Angle (last 24 steps) | Archived Dump |
|---|---|---:|---|---:|---:|---:|---|---|---|
| Run 1 | 5-hop, `10.50 ms`, `ch=10 pwr=78 rate=1` (pre-hardening) | 2,422 / 4,096 (survived 2 hand pushes to `-7.76°`) | `M` `wl_cmax=3` @ step 2423 | — | 89.4% | 0 | `macfail=0` | recovered to `-0.26°` in 200 ms | `run1_prehardening_m.hexbin` |
| Run 2 | 5-hop, `ch=1 pwr=64` + 4–6 ms retry / 3.5 ms `ackOnly` (abandoned) | 334 / 4,096 | `M` stop @ step 335 | — | 99.7% | 0 | `macfail=61`, `retry=391`, `ackOnly=1119` | proved `ch=1/pwr=64` + aggressive retry storm harmful | `run2_planb_ch1_m.hexbin` |
| **Run 3** | **5-hop, `bundle=0`, `10.50 ms`, `ch=10 pwr=78 rate=1` + 2-slot stash + `pairWait=8ms`** | **4,096 / 4,096 (81.92 s) PASS** | **0 / 0 / 0 / 0** | `97.17%` (`116`) | `4095/4096` (99.98%) | `0/4094` (0%) | `53,649` / `11` / **`0`** | `-2.29..-1.95 mm` / `-0.074°..+0.007°` | `run3_pass_5hop_m.hexbin` |
| **Run 4** | **4-hop (`READY1` elided), `BundleWaitUs=250 µs`, `10.85 ms`, `ch=10 pwr=78 rate=1`** | **4,096 / 4,096 (81.92 s) PASS** | **0 / 0 / 0 / 0** | **`99.49%` (`21`)** | **`4096/4096` (100.00%)** | **`4094/4094` (100.00%)** | `46,844` / `9` / **`0`** | `-1.95..-1.63 mm` / `-0.013°..+0.074°` | `run4_pass_4hop_m.hexbin` |
| **Run 5** | **4-hop (`READY1` elided), `BundleWaitUs=250 µs`, `10.85 ms`, `ch=10 pwr=78 rate=1`** | **4,096 / 4,096 (81.92 s) PASS** | **0 / 0 / 0 / 0** | **`99.54%` (`19`)** | **`4095/4096` (99.98%)** | **`4094/4094` (100.00%)** | `45,150` / `6` / `0`* | `-1.19..-0.87 mm` / `-0.034°..+0.067°` | `run5_pass_4hop_m.hexbin` |

\*In Run 5, `G→P1/P2` had `macfail=0`; `P1/P2` recorded `15/19` pre-session `macfail` during staggered manual reset `JOIN` before `G` booted, and `retry=0` on `P1→G` and `P2→G` throughout the 4,096-step run.

## 2. Latency Distribution Shift (`wl_hist`, 4,096 steps)

| Bucket (ms) | Run 3 (5-hop, `bundle=0`, `10.50 ms`) | Run 4 (4-hop, `bundle=250 µs`, `10.85 ms`) | Run 5 (4-hop, `bundle=250 µs`, `10.85 ms`) |
|---|---:|---:|---:|
| `< 3.0` | 949 (23.2%) | **2,523 (61.6%)** | **1,757 (42.9%)** |
| `3.0–5.0` | 1,663 (40.6%) | 1,054 (25.7%) | 1,531 (37.4%) |
| `5.0–7.0` | 879 (21.5%) | 308 (7.5%) | 563 (13.7%) |
| `7.0–9.0` | 377 (9.2%) | 134 (3.3%) | 171 (4.2%) |
| `9.0–10.5` | 112 (2.7%) | 54 (1.3%) | 46 (1.1%) |
| `10.5–11.5` | 42 | 13 (`checked_us=10,629 µs`) | 14 (`checked_us=10,823 µs`, 9 rescued) |
| `11.5–12.5` | 34 | 3 | 5 |
| `12.5–15.0` | 27 | 3 | 6 |
| `15.0–20.0` | 12 | 3 | 2 |
| `>= 20.0` | 1 (`23.16 ms`) | 1 (`22.07 ms`) | 1 (`20.55 ms`) |

All three PASS runs kept exact `min_iv = max_iv = 20,000 µs`, `max_boundary_us = 11,106 µs`, `max_ack_us = 11,336 µs`, `wl_cmax = 2`, `wl_stash = 1`, `resent = 0`, `ref_emp = 0`.

## 3. Active Multi-Channel & Multi-Rate RF Probe (`probe_rf.py`)

- **Stage 1** (`ch=1..13`, `300` rounds/ch, `gap=10 ms`, `pwr=78`, `rate=1 MCS4_LGI`): `ch=2` lost `96/300`; `ch=6` (`-26 dBm` local AP) had `23` `>10 ms` spikes; `ch=1/11/13` had `p99 = 10.9–14.5 ms`. Cleanest valley: `ch=10`, `ch=9`, `ch=8` (all `lost=0, mf=0, >10ms=0`).
- **Stage 2** (`ch=10, 9, 8` × 8 rates × `300` rounds): `rate=0 (MCS7_LGI 65M)` triggered `macfail` on all three channels.
- **Interleaved Runoff** (2 × 400 = `800` rounds / `3,200` air frames per finalist): `ch=9` suffered bursty adjacent-channel interference in Round 2 (`40–121/400` lost), whereas **`ch=10, rate=1 (MCS4_LGI 39M), pwr=78`** remained `0` lost and `0` `macfail` across all 1,100 probe rounds (`4,400` air frames, `avg p50 = 0.99 ms`, `avg p99 = 7.59 ms`, `worst max = 10.64 ms`).
