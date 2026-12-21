# Profile 52 S2

Build the `Live52RT07Retry` target in `Gateway/G.uvprojx`, `P1/P1.uvprojx`, `P2/P2.uvprojx`, and `motor/USER/M.uvprojx` with ARM Compiler 5.06 update 6, `-O1`. The profile uses transport ID `0x52544D31`, a 20 ms period and 4,096 rounds. The gateway preloads two groups and uses the four-slot material window. The baseline enables one bounded measurement retry with link mask 7. Run `python tools/build_live52.py` to build all four boards.

The published G, P1 and P2 `Live52RT07Retry` targets select `IP570_PUBLIC_CORRECTION_TEST_SEED=1`. They can be rebuilt from the checkout using the public regression fixture. For private provisioning, use the same matched seed across G, P1 and P2 via `IP570_PRIVATE_CORRECTION_SEED_HEADER`, or remove the public-seed define and supply the local ignored `Gateway/PROTOCOL/drive_correction_private.h`. Flash the public builds as a matched four-board set.

[Four-board build artifacts and SHA-256 manifest](../firmware/live52-rt07-retry/README.md)
