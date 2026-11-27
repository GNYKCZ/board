# Profile 52 S2

Build the `Live52` target in `Gateway/G.uvprojx`, `P1/P1.uvprojx`, `P2/P2.uvprojx`, and `motor/USER/M.uvprojx` with ARM Compiler 5.06 update 6, `-O1`. The profile uses transport ID `0x49504452`, a 20 ms period and 4,096 rounds. The gateway preloads two groups and uses the four-slot material window. The Live52 targets are the production-path S2 baseline of this experiment, with inventory instrumentation disabled.

The gateway build requires the matching local `Gateway/PROTOCOL/drive_correction_private.h` provisioning header. Supply it separately. The repository ignores it.
