# Timing results: real-time priority vs. default priority on QNX 8.0

Educational reference only. Not a certified safety system.

## What was measured

`src/jitter.c` runs a 1 kHz periodic loop. A QNX timer (`timer_create`) delivers a
pulse (`SIGEV_PULSE_INIT`) to a channel (`ChannelCreate`, `ConnectAttach`); the loop
blocks in `MsgReceivePulse` and timestamps each wake-up. Jitter is
`|measured interval - 1 ms|`. A "deadline miss" is jitter greater than half a period.
Optional CPU-hog threads at default priority compete for the CPU.

## Setup

- Host: Windows, QNX Software Development Platform 8.0 (`qcc`, target `gcc_ntox86_64`)
- Target: QNX 8.0 x86_64 image built with `mkqnximage`, run in QEMU 11.1.0
- QEMU: software emulation (`-accel tcg`), 1 CPU, 1 GB RAM
- Clock: `-icount shift=0,sleep=off` (virtual clock driven by instruction count)
- Commands: `build.bat jitter`, `deploy.bat jitter`, `vm.bat icount`, then in the VM
  `/tmp/jitter 1000 5 rt 0`, `/tmp/jitter 1000 5 normal 2`, `/tmp/jitter 1000 5 rt 2`

## Results (1000 Hz, 5 s, 4,899 samples after warm-up)

| Run | Loop thread | Avg jitter | p99 | Max | Misses |
|---|---|---|---|---|---|
| Real-time, no load | FIFO, priority 50 | 0.0 us | 1.0 us | 1.5 us | 0 |
| Real-time, 2 CPU hogs | FIFO, priority 50 | 0.0 us | 1.0 us | 1.5 us | 0 |
| Normal, 2 CPU hogs | RR, priority 10 | 1750.3 us | 6994.0 us | 14993.6 us | 4899 |

Priority values are printed by the program itself (`loop thread: policy=... priority=...`).

## How to read these numbers

- They are virtual-time measurements inside an emulator. They show how the QNX
  scheduler treats a real-time-priority thread versus default-priority threads.
  They are not hardware latency figures.
- Single runs on one laptop so far; repeat before quoting.

## Findings along the way

1. **Host timer noise.** With QEMU on Windows using the host clock, a requested
   1 kHz loop effectively ran at about 80 to 200 Hz with millisecond jitter, and
   real-time priority made no visible difference. Holding the Windows timer at 1 ms
   helped only partly. The `-icount` virtual clock removed that noise.
2. **Priority was silently lost on pulse receipt.** `pidin` showed the loop thread at
   priority 10 although 50 had been requested, so real-time and normal runs were
   identical under load. Creating the channel with `_NTO_CHF_FIXED_PRIORITY` and
   giving the pulse an explicit priority fixed it. The program now prints the
   priority it actually ran at.
3. **Networking in this setup.** SSH needed `Ciphers=aes128-ctr` and
   `MACs=hmac-sha2-256` to avoid a "Corrupted MAC" error, and SSH connections dropped
   in `-icount` mode. Files are copied in a normal boot, tests run in `-icount` mode.
