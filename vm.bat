@echo off
rem Boots the QNX 8.0 x86_64 VM in QEMU (software emulation, no hypervisor).
rem Usage: vm.bat            normal boot
rem        vm.bat icount     deterministic virtual clock; runs FAST when idle
rem        vm.bat paced      EXPERIMENTAL, not used: the guest lags behind real time
rem                          and host timer noise returns when the guest is idle
rem To quit QEMU: press Ctrl+A, release, then press X.
rem Disk: output/disk-qemu is the raw (flat) disk image and is booted directly with format=raw. output/disk-qemu.vmdk is only a small
rem text descriptor that points at it. In our setup QEMU rewrote that descriptor on every boot and added a line each time; after about 20 boots
rem it was truncated and the guest could no longer mount its filesystems. Booting the raw file avoids touching the descriptor at all.
rem Before quitting, run "sync" at the guest # prompt (it flushes the filesystem; Ctrl+A X stops QEMU without a clean shutdown).
rem Port forwarding: localhost:2222 -> VM port 22 (SSH)
rem                  localhost:8080 -> VM port 8080 (telemetry web server)
set VMDIR=D:\qnximg
set QEMU_DIR=D:\qemu

set PATH=%QEMU_DIR%;%PATH%
cd /d "%VMDIR%" || exit /b 1
set EXTRA=
if /i "%1"=="icount" set EXTRA=-icount shift=0,sleep=off
if /i "%1"=="paced" set EXTRA=-icount shift=0,sleep=on,align=on
qemu-system-x86_64 -accel tcg -smp 1 -cpu max -m 1G %EXTRA% -drive file=output/disk-qemu,format=raw,if=ide,id=drv0 -kernel output/ifs.bin -nographic -serial mon:stdio -netdev user,id=n0,hostfwd=tcp::2222-:22,hostfwd=tcp::8080-:8080 -device virtio-net-pci,netdev=n0
