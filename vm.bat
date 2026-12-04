@echo off
rem Boots the QNX 8.0 x86_64 VM in QEMU (software emulation, no hypervisor).
rem Usage: vm.bat            normal boot
rem        vm.bat icount     deterministic virtual clock; runs FAST when idle
rem        vm.bat paced      EXPERIMENTAL, not used: the guest lags behind real time
rem                          and host timer noise returns when the guest is idle
rem To quit QEMU: press Ctrl+A, release, then press X.
rem The raw disk file is booted directly: QEMU rewrites the small .vmdk descriptor on every boot and, after about 20 boots,
rem corrupts it (the VM then fails to mount its filesystems). At the guest # prompt run "sync" before quitting QEMU (there is no poweroff command on this image).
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
