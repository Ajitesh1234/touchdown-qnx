@echo off
rem Boots the QNX 8.0 x86_64 VM in QEMU (software emulation, no hypervisor).
rem Usage: vm.bat            normal boot
rem        vm.bat icount     boot with QEMU's deterministic virtual clock
rem To quit QEMU: press Ctrl+A, release, then press X.
rem SSH forwarding: localhost:2222 -> VM port 22
set VMDIR=D:\qnximg
set QEMU_DIR=D:\qemu

set PATH=%QEMU_DIR%;%PATH%
cd /d "%VMDIR%" || exit /b 1
set EXTRA=
if /i "%1"=="icount" set EXTRA=-icount shift=0,sleep=off
qemu-system-x86_64 -accel tcg -smp 1 -cpu max -m 1G %EXTRA% -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 -kernel output/ifs.bin -nographic -serial mon:stdio -netdev user,id=n0,hostfwd=tcp::2222-:22 -device virtio-net-pci,netdev=n0
