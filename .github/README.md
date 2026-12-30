# Linux for the Modecom FreeTAB 8001 3G+

A development tree for the MediaTek MT8377 (MT6577) in this tablet: two Cortex-A9
cores, 1 GiB of RAM and a PowerVR SGX531 GPU. It is linux-next 20261218 with
the tablet's drivers and device tree on top.

The history shows how the work happened. It has fixes on top of fixes, so don't
send these commits upstream as they are. Clean series will come separately.

## What works

| | |
| --- | --- |
| Works | both CPUs, frequency scaling, eMMC, microSD reads, USB gadget console, panel and backlight, touch, keys, RTC, battery and charging, suspend, speakers, microphone, accelerometer, magnetometer, Wi-Fi |
| In development | OpenGL ES 2.0 on the GPU, off by default |
| Not working yet | power-off, USB host, Bluetooth, GNSS, cellular data, headphone jack, cameras |

Checked on one tablet only.

## Build

```sh
make ARCH=arm LLVM=1 freetab8001_defconfig
make ARCH=arm LLVM=1 zImage mediatek/mt8377-modecom-freetab8001.dtb
```

The `zImage` is an EFI program. It is started by
[this U-Boot](https://github.com/minorum/u-boot/tree/mainlining/modecom-mt6577), not
by the vendor's boot loader. Start it from RAM first, and back up the eMMC before
you write anything to it: calibration data on it can't be replaced.

Wi-Fi needs two files that aren't here, from the tablet's own Android system:
`mediatek/WIFI_RAM_CODE_MT6628` and `mediatek/mt6628-nvram.bin`.

## GPU

`drivers/gpu/drm/powervr_sgx` is a copy of the driver from
[powervr_sgx](https://github.com/The1TrueJoe/powervr_sgx). Send GPU changes there. The
Mesa driver and the GPU's open microkernel are also built from that repository.

The SGX531 can't keep GPU clients apart in memory: any program that can open the
render node can read and change what others draw. The driver therefore leaves it off
until the command line has:

```
powervr_sgx.sgx531=1 powervr_sgx.allow_unisolated=1
```
