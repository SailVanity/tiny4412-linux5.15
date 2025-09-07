#!/bin/bash
sudo umount /dev/mmcblk0p1
sudo mount /dev/mmcblk0p1 /home/fany/tiny4412_workspace/boot
sudo rm /home/fany/tiny4412_workspace/boot/zImage
sudo cp ./arch/arm/boot/zImage /home/fany/tiny4412_workspace/boot
sudo rm /home/fany/tiny4412_workspace/boot/exynos4412-tiny4412.dtb
sudo cp ./arch/arm/boot/dts/exynos4412-tiny4412.dtb /home/fany/tiny4412_workspace/boot
sudo sync
sudo umount /dev/mmcblk0p1

sudo umount /dev/mmcblk0p2
sudo mount /dev/mmcblk0p2 /home/fany/tiny4412_workspace/rootfs
sudo make ARCH=arm CROSS_COMPILE=arm-none-linux-gnueabihf- INSTALL_MOD_PATH=/home/fany/tiny4412_workspace/rootfs modules_install
sync
sudo umount /dev/mmcblk0p2
