# U-Boot script for the GX6605S, /boot/boot.scr on the root partition:
#   mkimage -A csky -O linux -T script -C none -n "GX6605S boot" -d boot.cmd boot.scr
# U-Boot's usbboot runs the first /boot/boot.scr it finds on the USB stick's
# partitions 1-4 and sets ${bootpart} to that partition; kernel, device
# tree and root file system all come from it.
# /boot/uEnv.txt (optional; name=value lines) overrides the defaults below,
# e.g. bootkernel=/boot/uImage.prev (another kernel) or
# bootargs_extra=init=/sbin/init-busybox (more kernel arguments).
setenv bootkernel /boot/uImage
setenv bootfdt /boot/gx6605s.dtb
setenv bootargs_extra
if load usb 0:${bootpart} ${fdt_addr_r} /boot/uEnv.txt; then env import -t ${fdt_addr_r} ${filesize}; fi
load usb 0:${bootpart} ${kernel_addr_r} ${bootkernel} && load usb 0:${bootpart} ${fdt_addr_r} ${bootfdt} && setenv bootargs "console=tty0 console=ttyS0,115200 earlycon root=/dev/sda${bootpart} rootfstype=ext4 rw rootwait ${bootargs_extra}" && bootm ${kernel_addr_r} - ${fdt_addr_r}
