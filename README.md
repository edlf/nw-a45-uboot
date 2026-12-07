# Custom u-boot with fastboot for NW-A45

## What is it?
Simple u-boot port to the NW-A45, hold volume down then power for the u-boot menu.
Makes it easy to flash custom firmwares.
Also supports the fetch command to dump partitions.

![Uboot menu](images/walkman.jpg)


## Flash
To flash this the first time you need MTKClient. Make sure you do a full backup first.
You might need root to flash this if your PC doesn't recognize the Walkman.

```
./mtk.py wo 34734080 393216 u-boot-walkman-fastboot.img --parttype user
```
