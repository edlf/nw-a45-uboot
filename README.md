# Custom uboot with fastboot for NW-A45

## What is it?
Simple uboot port to the NW-A45, hold volume down then power up for a menu.
Makes it easy to flash custom firmwares.
Also supports the fetch command to dump partitions.

![Uboot menu](images/walkman.jpg)

## Flash
To flash this you need MTKClient. Make sure you do a full backup first.
You might need root to flash this if your pc doesnt recongize the walkman.

```
./mtk.py wo 34734080 393216 u-boot-walkman-fastboot.img --parttype user
```
