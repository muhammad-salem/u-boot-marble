/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef _UFS_H
#define _UFS_H

struct udevice;

/**
 * ufs_probe() - initialize all devices in the UFS uclass
 *
 * Return: 0 if Ok, -ve on error
 */
int ufs_probe(void);

/**
 * ufs_probe_dev() - initialize a particular device in the UFS uclass
 *
 * @index: index in the uclass sequence
 *
 * Return: 0 if successfully probed, -ve on error
 */
int ufs_probe_dev(int index);

/**
 * ufs_get_boot_lun() - read the UFS boot logical unit selection
 *
 * @boot_lun: place to store the selected boot logical unit
 *
 * Return: 0 on success, -ve on error
 */
int ufs_get_boot_lun(unsigned int *boot_lun);

/**
 * ufs_set_boot_lun() - select the UFS boot logical unit
 *
 * @boot_lun: boot logical unit (0 disables boot, 1 selects LU A, 2 selects LU B)
 *
 * Return: 0 on success, -ve on error
 */
int ufs_set_boot_lun(unsigned int boot_lun);

#endif
