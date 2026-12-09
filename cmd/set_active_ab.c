// SPDX-License-Identifier: GPL-2.0+
#include <blk.h>
#include <command.h>
#include <malloc.h>
#include <memalign.h>
#include <part.h>
#include <part_efi.h>
#include <scsi.h>
#include <ufs.h>
#include <vsprintf.h>
#include <asm/byteorder.h>
#include <u-boot/crc.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/string.h>

#define MAX_SCSI_DEVICES	16
#define MAX_SLOT_GPTS		MAX_SCSI_DEVICES
#define QCOM_SLOT_ACTIVE_BIT	BIT_ULL(50)
#define QCOM_SLOT_ATTR_MASK	(0xffULL << 48)
#define QCOM_SLOT_ACTIVE_ATTR	(0x3fULL << 48)

struct slot_gpt {
	int devnum;
	struct blk_desc *desc;
	gpt_header *primary;
	gpt_header *backup;
	gpt_entry *primary_entries;
	gpt_entry *backup_entries;
	u32 entry_count;
	u32 entry_size;
	size_t entry_bytes;
	size_t padded_bytes;
	ulong entry_blocks;
	bool modified;
};

struct slot_entry {
	struct slot_gpt *gpt;
	u32 index;
};

static void get_entry_name(const gpt_entry *entry, char *name)
{
	int i;

	for (i = 0; i < 36; i++)
		name[i] = (char)le16_to_cpu(entry->partition_name[i]);
	name[36] = '\0';
}

static void free_slot_gpt(struct slot_gpt *gpt)
{
	free(gpt->primary_entries);
	free(gpt->backup_entries);
	free(gpt->primary);
	free(gpt->backup);
	memset(gpt, 0, sizeof(*gpt));
}

static int validate_header_crc(gpt_header *header, u32 block_size)
{
	u32 header_size = le32_to_cpu(header->header_size);
	u32 expected_crc = le32_to_cpu(header->header_crc32);
	u32 calc_crc;

	if (header_size < sizeof(*header) || header_size > block_size)
		return -EINVAL;

	header->header_crc32 = 0;
	calc_crc = crc32(0, (unsigned char *)header, header_size);
	header->header_crc32 = cpu_to_le32(expected_crc);

	return calc_crc == expected_crc ? 0 : -EBADMSG;
}

static int load_slot_gpt(int devnum, struct slot_gpt *gpt)
{
	u32 calc_crc;
	u64 backup_lba;
	u64 backup_entries_lba;

	memset(gpt, 0, sizeof(*gpt));
	gpt->desc = blk_get_dev("scsi", devnum);
	if (!gpt->desc)
		return 1;
	gpt->devnum = devnum;

	if (gpt->desc->blksz < sizeof(gpt_header) || gpt->desc->lba < 2)
		return -EINVAL;

	gpt->primary = memalign(ARCH_DMA_MINALIGN, gpt->desc->blksz);
	gpt->backup = memalign(ARCH_DMA_MINALIGN, gpt->desc->blksz);
	if (!gpt->primary || !gpt->backup)
		goto err_nomem;

	if (blk_dread(gpt->desc, 1, 1, gpt->primary) != 1)
		goto err_io;
	if (le64_to_cpu(gpt->primary->signature) != GPT_HEADER_SIGNATURE_UBOOT) {
		free_slot_gpt(gpt);
		return 1;
	}
	if (validate_header_crc(gpt->primary, gpt->desc->blksz))
		goto err_gpt;

	gpt->entry_count = le32_to_cpu(gpt->primary->num_partition_entries);
	gpt->entry_size = le32_to_cpu(gpt->primary->sizeof_partition_entry);
	if (!gpt->entry_count || gpt->entry_count > 4096 ||
	    gpt->entry_size != sizeof(gpt_entry) ||
	    gpt->entry_count > SIZE_MAX / gpt->entry_size)
		goto err_gpt;

	gpt->entry_bytes = (size_t)gpt->entry_count * gpt->entry_size;
	gpt->padded_bytes = PAD_TO_BLOCKSIZE(gpt->entry_bytes, gpt->desc);
	gpt->entry_blocks = gpt->padded_bytes / gpt->desc->blksz;
	gpt->primary_entries = memalign(ARCH_DMA_MINALIGN, gpt->padded_bytes);
	gpt->backup_entries = memalign(ARCH_DMA_MINALIGN, gpt->padded_bytes);
	if (!gpt->primary_entries || !gpt->backup_entries)
		goto err_nomem;

	if (blk_dread(gpt->desc,
		      le64_to_cpu(gpt->primary->partition_entry_lba),
		      gpt->entry_blocks, gpt->primary_entries) != gpt->entry_blocks)
		goto err_io;

	calc_crc = crc32(0, (unsigned char *)gpt->primary_entries,
			 gpt->entry_bytes);
	if (calc_crc != le32_to_cpu(gpt->primary->partition_entry_array_crc32))
		goto err_gpt;

	backup_lba = le64_to_cpu(gpt->primary->alternate_lba);
	if (backup_lba <= 1 || backup_lba >= gpt->desc->lba ||
	    blk_dread(gpt->desc, backup_lba, 1, gpt->backup) != 1)
		goto err_gpt;
	if (le64_to_cpu(gpt->backup->signature) != GPT_HEADER_SIGNATURE_UBOOT ||
	    validate_header_crc(gpt->backup, gpt->desc->blksz) ||
	    le32_to_cpu(gpt->backup->num_partition_entries) != gpt->entry_count ||
	    le32_to_cpu(gpt->backup->sizeof_partition_entry) != gpt->entry_size)
		goto err_gpt;

	backup_entries_lba = le64_to_cpu(gpt->backup->partition_entry_lba);
	if (blk_dread(gpt->desc, backup_entries_lba, gpt->entry_blocks,
		      gpt->backup_entries) != gpt->entry_blocks)
		goto err_io;

	calc_crc = crc32(0, (unsigned char *)gpt->backup_entries,
			 gpt->entry_bytes);
	if (calc_crc != le32_to_cpu(gpt->backup->partition_entry_array_crc32) ||
	    memcmp(gpt->primary_entries, gpt->backup_entries, gpt->entry_bytes))
		goto err_gpt;

	return 0;

err_nomem:
	free_slot_gpt(gpt);
	return -ENOMEM;
err_io:
	free_slot_gpt(gpt);
	return -EIO;
err_gpt:
	free_slot_gpt(gpt);
	return -EINVAL;
}

static int load_scsi_gpts(struct slot_gpt *gpts, int *gpt_count)
{
	int devnum, ret;

	ret = scsi_scan(false);
	if (ret) {
		printf("SCSI scan failed (%d)\n", ret);
		return ret;
	}

	*gpt_count = 0;
	for (devnum = 0; devnum < MAX_SCSI_DEVICES; devnum++) {
		ret = load_slot_gpt(devnum, &gpts[*gpt_count]);
		if (ret == 1)
			continue;
		if (ret < 0) {
			printf("SCSI device %d: could not read a valid GPT (%d)\n",
			       devnum, ret);
			return ret;
		}
		(*gpt_count)++;
	}

	if (!*gpt_count) {
		printf("No readable SCSI GPTs found\n");
		return -ENODEV;
	}

	return 0;
}

static int find_partition(struct slot_gpt *gpts, int gpt_count,
			  const char *name, struct slot_entry *entry)
{
	int i, j, matches = 0;

	for (i = 0; i < gpt_count; i++) {
		for (j = 0; j < gpts[i].entry_count; j++) {
			char entry_name[37];

			get_entry_name(&gpts[i].primary_entries[j], entry_name);
			if (strcmp(entry_name, name))
				continue;

			entry->gpt = &gpts[i];
			entry->index = j;
			matches++;
		}
	}

	if (matches > 1)
		return -EEXIST;

	return matches ? 0 : -ENOENT;
}

static int find_pair(struct slot_gpt *gpts, int gpt_count, const char *base,
		     struct slot_entry *entry_a, struct slot_entry *entry_b)
{
	char name_a[37], name_b[37];
	int len, ret;

	len = snprintf(name_a, sizeof(name_a), "%s_a", base);
	if (len < 0 || len >= sizeof(name_a))
		return -ENAMETOOLONG;
	len = snprintf(name_b, sizeof(name_b), "%s_b", base);
	if (len < 0 || len >= sizeof(name_b))
		return -ENAMETOOLONG;

	ret = find_partition(gpts, gpt_count, name_a, entry_a);
	if (ret)
		return ret;

	return find_partition(gpts, gpt_count, name_b, entry_b);
}

static bool entry_slot_active(const gpt_entry *entry)
{
	return le64_to_cpu(entry->attributes.raw) & QCOM_SLOT_ACTIVE_BIT;
}

static void update_slot_entry(struct slot_entry *ref,
			      const efi_guid_t *type_guid, bool active)
{
	struct slot_gpt *gpt = ref->gpt;
	gpt_entry *entry = &gpt->primary_entries[ref->index];
	gpt_entry *backup_entry = &gpt->backup_entries[ref->index];
	u64 attrs = le64_to_cpu(entry->attributes.raw);
	u64 backup_attrs = le64_to_cpu(backup_entry->attributes.raw);
	u64 new_attrs;
	u64 new_backup_attrs;
	bool changed;

	if (active)
		new_attrs = (attrs & ~QCOM_SLOT_ATTR_MASK) |
			    QCOM_SLOT_ACTIVE_ATTR;
	else
		new_attrs = attrs & ~QCOM_SLOT_ACTIVE_BIT;

	if (active)
		new_backup_attrs = (backup_attrs & ~QCOM_SLOT_ATTR_MASK) |
				   QCOM_SLOT_ACTIVE_ATTR;
	else
		new_backup_attrs = backup_attrs & ~QCOM_SLOT_ACTIVE_BIT;

	changed = memcmp(&entry->partition_type_guid, type_guid,
			 sizeof(*type_guid)) ||
		  attrs != new_attrs ||
		  memcmp(&backup_entry->partition_type_guid, type_guid,
			 sizeof(*type_guid)) ||
		  backup_attrs != new_backup_attrs;
	if (!changed)
		return;

	memcpy(&entry->partition_type_guid, type_guid, sizeof(*type_guid));
	memcpy(&backup_entry->partition_type_guid, type_guid, sizeof(*type_guid));
	entry->attributes.raw = cpu_to_le64(new_attrs);
	backup_entry->attributes.raw = cpu_to_le64(new_backup_attrs);
	gpt->modified = true;
}

static int update_pair(struct slot_entry *entry_a, struct slot_entry *entry_b,
		       int current_slot, int target_slot)
{
	gpt_entry *a = &entry_a->gpt->primary_entries[entry_a->index];
	gpt_entry *b = &entry_b->gpt->primary_entries[entry_b->index];
	efi_guid_t active_guid, inactive_guid;
	bool a_active = entry_slot_active(a);
	bool b_active = entry_slot_active(b);

	if (a_active)
		memcpy(&active_guid, &a->partition_type_guid, sizeof(active_guid));
	else if (b_active || current_slot == 1)
		memcpy(&active_guid, &b->partition_type_guid, sizeof(active_guid));
	else
		memcpy(&active_guid, &a->partition_type_guid, sizeof(active_guid));

	if (a_active)
		memcpy(&inactive_guid, &b->partition_type_guid,
		       sizeof(inactive_guid));
	else if (b_active || current_slot == 1)
		memcpy(&inactive_guid, &a->partition_type_guid,
		       sizeof(inactive_guid));
	else
		memcpy(&inactive_guid, &b->partition_type_guid,
		       sizeof(inactive_guid));

	if (!target_slot) {
		update_slot_entry(entry_a, &active_guid, true);
		update_slot_entry(entry_b, &inactive_guid, false);
	} else {
		update_slot_entry(entry_a, &inactive_guid, false);
		update_slot_entry(entry_b, &active_guid, true);
	}

	return 0;
}

static int get_current_slot(struct slot_gpt *gpts, int gpt_count)
{
	struct slot_entry entry_a, entry_b;
	gpt_entry *a, *b;
	bool a_active, b_active;
	int ret;

	ret = find_pair(gpts, gpt_count, "boot", &entry_a, &entry_b);
	if (ret) {
		printf("Required boot_a/boot_b pair not found\n");
		return ret;
	}

	a = &entry_a.gpt->primary_entries[entry_a.index];
	b = &entry_b.gpt->primary_entries[entry_b.index];
	a_active = entry_slot_active(a);
	b_active = entry_slot_active(b);
	if (a_active == b_active) {
		printf("boot_a/boot_b do not identify a unique active slot\n");
		return -EINVAL;
	}

	return a_active ? 0 : 1;
}

static int update_all_pairs(struct slot_gpt *gpts, int gpt_count,
			    int current_slot, int target_slot, int *pair_count)
{
	int i, j, ret;

	*pair_count = 0;
	for (i = 0; i < gpt_count; i++) {
		for (j = 0; j < gpts[i].entry_count; j++) {
			struct slot_entry entry_a = { .gpt = &gpts[i], .index = j };
			struct slot_entry entry_b;
			char name_a[37], name_b[37];
			int len;

			get_entry_name(&gpts[i].primary_entries[j], name_a);
			len = strlen(name_a);
			if (len < 3 || name_a[len - 2] != '_' ||
			    name_a[len - 1] != 'a' || !strcmp(name_a, "xbl_a"))
				continue;

			strcpy(name_b, name_a);
			name_b[len - 1] = 'b';
			ret = find_partition(gpts, gpt_count, name_b, &entry_b);
			if (ret == -ENOENT)
				continue;
			if (ret) {
				printf("Ambiguous A/B pair for %s\n", name_a);
				return ret;
			}

			update_pair(&entry_a, &entry_b, current_slot, target_slot);
			(*pair_count)++;
		}
	}

	if (!*pair_count)
		return -ENOENT;

	return 0;
}

static int verify_required_pairs(struct slot_gpt *gpts, int gpt_count)
{
	static const char * const required_pairs[] = {
		"boot", "dtbo", "vbmeta_system", "xbl_config",
		"multiimgqti", "multiimgoem",
	};
	struct slot_entry entry_a, entry_b;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(required_pairs); i++) {
		ret = find_pair(gpts, gpt_count, required_pairs[i],
				&entry_a, &entry_b);
		if (ret) {
			printf("Required A/B pair %s_a/%s_b not found\n",
			       required_pairs[i], required_pairs[i]);
			return ret;
		}
	}

	ret = find_pair(gpts, gpt_count, "xbl", &entry_a, &entry_b);
	if (ret) {
		printf("Required xbl_a/xbl_b pair not found\n");
		return ret;
	}

	return 0;
}

static void update_header_crc(gpt_header *header)
{
	u32 header_size = le32_to_cpu(header->header_size);
	u32 calc_crc;

	header->header_crc32 = 0;
	calc_crc = crc32(0, (unsigned char *)header, header_size);
	header->header_crc32 = cpu_to_le32(calc_crc);
}

static int commit_gpts(struct slot_gpt *gpts, int gpt_count)
{
	int i;

	for (i = 0; i < gpt_count; i++) {
		struct slot_gpt *gpt = &gpts[i];
		u32 calc_crc;

		if (!gpt->modified)
			continue;

		calc_crc = crc32(0, (unsigned char *)gpt->primary_entries,
				 gpt->entry_bytes);
		gpt->primary->partition_entry_array_crc32 = cpu_to_le32(calc_crc);
		gpt->backup->partition_entry_array_crc32 = cpu_to_le32(calc_crc);
		update_header_crc(gpt->primary);
		update_header_crc(gpt->backup);
	}

	for (i = 0; i < gpt_count; i++) {
		struct slot_gpt *gpt = &gpts[i];
		u64 backup_lba;
		u64 backup_entries_lba;

		if (!gpt->modified)
			continue;

		backup_lba = le64_to_cpu(gpt->primary->alternate_lba);
		backup_entries_lba =
			le64_to_cpu(gpt->backup->partition_entry_lba);
		if (blk_dwrite(gpt->desc, backup_entries_lba,
			       gpt->entry_blocks, gpt->backup_entries) !=
		    gpt->entry_blocks ||
		    blk_dwrite(gpt->desc, backup_lba, 1, gpt->backup) != 1 ||
		    blk_dwrite(gpt->desc,
			       le64_to_cpu(gpt->primary->partition_entry_lba),
			       gpt->entry_blocks, gpt->primary_entries) !=
		    gpt->entry_blocks ||
		    blk_dwrite(gpt->desc, 1, 1, gpt->primary) != 1) {
			printf("SCSI device %d: GPT write failed; metadata may be partially updated\n",
			       gpt->devnum);
			return -EIO;
		}

		printf("SCSI device %d: updated A/B GPT entries\n", gpt->devnum);
	}

	return 0;
}

int do_set_active_ab(struct cmd_tbl *cmdtp, int flag, int argc,
		     char *const argv[])
{
	struct slot_gpt gpts[MAX_SLOT_GPTS] = { 0 };
	unsigned int current_boot_lun, target_boot_lun;
	int current_slot, target_slot, gpt_count = 0, pair_count = 0;
	int i, ret;

	if (argc != 2 || strlen(argv[1]) != 1 ||
	    (argv[1][0] != 'a' && argv[1][0] != 'b'))
		return CMD_RET_USAGE;

	target_slot = argv[1][0] == 'b';
	target_boot_lun = target_slot ? 2 : 1;

	ret = load_scsi_gpts(gpts, &gpt_count);
	if (ret)
		goto out;

	ret = verify_required_pairs(gpts, gpt_count);
	if (ret)
		goto out;

	current_slot = get_current_slot(gpts, gpt_count);
	if (current_slot < 0) {
		ret = current_slot;
		goto out;
	}

	ret = update_all_pairs(gpts, gpt_count, current_slot, target_slot,
			       &pair_count);
	if (ret)
		goto out;

	ret = ufs_get_boot_lun(&current_boot_lun);
	if (ret) {
		printf("Could not read the UFS boot LUN (%d)\n", ret);
		goto out;
	}
	if (current_boot_lun != 1 && current_boot_lun != 2) {
		printf("Unsupported current UFS boot LUN %u\n", current_boot_lun);
		ret = -EINVAL;
		goto out;
	}
	if (current_boot_lun != current_slot + 1) {
		printf("GPT slot %c does not match UFS boot LUN %u; refusing to switch\n",
		       current_slot ? 'b' : 'a', current_boot_lun);
		ret = -EINVAL;
		goto out;
	}

	ret = commit_gpts(gpts, gpt_count);
	if (ret)
		goto out;

	ret = ufs_set_boot_lun(target_boot_lun);
	if (ret) {
		printf("GPTs updated, but switching UFS boot LUN to %u failed (%d)\n",
		       target_boot_lun, ret);
		goto out;
	}

	printf("Switched active slot from %c to %c; updated %d A/B pairs; UFS boot LUN %u\n",
	       current_slot ? 'b' : 'a', target_slot ? 'b' : 'a',
	       pair_count, target_boot_lun);
	ret = 0;

out:
	for (i = 0; i < gpt_count; i++)
		free_slot_gpt(&gpts[i]);

	return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(
	set_active_ab, 2, 0, do_set_active_ab,
	"Switch Qualcomm active A/B slot and UFS boot LUN",
	"<a|b> - set active boot slot"
);
