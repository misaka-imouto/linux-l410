// SPDX-License-Identifier: GPL-2.0
/*
 * Huawei Qingyun L410 board / production-batch profile selection.
 *
 * The vendor device tree does not reliably identify every production batch:
 * the WDU0 and WDU0B boards share most of their DMI data and firmware tree,
 * but wire the fingerprint reset line differently (WDU0: legacy GPIO 199,
 * active high; WDU0B: legacy GPIO 281, active low).  Toggling the wrong line
 * is not safe on every board, so select a profile from firmware-visible
 * board identification instead of probing GPIOs or hardcoding one batch in
 * the shared device tree.
 *
 * Unknown boards intentionally get no overrides: their drivers fall back to
 * the firmware device tree values.  A user can force a profile for testing
 * with l410.board=<name>.
 */

#include <linux/dmi.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include <linux/soc/hisilicon/l410-board.h>

#define L410_FORCED_BOARD_LEN	24

static const struct l410_board_profile l410_profiles[] = {
	{
		.name = "wdu0",
		.dmi_product = "L410 KLVU-WDU0",
		.fp_reset_valid = true,
		.fp_reset_gpio = 199,	/* gpio24 line 7, fa8ac000 */
		.fp_reset_active_low = false,
	},
	{
		.name = "wdu0b",
		.dmi_product = "L410 KLVU-WDU0B",
		.fp_reset_valid = true,
		.fp_reset_gpio = 281,	/* gpio35 line 1, fa8b7000 */
		.fp_reset_active_low = true,
	},
};

static const struct l410_board_profile l410_unknown_profile = {
	.name = "unknown",
};

static const struct l410_board_profile *l410_board = &l410_unknown_profile;
static char l410_forced_board[L410_FORCED_BOARD_LEN];
static struct kobject *l410_board_kobj;

static int __init l410_board_forced(char *str)
{
	strscpy(l410_forced_board, str, sizeof(l410_forced_board));
	return 1;
}
__setup("l410.board=", l410_board_forced);

static const struct l410_board_profile *l410_board_match(void)
{
	const char *product;
	int i;

	if (l410_forced_board[0]) {
		for (i = 0; i < ARRAY_SIZE(l410_profiles); i++) {
			if (!strcmp(l410_profiles[i].name, l410_forced_board))
				return &l410_profiles[i];
		}
		pr_warn("l410-board: unknown forced profile '%s'\n",
			l410_forced_board);
		return &l410_unknown_profile;
	}

	product = dmi_get_system_info(DMI_PRODUCT_NAME);
	if (!product)
		return &l410_unknown_profile;

	for (i = 0; i < ARRAY_SIZE(l410_profiles); i++) {
		if (!strcmp(product, l410_profiles[i].dmi_product))
			return &l410_profiles[i];
	}

	return &l410_unknown_profile;
}

const struct l410_board_profile *l410_board_get(void)
{
	return l410_board;
}
EXPORT_SYMBOL_GPL(l410_board_get);

static ssize_t name_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	return sysfs_emit(buf, "%s\n", l410_board->name);
}

static ssize_t fp_reset_gpio_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	if (!l410_board->fp_reset_valid)
		return sysfs_emit(buf, "none\n");
	return sysfs_emit(buf, "%u\n", l410_board->fp_reset_gpio);
}

static ssize_t fp_reset_active_low_show(struct kobject *kobj,
					struct kobj_attribute *attr, char *buf)
{
	if (!l410_board->fp_reset_valid)
		return sysfs_emit(buf, "none\n");
	return sysfs_emit(buf, "%u\n", l410_board->fp_reset_active_low);
}

static struct kobj_attribute name_attr = __ATTR_RO(name);
static struct kobj_attribute fp_reset_gpio_attr =
	__ATTR_RO(fp_reset_gpio);
static struct kobj_attribute fp_reset_active_low_attr =
	__ATTR_RO(fp_reset_active_low);

static struct attribute *l410_board_attrs[] = {
	&name_attr.attr,
	&fp_reset_gpio_attr.attr,
	&fp_reset_active_low_attr.attr,
	NULL
};

static const struct attribute_group l410_board_group = {
	.attrs = l410_board_attrs,
};

static int __init l410_board_init(void)
{
	const struct l410_board_profile *matched;

	matched = l410_board_match();
	if (matched == &l410_unknown_profile)
		pr_warn("l410-board: no known board profile for DMI product '%s'\n",
			dmi_get_system_info(DMI_PRODUCT_NAME) ?: "?");
	else
		l410_board = matched;

	l410_board_kobj = kobject_create_and_add("l410_board", kernel_kobj);
	if (l410_board_kobj) {
		if (sysfs_create_group(l410_board_kobj, &l410_board_group)) {
			kobject_put(l410_board_kobj);
			l410_board_kobj = NULL;
		}
	}

	pr_info("l410-board: profile %s\n", l410_board->name);
	return 0;
}
subsys_initcall(l410_board_init);
