/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Huawei Qingyun L410 board / production-batch profiles.
 *
 * The firmware device tree is shared between production batches whose
 * non-probeable wiring differs (e.g. the fingerprint reset line).  Keep
 * those differences in a board profile selected from DMI instead of
 * hardcoding one batch in the common DT fixups or in individual drivers.
 */
#ifndef __LINUX_SOC_HISILICON_L410_BOARD_H
#define __LINUX_SOC_HISILICON_L410_BOARD_H

#include <linux/types.h>

struct l410_board_profile {
	const char *name;
	const char *dmi_product;
	bool fp_reset_valid;
	u32 fp_reset_gpio;		/* vendor legacy number: bank * 8 + line */
	bool fp_reset_active_low;
};

#if IS_ENABLED(CONFIG_L410_BOARD)
const struct l410_board_profile *l410_board_get(void);
#else
static inline const struct l410_board_profile *l410_board_get(void)
{
	return NULL;
}
#endif

#endif /* __LINUX_SOC_HISILICON_L410_BOARD_H */
