/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Header for Exynos PMU Driver support
 */

#ifndef __LINUX_SOC_EXYNOS_PMU_H
#define __LINUX_SOC_EXYNOS_PMU_H

struct regmap;
struct device_node;

enum sys_powerdown {
	SYS_AFTR,
	SYS_LPA,
	SYS_SLEEP,
	NUM_SYS_POWERDOWN,
};

extern void exynos_sys_powerdown_conf(enum sys_powerdown mode);
#ifdef CONFIG_EXYNOS_PMU
struct regmap *exynos_get_pmu_regmap(void);
struct regmap *exynos_get_pmu_regmap_by_phandle(struct device_node *np,
						const char *propname);
#else
static inline struct regmap *exynos_get_pmu_regmap(void)
{
	return ERR_PTR(-ENODEV);
}

static inline struct regmap *exynos_get_pmu_regmap_by_phandle(struct device_node *np,
							      const char *propname)
{
	return ERR_PTR(-ENODEV);
}
#endif

#ifdef CONFIG_EXYNOS9820_SLEEP
u32 exynos9820_sleep_release_pads(u32 mask);
bool exynos9820_pcie_consume_perst(void);
void exynos9820_pcie_request_wl_reset(void);
int exynos9820_pcie_runtime_reset(void);
void exynos9820_sleep_defer_ms(unsigned int ms);
void max77705_usbc_route_usb(void);
#else
static inline u32 exynos9820_sleep_release_pads(u32 mask)
{
	return 0;
}
static inline bool exynos9820_pcie_consume_perst(void)
{
	return false;
}
static inline void exynos9820_pcie_request_wl_reset(void)
{
}
static inline int exynos9820_pcie_runtime_reset(void)
{
	return -ENODEV;
}
static inline void exynos9820_sleep_defer_ms(unsigned int ms)
{
}
static inline void max77705_usbc_route_usb(void)
{
}
#endif

#endif /* __LINUX_SOC_EXYNOS_PMU_H */
