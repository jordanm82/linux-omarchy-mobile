/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * S2MPG15 register definitions derived from Google's GPL Samsung driver.
 * Copyright (C) 2022 Samsung Electronics
 */
#ifndef __LINUX_MFD_S2MPG15_H
#define __LINUX_MFD_S2MPG15_H

#define S2MPG15_COMMON_CHIPID		0x0b
#define S2MPG15_PMIC_L5S_CTRL		0x33
#define S2MPG15_PMIC_L7S_CTRL		0x35
#define S2MPG15_PMIC_L9S_CTRL		0x37
#define S2MPG15_PMIC_L10S_CTRL		0x38
#define S2MPG15_PMIC_L11S_CTRL		0x39
#define S2MPG15_PMIC_L12S_CTRL		0x3a
#define S2MPG15_PMIC_L15S_CTRL		0x3d
#define S2MPG15_PMIC_L22S_CTRL		0x44

/* GPIO registers (ACPM access type 0x0c) */
#define S2MPG15_GPIO_STATUS0		0x06
#define S2MPG15_GPIO_STATUS1		0x07
#define S2MPG15_GPIO_0_SET		0x08
#define S2MPG15_GPIO_NUM		10
#define S2MPG15_GPIO_9_SET		(S2MPG15_GPIO_0_SET + S2MPG15_GPIO_NUM - 1)

#endif /* __LINUX_MFD_S2MPG15_H */
