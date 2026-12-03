// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 battery charger: USB-C input current limit tracking,
 * temperature-guarded step charging, charge inhibit, and USB OTG VBUS.
 *
 * Without temp_guard enabled (the default), the charger keeps the
 * bootloader's safe float voltage and fast-charge current while still
 * following the Type-C source's negotiated input current limit (CHGIN_ILIM)
 * and disabling the fast-charge safety timer and charger watchdog.
 *
 * With temp_guard enabled and a monitored-battery node in the device tree,
 * the driver enforces the stock temperature-banded step-charging table,
 * verifies every float-voltage and charge-current write by hardware
 * read-back, and inhibits charging if the battery temperature is unreadable,
 * outside 0-55 C, or if hardware read-back fails.
 *
 * The interrupt registers (0xb0-0xb5, clear on read) are never read.
 * Register fields from Google's driver (google-modules/bms at 183509aff980:
 * max77779_charger.c, GPL, and max77779_v20240115_regs.h).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/linear_range.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define MAX77779_CHG_INT_OK		0xb6
#define  MAX77779_CHGIN_OK		BIT(6)
#define  MAX77779_WCIN_OK		BIT(5)
#define  MAX77779_INPUT_OK		(MAX77779_CHGIN_OK | MAX77779_WCIN_OK)
#define MAX77779_CHG_DETAILS_01		0xb8
#define  MAX77779_CHG_DTLS		GENMASK(3, 0)
#define MAX77779_CHG_CNFG_00		0xbc
#define  MAX77779_MODE			GENMASK(3, 0)
#define  MAX77779_MODE_OFF		0x0
#define  MAX77779_MODE_BUCK		0x4
#define  MAX77779_MODE_CHG_BUCK		0x5
#define MAX77779_CHG_CNFG_01		0xbd
#define  MAX77779_FCHGTIME		GENMASK(2, 0)
#define MAX77779_CHG_CNFG_02		0xbe
#define  MAX77779_CHGCC			GENMASK(5, 0)
#define MAX77779_CHG_CNFG_04		0xc0
#define  MAX77779_CHG_CV_PRM		GENMASK(5, 0)
#define MAX77779_CHG_CNFG_06		0xc2
#define  MAX77779_CHGPROT		GENMASK(3, 2)
#define MAX77779_CHG_CNFG_09		0xc5
#define  MAX77779_CHGIN_ILIM		GENMASK(6, 0)
#define  MAX77779_NO_AUTOIBUS		BIT(7)
#define MAX77779_CHG_CNFG_15		0xcb
#define  MAX77779_WDTEN			BIT(0)

#define MAX77779_POLL_MS		10000
#define MAX77779_ILIM_RETRY_MS		100
#define MAX77779_ILIM_MAX_RETRIES	3

/*
 * Conservative safe defaults matching ABL's OTP baseline when temp_guard is
 * off or no monitored-battery description is present.
 */
#define MAX77779_SAFE_FV_MAX_MV		4350
#define MAX77779_SAFE_CC_MAX_UA		1933420
#define MAX77779_DEFAULT_ILIM_UA	500000
#define MAX77779_DEFAULT_ILIM_MAX_UA	900000
#define MAX77779_ILIM_MAX_UA		3000000

/*
 * How long an external OTG boost can go on driving CHGIN after a reset: the
 * Pixel 9a's RT9470 keeps its OTG bit through a warm reset, and its own
 * watchdog ends it after 40 s.
 */
#define MAX77779_OTG_LEFT_MS		45000

#define MAX77779_GUARD_PERIOD_MS	30000
#define MAX77779_GUARD_RETRY_MS		2000
#define MAX77779_GUARD_HYST_DECIC	20	/* 2.0 C into a band before relaxing */
#define MAX77779_GUARD_NBANDS		6
#define MAX77779_GUARD_MAX_TIERS	4

static unsigned int default_ilim_ua = MAX77779_DEFAULT_ILIM_UA;
module_param(default_ilim_ua, uint, 0444);
MODULE_PARM_DESC(default_ilim_ua,
		 "Fallback USB input current limit in uA when a tcpm-source advertises no current (default 500000, max 900000)");

static bool temp_guard;
module_param(temp_guard, bool, 0644);
MODULE_PARM_DESC(temp_guard,
		 "Enforce temperature-banded step charging using the battery power supply named by guard_psy: inhibits below 0 C or from 55 C, lowers float voltage and charge current outside 10-46 C, and verifies limits by hardware read-back. Default off.");

static char guard_psy[32] = "max77779-battery";
module_param_string(guard_psy, guard_psy, sizeof(guard_psy), 0444);
MODULE_PARM_DESC(guard_psy,
		 "Battery power supply whose temp and voltage_now the guard reads");

/* CHG_DETAILS_01.CHG_DTLS */
enum {
	MAX77779_DTLS_DEAD_BATTERY = 0x0,
	MAX77779_DTLS_FAST_CC = 0x1,
	MAX77779_DTLS_FAST_CV = 0x2,
	MAX77779_DTLS_TOP_OFF = 0x3,
	MAX77779_DTLS_DONE = 0x4,
};

/* Band i is [guard_temp_decic[i], guard_temp_decic[i + 1]), in 0.1 C */
static const int max77779_guard_temp_decic[MAX77779_GUARD_NBANDS + 1] = {
	0, 100, 200, 420, 460, 480, 550
};

struct max77779_guard_table {
	int ntiers;
	u32 cv_mv[MAX77779_GUARD_MAX_TIERS];
	u8 cc_pct[MAX77779_GUARD_NBANDS][MAX77779_GUARD_MAX_TIERS];
};

/* Conservative fallback table for boards without a dedicated table */
static const struct max77779_guard_table max77779_guard_table_default = {
	.ntiers = 3,
	.cv_mv = { 4200, 4300, 4450 },
	.cc_pct = {
		{  30, 10,  0 },	/*  0-10 C */
		{  50, 30, 30 },	/* 10-20 C */
		{ 100, 70, 50 },	/* 20-42 C */
		{  80, 50, 50 },	/* 42-46 C */
		{  50, 50,  0 },	/* 46-48 C */
		{  30,  0,  0 },	/* 48-55 C */
	},
};

/*
 * Pixel 9 Pro (caiman): google,battery step-charging table from Google's
 * stock caiman DT (google,chg-temp-limits, google,chg-cc-limits, and the
 * conservative 4480 mV top tier from google_debug_chg_profile).
 */
static const struct max77779_guard_table max77779_guard_table_caiman = {
	.ntiers = 4,
	.cv_mv = { 4200, 4300, 4350, 4480 },
	.cc_pct = {
		{  50,  30,   0,  0 },	/*  0-10 C */
		{  70,  30,  30, 30 },	/* 10-20 C */
		{ 120, 120, 120, 50 },	/* 20-42 C */
		{ 100, 100, 100, 50 },	/* 42-46 C */
		{  50,  50,   0,  0 },	/* 46-48 C */
		{  30,   0,   0,  0 },	/* 48-55 C */
	},
};

/* Fast charge current limits (uA): 0x0 off, 0x1-0x2 133.33 mA, 0x3-0x3c 200 mA..4 A */
static const struct linear_range max77779_chgcc_ranges[] = {
	LINEAR_RANGE(133330, 0x1, 0x2, 0),
	LINEAR_RANGE(200000, 0x3, 0x3c, 66670),
};

/* Charge termination voltage limits (mV): 0x38 3800, 0x39 3900, 0x00-0x32 4000..4500 */
static const struct linear_range max77779_chg_cv_ranges[] = {
	LINEAR_RANGE(3800, 0x38, 0x39, 100),
	LINEAR_RANGE(4000, 0x00, 0x32, 10),
};

/* USB input current limits (uA): 0x0 off, 0x1-0x3 100 mA, 0x4-0x7f 125 mA..3.2 A */
static const struct linear_range max77779_chgin_ilim_ranges[] = {
	LINEAR_RANGE(100000, 0x03, 0x7f, 25000),
};

struct max77779_charger {
	struct device *dev;
	struct regmap *map;
	struct power_supply *psy;
	struct delayed_work poll;
	struct delayed_work ilim_work;
	struct delayed_work guard_work;
	struct notifier_block nb;
	bool nb_registered;

	/* protects tcpm_name between atomic psy_notifier and workqueues */
	spinlock_t tcpm_lock;
	char tcpm_name[48];

	/* serialises charger register writes and mode/guard state */
	struct mutex lock;
	unsigned int last;
	int behaviour;
	bool held;		/* inhibited by userspace charge_behaviour */
	bool guard_inhibit;	/* inhibited by temperature guard or read-back failure */
	bool limits_written;	/* CV/CC modified from bootloader state */
	bool ilim_written;	/* CHGIN_ILIM modified from bootloader state */
	u32 last_ilim_ua;
	u32 ilim_retries;

	/* battery description and safe fallback limits */
	bool has_battery_info;
	u32 safe_fv_mv;
	u32 safe_cc_ua;
	u32 fv_max_mv;
	u32 cc_max_ua;
	u32 design_uah;

	/* temperature guard state */
	bool guard_active;
	bool guard_no_reading;
	bool apply_failed;
	int guard_band;		/* -2 uninitialized, -1 inhibited, 0..5 band */
	int guard_tier;
	const struct max77779_guard_table *guard_table;

	/* the OTG boost that sources VBUS: optional, external */
	struct regulator *boost;
	bool otg;
	/* found in standby at probe: an OTG session a reset cut short */
	bool otg_left;
	unsigned long otg_left_until;
};

static bool max77779_charger_readable(struct device *dev, unsigned int reg)
{
	return reg >= MAX77779_CHG_INT_OK && reg <= MAX77779_CHG_CNFG_15;
}

static bool max77779_charger_writeable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX77779_CHG_CNFG_00:
	case MAX77779_CHG_CNFG_01:
	case MAX77779_CHG_CNFG_02:
	case MAX77779_CHG_CNFG_04:
	case MAX77779_CHG_CNFG_06:
	case MAX77779_CHG_CNFG_09:
	case MAX77779_CHG_CNFG_15:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config max77779_charger_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77779_CHG_CNFG_15,
	.readable_reg = max77779_charger_readable,
	.writeable_reg = max77779_charger_writeable,
	.cache_type = REGCACHE_NONE,
};

/* CHG_CNFG_00 is not behind CHGPROT (unlike CNFG_01, 03, 07-08 and 13 on). */
static int max77779_charger_set_mode(struct max77779_charger *chg,
				     unsigned int mode)
{
	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_00,
				  MAX77779_MODE, mode);
}

static unsigned int max77779_charger_target_mode(const struct max77779_charger *chg)
{
	if (chg->held || chg->guard_inhibit)
		return MAX77779_MODE_BUCK;
	return MAX77779_MODE_CHG_BUCK;
}

static int max77779_charger_sync_mode_locked(struct max77779_charger *chg)
{
	if (chg->otg || chg->otg_left)
		return 0;

	return max77779_charger_set_mode(chg, max77779_charger_target_mode(chg));
}

static int max77779_charger_update_prot_locked(struct max77779_charger *chg,
					       unsigned int reg,
					       unsigned int mask,
					       unsigned int val)
{
	int ret, lock_ret;

	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_06,
				 MAX77779_CHGPROT, MAX77779_CHGPROT);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->map, reg, mask, val);

	lock_ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_06,
				      MAX77779_CHGPROT, 0);
	return ret ? ret : lock_ret;
}

static int max77779_cc_selector(u32 cc_ua, u32 *sel)
{
	const struct linear_range *top =
		&max77779_chgcc_ranges[ARRAY_SIZE(max77779_chgcc_ranges) - 1];
	bool found;

	if (cc_ua > linear_range_get_max_value(top) ||
	    linear_range_get_selector_low_array(max77779_chgcc_ranges,
						ARRAY_SIZE(max77779_chgcc_ranges),
						cc_ua, sel, &found))
		return -EINVAL;

	return 0;
}

static int max77779_cc_quantize(u32 cc_ua, u32 *out_ua)
{
	u32 sel;

	if (max77779_cc_selector(cc_ua, &sel))
		return -EINVAL;
	return linear_range_get_value_array(max77779_chgcc_ranges,
					    ARRAY_SIZE(max77779_chgcc_ranges),
					    sel, out_ua);
}

static int max77779_fv_selector(u32 fv_mv, u32 *sel)
{
	const struct linear_range *top =
		&max77779_chg_cv_ranges[ARRAY_SIZE(max77779_chg_cv_ranges) - 1];
	bool found;

	if (fv_mv > linear_range_get_max_value(top) ||
	    linear_range_get_selector_low_array(max77779_chg_cv_ranges,
						ARRAY_SIZE(max77779_chg_cv_ranges),
						fv_mv, sel, &found))
		return -EINVAL;

	return 0;
}

static int max77779_fv_quantize(u32 fv_mv, u32 *out_mv)
{
	u32 sel;

	if (max77779_fv_selector(fv_mv, &sel))
		return -EINVAL;
	return linear_range_get_value_array(max77779_chg_cv_ranges,
					    ARRAY_SIZE(max77779_chg_cv_ranges),
					    sel, out_mv);
}

static int max77779_ilim_selector(u32 ilim_ua, u32 *sel)
{
	u32 clamped = min_t(u32, ilim_ua, MAX77779_ILIM_MAX_UA);
	bool found;

	if (clamped < max77779_chgin_ilim_ranges[0].min) {
		*sel = 0;
		return 0;
	}

	return linear_range_get_selector_low(&max77779_chgin_ilim_ranges[0],
					     clamped, sel, &found);
}

static int max77779_charger_get_ilim_ua(struct max77779_charger *chg, int *ua)
{
	unsigned int v, val;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &v);
	if (ret)
		return ret;

	v = FIELD_GET(MAX77779_CHGIN_ILIM, v);
	if (!v) {
		*ua = 0;
		return 0;
	}
	v = max_t(unsigned int, v, max77779_chgin_ilim_ranges[0].min_sel);
	ret = linear_range_get_value(&max77779_chgin_ilim_ranges[0], v, &val);
	if (ret)
		return ret;
	*ua = val;
	return 0;
}

static int max77779_charger_set_ilim_locked(struct max77779_charger *chg,
					    u32 ilim_ua, bool no_autoibus,
					    u32 *applied_ua)
{
	unsigned int val, got;
	u32 sel;
	int ret;

	ret = max77779_ilim_selector(ilim_ua, &sel);
	if (ret)
		return ret;

	val = (no_autoibus ? MAX77779_NO_AUTOIBUS : 0) |
	      FIELD_PREP(MAX77779_CHGIN_ILIM, sel);
	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_09,
				 MAX77779_NO_AUTOIBUS | MAX77779_CHGIN_ILIM,
				 val);
	if (ret)
		return ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &got);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77779_CHGIN_ILIM, got) != sel ||
	    !!(got & MAX77779_NO_AUTOIBUS) != no_autoibus)
		return -EIO;

	if (applied_ua) {
		if (!sel)
			*applied_ua = 0;
		else
			linear_range_get_value(&max77779_chgin_ilim_ranges[0],
					       sel, applied_ua);
	}
	return 0;
}

static int max77779_charger_get_cc_ua(struct max77779_charger *chg, int *ua)
{
	unsigned int v, val;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_02, &v);
	if (ret)
		return ret;

	v = FIELD_GET(MAX77779_CHGCC, v);
	if (!v) {
		*ua = 0;
		return 0;
	}
	v = min_t(unsigned int, v, 0x3c);
	ret = linear_range_get_value_array(max77779_chgcc_ranges,
					   ARRAY_SIZE(max77779_chgcc_ranges),
					   v, &val);
	if (ret)
		return ret;
	*ua = val;
	return 0;
}

static int max77779_charger_get_fv_mv(struct max77779_charger *chg, int *mv)
{
	unsigned int v, val;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_04, &v);
	if (ret)
		return ret;

	v = FIELD_GET(MAX77779_CHG_CV_PRM, v);
	if (v <= 0x37) {
		*mv = 4000 + v * 10;
		return 0;
	}
	ret = linear_range_get_value_array(max77779_chg_cv_ranges,
					   ARRAY_SIZE(max77779_chg_cv_ranges),
					   v, &val);
	if (ret)
		return ret;
	*mv = val;
	return 0;
}

/*
 * Write float voltage then fast-charge current, rounding each down to a chip
 * step, and read both back directly from hardware (REGCACHE_NONE). Returns
 * -EIO if the chip does not hold what was written.
 */
static int max77779_charger_apply_limits_locked(struct max77779_charger *chg,
						u32 fv_mv, u32 cc_ua,
						int *held_fv, int *held_cc)
{
	u32 want_fv, want_cc, fv_sel, cc_sel;
	int ret, got_fv, got_cc;

	*held_fv = -1;
	*held_cc = -1;

	ret = max77779_fv_selector(fv_mv, &fv_sel);
	if (!ret)
		ret = max77779_fv_quantize(fv_mv, &want_fv);
	if (!ret)
		ret = max77779_cc_selector(cc_ua, &cc_sel);
	if (!ret)
		ret = max77779_cc_quantize(cc_ua, &want_cc);
	if (!ret)
		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_04,
					 MAX77779_CHG_CV_PRM,
					 FIELD_PREP(MAX77779_CHG_CV_PRM, fv_sel));
	if (!ret)
		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_02,
					 MAX77779_CHGCC,
					 FIELD_PREP(MAX77779_CHGCC, cc_sel));
	if (ret)
		return ret;

	ret = max77779_charger_get_fv_mv(chg, &got_fv);
	if (ret)
		return ret;
	*held_fv = got_fv;

	ret = max77779_charger_get_cc_ua(chg, &got_cc);
	if (ret)
		return ret;
	*held_cc = got_cc;

	if (got_fv != (int)want_fv || got_cc != (int)want_cc)
		return -EIO;

	return 0;
}

static int max77779_charger_status(struct max77779_charger *chg, int *status)
{
	unsigned int ok, dtls;
	bool inhibited;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	scoped_guard(mutex, &chg->lock)
		inhibited = chg->held || chg->guard_inhibit;

	if (!(ok & MAX77779_INPUT_OK))
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (inhibited)
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
		case MAX77779_DTLS_DEAD_BATTERY:
		case MAX77779_DTLS_FAST_CC:
		case MAX77779_DTLS_FAST_CV:
		case MAX77779_DTLS_TOP_OFF:
			*status = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case MAX77779_DTLS_DONE:
			*status = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}

	return 0;
}

static int max77779_charger_charge_type(struct max77779_charger *chg, int *type)
{
	unsigned int ok, dtls;
	bool inhibited;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	scoped_guard(mutex, &chg->lock)
		inhibited = chg->held || chg->guard_inhibit;

	if (!(ok & MAX77779_INPUT_OK) || inhibited) {
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
	case MAX77779_DTLS_DEAD_BATTERY:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MAX77779_DTLS_FAST_CC:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case MAX77779_DTLS_FAST_CV:
	case MAX77779_DTLS_TOP_OFF:
		*type = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
	}

	return 0;
}

static int max77779_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	unsigned int v;
	int mv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		/* While it sources VBUS, CHGIN carries our own boost: no input. */
		if (READ_ONCE(chg->otg)) {
			val->intval = 0;
			return 0;
		}
		ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
		if (ret)
			return ret;
		val->intval = !!(v & MAX77779_INPUT_OK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		if (READ_ONCE(chg->otg)) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		return max77779_charger_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return max77779_charger_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return max77779_charger_get_ilim_ua(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return max77779_charger_get_cc_ua(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = max77779_charger_get_fv_mv(chg, &mv);
		if (ret)
			return ret;
		val->intval = mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->behaviour;
		return 0;
	default:
		return -EINVAL;
	}
}

static int max77779_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	bool hold, old;
	int ret;

	if (psp != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;
	if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
	    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		return -EINVAL;

	hold = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

	scoped_guard(mutex, &chg->lock) {
		if (chg->otg)
			return -EBUSY;
		if (hold != chg->held) {
			old = chg->held;
			chg->held = hold;
			chg->otg_left = false;
			ret = max77779_charger_sync_mode_locked(chg);
			if (ret) {
				chg->held = old;
				return ret;
			}
		}
		chg->behaviour = val->intval;
	}

	power_supply_changed(chg->psy);
	return 0;
}

static int max77779_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

static const enum power_supply_property max77779_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc max77779_charger_desc = {
	.name = "max77779-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77779_charger_props,
	.num_properties = ARRAY_SIZE(max77779_charger_props),
	.get_property = max77779_charger_get_property,
	.set_property = max77779_charger_set_property,
	.property_is_writeable = max77779_charger_property_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

/*
 * VBUS for a device on the USB-C port, from an external boost (the Pixel 9a's
 * RT9470): the charger is put in standby first and then the boost is enabled,
 * as Google's ext-otg-only use case does. That order is why the boost is
 * enabled from here and is not this regulator's supply: a supply is enabled
 * before the regulator's own enable op runs, which would put the boost on
 * CHGIN with the charger still charging. The charger's own boost mode (0xa)
 * is not used: nothing here has run it.
 */
static int max77779_charger_otg_enable(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);
	unsigned int v;
	int ret;

	if (!chg->boost)
		return -EOPNOTSUPP;

	guard(mutex)(&chg->lock);
	/* An input on CHGIN or on the wireless WCIN: don't boost into it. */
	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
	if (ret)
		return ret;
	if (v & MAX77779_INPUT_OK)
		return -EBUSY;

	ret = max77779_charger_set_mode(chg, MAX77779_MODE_OFF);
	if (ret)
		return ret;

	ret = regulator_enable(chg->boost);
	if (ret) {
		max77779_charger_set_mode(chg, max77779_charger_target_mode(chg));
		return ret;
	}
	WRITE_ONCE(chg->otg, true);
	/* A new session: the mode is otg_disable()'s to put back now. */
	chg->otg_left = false;
	/* online and status follow chg->otg */
	power_supply_changed(chg->psy);

	return 0;
}

static int max77779_charger_otg_disable(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	guard(mutex)(&chg->lock);
	ret = regulator_disable(chg->boost);
	if (ret)
		return ret;
	ret = max77779_charger_set_mode(chg, max77779_charger_target_mode(chg));
	if (ret)
		return ret;
	WRITE_ONCE(chg->otg, false);
	power_supply_changed(chg->psy);

	return 0;
}

static int max77779_charger_otg_is_enabled(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);
	return chg->otg;
}

static const struct regulator_ops max77779_charger_otg_ops = {
	.enable = max77779_charger_otg_enable,
	.disable = max77779_charger_otg_disable,
	.is_enabled = max77779_charger_otg_is_enabled,
};

static const struct regulator_desc max77779_charger_otg_desc = {
	.name = "chgin-otg",
	.of_match = "chgin-otg-regulator",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77779_charger_otg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

/*
 * Temperature guard helpers (mirrors max77759_charger.c): classify into
 * temperature bands with 2.0 C hysteresis on relaxation, advance voltage
 * tiers monotonically while plugged, and cap limits by the battery node.
 */
static int max77779_guard_classify(int decic)
{
	int i;

	if (decic < max77779_guard_temp_decic[0] ||
	    decic >= max77779_guard_temp_decic[MAX77779_GUARD_NBANDS])
		return -1;
	for (i = 0; i < MAX77779_GUARD_NBANDS - 1; i++)
		if (decic < max77779_guard_temp_decic[i + 1])
			break;
	return i;
}

static unsigned int max77779_guard_band_score(const struct max77779_guard_table *tbl,
					      int band)
{
	return band < 0 ? 0 : tbl->cc_pct[band][0];
}

static int max77779_guard_next_band(const struct max77779_guard_table *tbl,
				    int cur, int decic)
{
	int band = max77779_guard_classify(decic);

	/* First reading (cur == -2) or tightening: take immediately */
	if (cur < -1 || band == cur ||
	    max77779_guard_band_score(tbl, band) <
	    max77779_guard_band_score(tbl, cur))
		return band;
	if (max77779_guard_classify(decic - MAX77779_GUARD_HYST_DECIC) == band &&
	    max77779_guard_classify(decic + MAX77779_GUARD_HYST_DECIC) == band)
		return band;
	return cur;
}

static int max77779_guard_top_tier(const struct max77779_guard_table *tbl,
				   int band)
{
	int t;

	for (t = tbl->ntiers - 1; t > 0; t--)
		if (tbl->cc_pct[band][t])
			break;
	return t;
}

static int max77779_guard_next_tier(const struct max77779_guard_table *tbl,
				    int band, int tier, int uv)
{
	while (tier < tbl->ntiers - 1 && uv >= tbl->cv_mv[tier] * 1000)
		tier++;
	return min(tier, max77779_guard_top_tier(tbl, band));
}

static void max77779_guard_limits(const struct max77779_guard_table *tbl,
				  int band, int tier, u32 design_uah,
				  u32 fv_max_mv, u32 cc_max_ua,
				  u32 *fv_mv, u32 *cc_ua)
{
	u32 cc;

	cc = div_u64((u64)design_uah * tbl->cc_pct[band][tier], 100);
	*fv_mv = min(tbl->cv_mv[max77779_guard_top_tier(tbl, band)], fv_max_mv);
	*cc_ua = min(cc, cc_max_ua);
}

static const struct max77779_guard_table *max77779_guard_select_table(void)
{
	if (of_machine_is_compatible("google,zumapro-caiman"))
		return &max77779_guard_table_caiman;
	return &max77779_guard_table_default;
}

static int max77779_guard_read(int *decic, int *uv)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(guard_psy);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	if (!ret) {
		*decic = val.intval;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
						&val);
		*uv = val.intval;
	}
	power_supply_put(psy);

	return ret;
}

static void max77779_charger_set_guard_inhibit(struct max77779_charger *chg,
					       bool inhibit)
{
	bool changed = false, old;

	scoped_guard(mutex, &chg->lock) {
		if (chg->guard_inhibit != inhibit) {
			old = chg->guard_inhibit;
			chg->guard_inhibit = inhibit;
			if (max77779_charger_sync_mode_locked(chg))
				chg->guard_inhibit = old;
			else
				changed = true;
		}
	}

	if (changed)
		power_supply_changed(chg->psy);
}

/*
 * When the charger already latched in DONE at a lower float voltage (for
 * example ABL's 4.35 V), raising CHG_CV_PRM alone can leave CHG_DTLS stuck
 * in DONE. Toggle MODE off->chg_buck once (matching Google's
 * max77779_enable_sw_recharge) only when the float voltage strictly rose.
 */
static void max77779_charger_kick_recharge_locked(struct max77779_charger *chg,
						  int prev_fv, int new_fv)
{
	unsigned int ok, dtls;

	if (chg->held || chg->guard_inhibit || chg->otg || chg->otg_left)
		return;
	if (regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) ||
	    !(ok & MAX77779_INPUT_OK))
		return;
	if (regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls) ||
	    FIELD_GET(MAX77779_CHG_DTLS, dtls) != MAX77779_DTLS_DONE)
		return;

	if (!max77779_charger_set_mode(chg, MAX77779_MODE_OFF))
		max77779_charger_set_mode(chg, MAX77779_MODE_CHG_BUCK);

	dev_info(chg->dev,
		 "float raised %d -> %d mV while DONE: restarted charging\n",
		 prev_fv, new_fv);
}

static int max77779_guard_apply(struct max77779_charger *chg, u32 fv_mv,
				u32 cc_ua, bool allow_kick)
{
	int prev_fv = -1, held_fv = -1, held_cc = -1;
	bool was_inhibited, changed = false;
	int ret;

	scoped_guard(mutex, &chg->lock) {
		was_inhibited = chg->guard_inhibit;
		if (max77779_charger_get_fv_mv(chg, &prev_fv))
			prev_fv = -1;

		ret = max77779_charger_apply_limits_locked(chg, fv_mv, cc_ua,
							   &held_fv, &held_cc);
		if (ret) {
			if (!chg->apply_failed)
				dev_err(chg->dev,
					"chip did not take float %u mV, charge %u uA (%d), holds %d mV, %d uA: charging inhibited\n",
					fv_mv, cc_ua, ret, held_fv, held_cc);
			chg->apply_failed = true;
			chg->guard_inhibit = true;
			max77779_charger_sync_mode_locked(chg);
			changed = !was_inhibited;
		} else {
			chg->limits_written = true;
			chg->apply_failed = false;
			chg->guard_inhibit = false;
			max77779_charger_sync_mode_locked(chg);
			if (allow_kick && prev_fv > 0 && held_fv > prev_fv)
				max77779_charger_kick_recharge_locked(chg,
								      prev_fv,
								      held_fv);
			changed = was_inhibited || (prev_fv != held_fv);
		}
	}

	if (changed)
		power_supply_changed(chg->psy);

	return ret;
}

static void max77779_guard_release(struct max77779_charger *chg)
{
	if (max77779_guard_apply(chg, chg->safe_fv_mv, chg->safe_cc_ua, false))
		return;
	chg->guard_active = false;
	chg->guard_band = -2;
	chg->guard_tier = 0;
	dev_info(chg->dev, "temperature guard off (restored %u mV, %u uA)\n",
		 chg->safe_fv_mv, chg->safe_cc_ua);
}

static void max77779_charger_guard_work(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger,
			     guard_work);
	const struct max77779_guard_table *tbl = chg->guard_table;
	unsigned int next_ms = MAX77779_GUARD_PERIOD_MS;
	unsigned int ok = 0;
	int decic = 0, uv = 0, band, tier, prev_tier;
	bool read_ok;
	u32 fv, cc;

	if (!temp_guard) {
		WRITE_ONCE(chg->guard_no_reading, false);
		if (chg->guard_active)
			max77779_guard_release(chg);
		goto out;
	}

	if (!chg->guard_active) {
		chg->guard_active = true;
		chg->guard_band = -2;
		chg->guard_tier = 0;
		if (!chg->has_battery_info)
			dev_warn(chg->dev,
				 "temperature guard on (%s) without monitored-battery: capped at %u mV, %u uA\n",
				 guard_psy, chg->fv_max_mv, chg->cc_max_ua);
		else
			dev_info(chg->dev,
				 "temperature guard on (%s, cap %u mV, %u uA)\n",
				 guard_psy, chg->fv_max_mv, chg->cc_max_ua);
	}

	prev_tier = chg->guard_tier;
	/* Reset voltage tier on unplug so a fresh charge session starts at tier 0 */
	if (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	    !(ok & MAX77779_INPUT_OK))
		chg->guard_tier = 0;

	read_ok = !max77779_guard_read(&decic, &uv);
	WRITE_ONCE(chg->guard_no_reading, !read_ok);
	if (!read_ok)
		next_ms = MAX77779_GUARD_RETRY_MS;
	band = read_ok ? max77779_guard_next_band(tbl, chg->guard_band, decic) : -1;

	if (band < 0) {
		if (chg->guard_band != -1 && !read_ok)
			dev_warn(chg->dev,
				 "no reading from %s: charging inhibited\n",
				 guard_psy);
		else if (chg->guard_band != -1)
			dev_info(chg->dev,
				 "battery %s%d.%d C: charging inhibited\n",
				 decic < 0 ? "-" : "", abs(decic) / 10,
				 abs(decic) % 10);
		chg->guard_band = -1;
		max77779_charger_set_guard_inhibit(chg, true);
		goto out;
	}

	if (band != chg->guard_band)
		chg->guard_tier = 0;
	tier = max77779_guard_next_tier(tbl, band, chg->guard_tier, uv);
	max77779_guard_limits(tbl, band, tier, chg->design_uah,
			      chg->fv_max_mv, chg->cc_max_ua, &fv, &cc);

	if (max77779_guard_apply(chg, fv, cc, true))
		goto out;

	if (band != chg->guard_band || tier != prev_tier)
		dev_info(chg->dev,
			 "battery %s%d.%d C, %d mV: band %d-%d C, tier %d, float %u mV, charge %u uA\n",
			 decic < 0 ? "-" : "", abs(decic) / 10, abs(decic) % 10,
			 uv / 1000,
			 max77779_guard_temp_decic[band] / 10,
			 max77779_guard_temp_decic[band + 1] / 10,
			 tier, fv, cc);
	chg->guard_band = band;
	chg->guard_tier = tier;
out:
	queue_delayed_work(system_freezable_wq, &chg->guard_work,
			   msecs_to_jiffies(next_ms));
}

static void max77779_charger_ilim_work(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger,
			     ilim_work);
	union power_supply_propval current_limit, online;
	struct power_supply *tcpm_psy;
	char name[sizeof(chg->tcpm_name)];
	u32 want_ua, applied_ua = 0;
	bool no_autoibus;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&chg->tcpm_lock, flags);
	strscpy(name, chg->tcpm_name, sizeof(name));
	spin_unlock_irqrestore(&chg->tcpm_lock, flags);

	if (!name[0])
		return;

	tcpm_psy = power_supply_get_by_name(name);
	if (!tcpm_psy)
		return;

	ret = power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_ONLINE,
					&online);
	if (!ret)
		ret = power_supply_get_property(tcpm_psy,
						POWER_SUPPLY_PROP_CURRENT_MAX,
						&current_limit);
	power_supply_put(tcpm_psy);
	if (ret) {
		dev_err(chg->dev, "failed to read %s properties: %d\n",
			name, ret);
		goto retry;
	}

	if (online.intval > 0) {
		want_ua = current_limit.intval > 0 ?
			  (u32)current_limit.intval : default_ilim_ua;
		want_ua = min_t(u32, want_ua, MAX77779_ILIM_MAX_UA);
		no_autoibus = true;
	} else {
		/*
		 * Reset to safe 500 mA with auto-IBUS on unplug so the next
		 * plug-in never starts at a stale high limit on a weak port.
		 */
		want_ua = MAX77779_DEFAULT_ILIM_UA;
		no_autoibus = false;
	}

	scoped_guard(mutex, &chg->lock) {
		ret = max77779_charger_set_ilim_locked(chg, want_ua,
						       no_autoibus,
						       &applied_ua);
		if (!ret) {
			chg->ilim_written = true;
			chg->ilim_retries = 0;
			if (applied_ua != chg->last_ilim_ua) {
				dev_info(chg->dev,
					 "USB input limit %u uA (source %s: online=%d max=%d uA)\n",
					 applied_ua, name, online.intval,
					 current_limit.intval);
				chg->last_ilim_ua = applied_ua;
			}
		}
	}

	if (ret) {
		dev_err(chg->dev, "failed to set CHGIN_ILIM to %u uA: %d\n",
			want_ua, ret);
		goto retry;
	}

	power_supply_changed(chg->psy);
	/*
	 * Re-poll CHG_INT_OK/CHG_DETAILS_01 shortly after a Type-C attach or
	 * detach so VBUS settle lag never delays status/icon updates until the
	 * 10 s periodic poll.
	 */
	mod_delayed_work(system_freezable_wq, &chg->poll,
			 msecs_to_jiffies(250));
	return;

retry:
	scoped_guard(mutex, &chg->lock) {
		if (chg->ilim_retries < MAX77779_ILIM_MAX_RETRIES) {
			chg->ilim_retries++;
			queue_delayed_work(system_freezable_wq, &chg->ilim_work,
					   msecs_to_jiffies(MAX77779_ILIM_RETRY_MS));
		}
	}
}

static int max77779_charger_psy_changed(struct notifier_block *nb,
					unsigned long evt, void *data)
{
	struct max77779_charger *chg =
		container_of(nb, struct max77779_charger, nb);
	struct power_supply *psy = data;
	unsigned long flags;

	if (evt != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc ||
	    !psy->desc->name)
		return NOTIFY_OK;

	if (READ_ONCE(chg->guard_no_reading) &&
	    !strcmp(psy->desc->name, guard_psy))
		mod_delayed_work(system_freezable_wq, &chg->guard_work, 0);

	if (strstarts(psy->desc->name, "tcpm-source")) {
		spin_lock_irqsave(&chg->tcpm_lock, flags);
		strscpy(chg->tcpm_name, psy->desc->name, sizeof(chg->tcpm_name));
		spin_unlock_irqrestore(&chg->tcpm_lock, flags);
		queue_delayed_work(system_freezable_wq, &chg->ilim_work, 0);
	}

	return NOTIFY_OK;
}

static int max77779_charger_match_tcpm_child(struct device *dev, void *data)
{
	struct max77779_charger *chg = data;
	struct power_supply *psy;
	char name[sizeof(chg->tcpm_name)];
	unsigned long flags;

	snprintf(name, sizeof(name), "tcpm-source-psy-%s", dev_name(dev));
	psy = power_supply_get_by_name(name);
	if (!psy)
		return 0;

	power_supply_put(psy);
	spin_lock_irqsave(&chg->tcpm_lock, flags);
	strscpy(chg->tcpm_name, name, sizeof(chg->tcpm_name));
	spin_unlock_irqrestore(&chg->tcpm_lock, flags);
	return 1;
}

/*
 * Standby found at probe is an OTG session that a reset cut short (see
 * probe). Go back to charging and buck, as otg_disable() would have, but only
 * once CHGIN and WCIN show no input: the external boost can outlive the reset
 * and go on driving CHGIN until its own watchdog stops it, and charging is
 * not turned on into the phone's own boost. Once MAX77779_OTG_LEFT_MS have
 * passed the boost is off whatever it was doing, so an input still there is
 * a charger, and charging it is.
 */
static void max77779_charger_end_left_otg(struct max77779_charger *chg,
					  bool input)
{
	guard(mutex)(&chg->lock);
	if (!chg->otg_left)
		return;
	if (input && time_before(jiffies, chg->otg_left_until))
		return;
	/* A failed write is tried again at the next poll. */
	if (max77779_charger_set_mode(chg, max77779_charger_target_mode(chg)))
		return;
	chg->otg_left = false;
	dev_info(chg->dev,
		 "back to charging and buck after the OTG session a reset cut short: %s\n",
		 input ? "the boost's time is up, the input is a charger" :
			 "no input on CHGIN");
	power_supply_changed(chg->psy);
}

/* Tell the gauge and userspace when the input or the charge state changes. */
static void max77779_charger_poll(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger, poll);
	unsigned int ok = 0, dtls = 0, now;

	if (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	    !regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls)) {
		if (READ_ONCE(chg->otg_left))
			max77779_charger_end_left_otg(chg,
						      ok & MAX77779_INPUT_OK);
		now = (ok & MAX77779_INPUT_OK) << 8 |
		      FIELD_GET(MAX77779_CHG_DTLS, dtls);
		if (now != chg->last) {
			chg->last = now;
			power_supply_changed(chg->psy);
		}
	}

	queue_delayed_work(system_freezable_wq, &chg->poll,
			   msecs_to_jiffies(MAX77779_POLL_MS));
}

static void max77779_charger_log_state(struct max77779_charger *chg,
				       const char *when)
{
	unsigned int cnfg_00 = 0;
	int fv = -1, cc = -1, ilim = -1;

	regmap_read(chg->map, MAX77779_CHG_CNFG_00, &cnfg_00);
	max77779_charger_get_fv_mv(chg, &fv);
	max77779_charger_get_cc_ua(chg, &cc);
	max77779_charger_get_ilim_ua(chg, &ilim);
	dev_info(chg->dev,
		 "%s: mode %#lx, float %d mV, fast charge %d uA, input limit %d uA\n",
		 when, FIELD_GET(MAX77779_MODE, cnfg_00), fv, cc, ilim);
}

/* Leave the charger at safe defaults and charging, as it is normally found. */
static void max77779_charger_restore(void *data)
{
	struct max77779_charger *chg = data;
	int held_fv, held_cc;
	bool need_mode;

	guard(mutex)(&chg->lock);
	need_mode = chg->held || chg->guard_inhibit || chg->otg || chg->otg_left;
	if (chg->otg) {
		regulator_disable(chg->boost);
		WRITE_ONCE(chg->otg, false);
	}
	if (chg->limits_written) {
		max77779_charger_apply_limits_locked(chg, chg->safe_fv_mv,
						     chg->safe_cc_ua,
						     &held_fv, &held_cc);
		chg->limits_written = false;
	}
	if (chg->ilim_written) {
		max77779_charger_set_ilim_locked(chg, MAX77779_DEFAULT_ILIM_UA,
						 false, NULL);
		chg->ilim_written = false;
	}
	if (need_mode)
		max77779_charger_set_mode(chg, MAX77779_MODE_CHG_BUCK);
}

static void max77779_charger_cancel_works(void *data)
{
	struct max77779_charger *chg = data;

	cancel_delayed_work_sync(&chg->poll);
	cancel_delayed_work_sync(&chg->ilim_work);
	cancel_delayed_work_sync(&chg->guard_work);
}

static void max77779_charger_unreg_notifier(void *data)
{
	struct max77779_charger *chg = data;

	if (chg->nb_registered) {
		power_supply_unreg_notifier(&chg->nb);
		chg->nb_registered = false;
	}
}

static int max77779_charger_init_hw(struct max77779_charger *chg)
{
	int ret;

	guard(mutex)(&chg->lock);

	/*
	 * Disable the charger watchdog (already 0 on ABL) and the fast-charge
	 * safety timer (at low USB input currents a full charge outlasts the
	 * 4 h timer and faults until replug). Both sit behind CHGPROT.
	 */
	ret = max77779_charger_update_prot_locked(chg, MAX77779_CHG_CNFG_15,
						  MAX77779_WDTEN, 0);
	if (ret)
		return ret;

	return max77779_charger_update_prot_locked(chg, MAX77779_CHG_CNFG_01,
						   MAX77779_FCHGTIME, 0);
}

static void max77779_charger_load_battery_info(struct max77779_charger *chg)
{
	struct power_supply_battery_info *info;

	chg->fv_max_mv = chg->safe_fv_mv;
	chg->cc_max_ua = chg->safe_cc_ua;
	chg->design_uah = 4558000;

	if (power_supply_get_battery_info(chg->psy, &info))
		return;

	if (info->constant_charge_voltage_max_uv > 0 &&
	    info->constant_charge_current_max_ua > 0 &&
	    info->charge_full_design_uah > 0) {
		chg->fv_max_mv = info->constant_charge_voltage_max_uv / 1000;
		chg->cc_max_ua = info->constant_charge_current_max_ua;
		chg->design_uah = info->charge_full_design_uah;
		chg->safe_fv_mv = min(chg->safe_fv_mv, chg->fv_max_mv);
		chg->safe_cc_ua = min(chg->safe_cc_ua, chg->cc_max_ua);
		chg->has_battery_info = true;
	}

	power_supply_put_battery_info(chg->psy, info);
}

static int max77779_charger_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct regulator_config rcfg = {};
	struct regulator_dev *rdev;
	struct device *dev = &client->dev;
	struct max77779_charger *chg;
	unsigned int mode;
	int fv = MAX77779_SAFE_FV_MAX_MV;
	int cc = MAX77779_SAFE_CC_MAX_UA;
	int ilim = MAX77779_DEFAULT_ILIM_UA;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	i2c_set_clientdata(client, chg);
	chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chg->last = ~0U;
	chg->guard_band = -2;
	chg->guard_table = max77779_guard_select_table();
	spin_lock_init(&chg->tcpm_lock);
	INIT_DELAYED_WORK(&chg->poll, max77779_charger_poll);
	INIT_DELAYED_WORK(&chg->ilim_work, max77779_charger_ilim_work);
	INIT_DELAYED_WORK(&chg->guard_work, max77779_charger_guard_work);

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	if (default_ilim_ua > MAX77779_DEFAULT_ILIM_MAX_UA) {
		dev_warn(dev, "default_ilim_ua %u too high, clamping to %u\n",
			 default_ilim_ua, MAX77779_DEFAULT_ILIM_MAX_UA);
		default_ilim_ua = MAX77779_DEFAULT_ILIM_MAX_UA;
	}

	chg->map = devm_regmap_init_i2c(client, &max77779_charger_regmap);
	if (IS_ERR(chg->map))
		return PTR_ERR(chg->map);

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_00, &mode);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the mode\n");

	max77779_charger_log_state(chg, "found");

	if (!max77779_charger_get_fv_mv(chg, &fv) && fv >= 3800)
		chg->safe_fv_mv = min_t(u32, fv, MAX77779_SAFE_FV_MAX_MV);
	else
		chg->safe_fv_mv = MAX77779_SAFE_FV_MAX_MV;

	if (!max77779_charger_get_cc_ua(chg, &cc) && cc >= 133330)
		chg->safe_cc_ua = min_t(u32, cc, MAX77779_SAFE_CC_MAX_UA);
	else
		chg->safe_cc_ua = MAX77779_SAFE_CC_MAX_UA;

	if (!max77779_charger_get_ilim_ua(chg, &ilim) && ilim >= 0)
		chg->last_ilim_ua = ilim;

	/*
	 * An inhibit survives a warm reboot (the PMIC stays powered): start
	 * from the mode found, so auto restores charging. Leaving inhibit
	 * always goes back to charging and buck.
	 */
	mode = FIELD_GET(MAX77779_MODE, mode);
	if (mode == MAX77779_MODE_BUCK) {
		chg->held = true;
		chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	} else if (mode == MAX77779_MODE_OFF) {
		/*
		 * Standby is what otg_enable() leaves while the boost sources
		 * VBUS, and like an inhibit it survives a warm reset. A reset
		 * that skipped .shutdown with VBUS out ends up here, and
		 * nothing else would write the mode again: no charging from
		 * anything plugged in later, until a cold power-off. So it is
		 * taken for an OTG session cut short, and the poll ends it
		 * (max77779_charger_end_left_otg()).
		 */
		chg->otg_left = true;
		chg->otg_left_until = jiffies +
				      msecs_to_jiffies(MAX77779_OTG_LEFT_MS);
		dev_warn(dev,
			 "found in standby, as a reset during an OTG session leaves it: charging again once CHGIN has no input, or after %u s, the longest an external boost can still be driving it\n",
			 MAX77779_OTG_LEFT_MS / 1000);
	} else if (mode != MAX77779_MODE_CHG_BUCK) {
		dev_warn(dev, "found in mode %#x, not charging and buck\n", mode);
	}

	ret = max77779_charger_init_hw(chg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to disable watchdog and fast-charge timer\n");

	chg->boost = devm_regulator_get_optional(dev, "otg-boost");
	if (IS_ERR(chg->boost)) {
		if (PTR_ERR(chg->boost) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(chg->boost),
					     "failed to get the OTG boost\n");
		chg->boost = NULL;
	}

	/*
	 * Unwound in reverse: notifier unregistered, works cancelled, VBUS
	 * regulator gone, supply gone, then safe limits/boost/charging
	 * restored, and only then the boost put.
	 */
	ret = devm_add_action_or_reset(dev, max77779_charger_restore, chg);
	if (ret)
		return ret;

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &max77779_charger_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register the power supply\n");

	max77779_charger_load_battery_info(chg);

	rcfg.dev = dev;
	rcfg.driver_data = chg;
	rdev = devm_regulator_register(dev, &max77779_charger_otg_desc, &rcfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register the OTG regulator\n");

	ret = devm_add_action_or_reset(dev, max77779_charger_cancel_works, chg);
	if (ret)
		return ret;

	chg->nb.notifier_call = max77779_charger_psy_changed;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register power_supply notifier\n");
	chg->nb_registered = true;

	ret = devm_add_action_or_reset(dev, max77779_charger_unreg_notifier, chg);
	if (ret)
		return ret;

	/*
	 * Pick up an already-registered TCPM source on the same I2C bus so
	 * boot ordering or module reloads apply the negotiated current limit
	 * immediately without waiting for a replug.
	 */
	if (client->adapter &&
	    device_for_each_child(&client->adapter->dev, chg,
				  max77779_charger_match_tcpm_child))
		queue_delayed_work(system_freezable_wq, &chg->ilim_work, 0);

	queue_delayed_work(system_freezable_wq, &chg->guard_work, 0);
	queue_delayed_work(system_freezable_wq, &chg->poll, 0);

	max77779_charger_log_state(chg, "probed");
	return 0;
}

/* Don't let an inhibit or elevated float outlive the system. */
static void max77779_charger_shutdown(struct i2c_client *client)
{
	struct max77779_charger *chg = i2c_get_clientdata(client);

	max77779_charger_unreg_notifier(chg);
	max77779_charger_cancel_works(chg);
	max77779_charger_restore(chg);
}

static int max77779_charger_resume(struct device *dev)
{
	struct max77779_charger *chg = dev_get_drvdata(dev);

	mod_delayed_work(system_freezable_wq, &chg->guard_work, 0);
	mod_delayed_work(system_freezable_wq, &chg->poll, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77779_charger_pm_ops, NULL,
				max77779_charger_resume);

static const struct of_device_id max77779_charger_of_match[] = {
	{ .compatible = "maxim,max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_charger_of_match);

static const struct i2c_device_id max77779_charger_id[] = {
	{ "max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77779_charger_id);

static struct i2c_driver max77779_charger_driver = {
	.driver = {
		.name = "max77779-charger",
		.of_match_table = max77779_charger_of_match,
		.pm = pm_sleep_ptr(&max77779_charger_pm_ops),
	},
	.probe = max77779_charger_probe,
	.shutdown = max77779_charger_shutdown,
	.id_table = max77779_charger_id,
};
module_i2c_driver(max77779_charger_driver);

#if IS_ENABLED(CONFIG_CHARGER_MAX77779_KUNIT_TEST)
#include "max77779_charger_test.c"
#endif

MODULE_DESCRIPTION("Maxim MAX77779 battery charger driver");
MODULE_LICENSE("GPL");
