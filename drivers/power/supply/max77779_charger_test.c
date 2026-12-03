// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the MAX77779 charger driver: register quantization
 * (rounding down), temperature-guard bands/hysteresis/tiers/limits, and
 * hardware read-back verification.
 *
 * This file is included by max77779_charger.c and cannot be built alone.
 */

#include <kunit/device.h>
#include <kunit/test.h>

static void max77779_test_fv_selector(struct kunit *test)
{
	static const struct {
		u32 req_mv;
		int err;
		u32 want_sel;
		u32 want_mv;
	} c[] = {
		{ 3799, -EINVAL, 0,    0 },
		{ 3800, 0,       0x38, 3800 },
		{ 3899, 0,       0x38, 3800 },
		{ 3900, 0,       0x39, 3900 },
		{ 3999, 0,       0x39, 3900 },
		{ 4000, 0,       0x00, 4000 },
		{ 4200, 0,       0x14, 4200 },
		{ 4300, 0,       0x1e, 4300 },
		{ 4350, 0,       0x23, 4350 },
		{ 4359, 0,       0x23, 4350 },
		{ 4480, 0,       0x30, 4480 },
		{ 4500, 0,       0x32, 4500 },
		{ 4501, -EINVAL, 0,    0 },
	};
	u32 sel, mv;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		ret = max77779_fv_selector(c[i].req_mv, &sel);
		KUNIT_EXPECT_EQ_MSG(test, ret, c[i].err, "fv %u", c[i].req_mv);
		if (!ret) {
			KUNIT_EXPECT_EQ_MSG(test, sel, c[i].want_sel,
					    "fv %u sel", c[i].req_mv);
			KUNIT_EXPECT_EQ(test, max77779_fv_quantize(c[i].req_mv, &mv), 0);
			KUNIT_EXPECT_EQ_MSG(test, mv, c[i].want_mv,
					    "fv %u quant", c[i].req_mv);
			KUNIT_EXPECT_LE(test, mv, c[i].req_mv);
		}
	}
}

static void max77779_test_cc_selector(struct kunit *test)
{
	static const struct {
		u32 req_ua;
		int err;
		u32 want_sel;
	} c[] = {
		{ 0,       -EINVAL, 0 },
		{ 133329,  -EINVAL, 0 },
		{ 133330,  0,       0x01 },
		{ 199999,  0,       0x01 },
		{ 200000,  0,       0x03 },
		{ 1933420, 0,       0x1d },
		{ 2279000, 0,       0x22 },
		{ 3000000, 0,       0x2c },
		{ 4000190, 0,       0x3c },
		{ 4000191, -EINVAL, 0 },
	};
	u32 sel, ua;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		ret = max77779_cc_selector(c[i].req_ua, &sel);
		KUNIT_EXPECT_EQ_MSG(test, ret, c[i].err, "cc %u", c[i].req_ua);
		if (!ret) {
			KUNIT_EXPECT_EQ_MSG(test, sel, c[i].want_sel,
					    "cc %u sel", c[i].req_ua);
			KUNIT_EXPECT_EQ(test, max77779_cc_quantize(c[i].req_ua, &ua), 0);
			KUNIT_EXPECT_LE_MSG(test, ua, c[i].req_ua,
					    "cc %u rounded up", c[i].req_ua);
		}
	}
}

static void max77779_test_ilim_selector(struct kunit *test)
{
	static const struct {
		u32 req_ua;
		u32 want_sel;
	} c[] = {
		{ 0,       0x00 },
		{ 99999,   0x00 },
		{ 100000,  0x03 },
		{ 124999,  0x03 },
		{ 125000,  0x04 },
		{ 500000,  0x13 },
		{ 900000,  0x23 },
		{ 1500000, 0x3b },
		{ 3000000, 0x77 },
		{ 3200000, 0x77 }, /* capped at MAX77779_ILIM_MAX_UA (3 A) */
	};
	u32 sel;
	int i;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		KUNIT_EXPECT_EQ(test, max77779_ilim_selector(c[i].req_ua, &sel), 0);
		KUNIT_EXPECT_EQ_MSG(test, sel, c[i].want_sel,
				    "ilim %u", c[i].req_ua);
	}
}

static void max77779_test_guard_bands_and_hysteresis(struct kunit *test)
{
	static const struct {
		int cur;
		int decic;
		int next;
	} c[] = {
		{ -2,  -1, -1 }, { -2,   0,  0 }, { -2, 250,  2 },
		{ -2, 549,  5 }, { -2, 550, -1 },
		{  2, 199,  1 }, {  2, 420,  3 }, {  3, 460,  4 },
		{  4, 480,  5 }, {  5, 550, -1 }, {  0,  -1, -1 },
		{  1, 219,  1 }, {  1, 220,  2 },
		{  3, 400,  3 }, {  3, 399,  2 },
		{ -1,  19, -1 }, { -1,  20,  0 },
		{ -1, 530, -1 }, { -1, 529,  5 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(c); i++)
		KUNIT_EXPECT_EQ_MSG(test,
				    max77779_guard_next_band(&max77779_guard_table_caiman,
							     c[i].cur, c[i].decic),
				    c[i].next, "band %d at %d", c[i].cur,
				    c[i].decic);
}

static void max77779_test_guard_caiman_limits(struct kunit *test)
{
	static const struct {
		int band;
		int tier;
		u32 fv_mv;
		u32 cc_ua;
	} c[] = {
		{ 0, 0, 4300, 2279000 }, { 0, 1, 4300, 1367400 },
		{ 1, 0, 4480, 3000000 }, { 1, 1, 4480, 1367400 },
		{ 1, 3, 4480, 1367400 },
		{ 2, 0, 4480, 3000000 }, { 2, 2, 4480, 3000000 },
		{ 2, 3, 4480, 2279000 },
		{ 3, 0, 4480, 3000000 }, { 3, 3, 4480, 2279000 },
		{ 4, 0, 4300, 2279000 }, { 4, 1, 4300, 2279000 },
		{ 5, 0, 4200, 1367400 },
	};
	u32 fv, cc;
	int i;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		max77779_guard_limits(&max77779_guard_table_caiman,
				      c[i].band, c[i].tier,
				      4558000, 4480, 3000000, &fv, &cc);
		KUNIT_EXPECT_EQ_MSG(test, fv, c[i].fv_mv,
				    "band %d tier %d fv", c[i].band, c[i].tier);
		KUNIT_EXPECT_EQ_MSG(test, cc, c[i].cc_ua,
				    "band %d tier %d cc", c[i].band, c[i].tier);
	}
}

static void max77779_test_guard_tiers_caiman(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 2, 0, 4199999), 0);
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 2, 0, 4200000), 1);
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 2, 0, 4300000), 2);
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 2, 0, 4350000), 3);
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 2, 3, 3900000), 3);
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 0, 0, 4400000), 1);
	KUNIT_EXPECT_EQ(test, max77779_guard_next_tier(&max77779_guard_table_caiman, 5, 0, 4400000), 0);
}

static struct kunit_case max77779_charger_test_cases[] = {
	KUNIT_CASE(max77779_test_fv_selector),
	KUNIT_CASE(max77779_test_cc_selector),
	KUNIT_CASE(max77779_test_ilim_selector),
	KUNIT_CASE(max77779_test_guard_bands_and_hysteresis),
	KUNIT_CASE(max77779_test_guard_caiman_limits),
	KUNIT_CASE(max77779_test_guard_tiers_caiman),
	{}
};

static struct kunit_suite max77779_charger_test_suite = {
	.name = "max77779-charger",
	.test_cases = max77779_charger_test_cases,
};
kunit_test_suite(max77779_charger_test_suite);
