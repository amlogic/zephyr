/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Shared Amlogic PADCTRL layout and raw register access.
 *
 * This file is the "how to touch the registers" layer: it builds the bank
 * table from the amlogic,gpio and amlogic,pinctrl-bank children of the pin
 * controller nodes, resolves a global pin to its group
 * and serializes every read-modify-write cycle through one lock. The pin
 * field primitives (mux / bias / drive) are in padctrl_pin.c.
 *
 * The pin controller, the GPIO bank drivers and the GPIO interrupt
 * aggregator program different fields of the same register block, so they
 * all reach it through this one module and none of them depends on another
 * driver. All enabled pin controller nodes feed one bank table; the bank ids
 * are globally unique, so a global pin resolves to exactly one window.
 */

#define DT_DRV_COMPAT amlogic_pinctrl

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <amlogic_padctrl_internal.h>

LOG_MODULE_REGISTER(aml_padctrl, CONFIG_AMLOGIC_PADCTRL_LOG_LEVEL);

/*
 * The per-pin register words of the "gpio" region are defined once in
 * <amlogic_padctrl.h>. Their offsets are fixed by the hardware generation;
 * only the drive-strength word index differs between SoC generations.
 */

/* "amlogic,ds-word" of a pin controller node (not an instance number). */
#define AMLOGIC_PADCTRL_DS_WORD(node_id) DT_PROP(node_id, amlogic_ds_word)

/* "amlogic,mux-shift" of a bank or mux-only group node; 0 when absent. */
#define AMLOGIC_PADCTRL_MUX_SHIFT(node_id) DT_PROP_OR(node_id, amlogic_mux_shift, 0)

/*
 * A bank table entry is built from one amlogic,gpio bank or one
 * amlogic,pinctrl-bank mux-only group, both children of an amlogic,pinctrl
 * node.
 *
 * The amlogic,gpio bank carries the bank id as the pinctrl base in its
 * single gpio-ranges entry (first cell = GPIO base, second cell = pinctrl
 * base = bank id << 8, third cell = pin count) and the register windows in
 * the named "gpio" and "mux" regions. It covers the whole bank, so its
 * bank-local pin base is 0 and the gpio-ranges GPIO base must be 0 too:
 * the bank table stores bank-local pin bases, not GPIO controller
 * numbering offsets. The amlogic,pinctrl-bank group is not a
 * GPIO controller and carries the bank id, pin base and pin count
 * explicitly; it only maps a "mux" region, while pull and drive-strength
 * stay with the amlogic,gpio sibling that describes the whole bank.
 *
 * Pin states and the interrupt aggregator are children too but do not carry
 * one of these compatibles, so they are skipped. DT_FOREACH_CHILD() expands
 * its callback without separators, so the callback itself must emit the
 * trailing comma required by the array initializer.
 */
#define AMLOGIC_PADCTRL_GPIO_BANK_ENTRY(node_id)                                                   \
	{                                                                                          \
		.bank_id =                                                                         \
			(uint8_t)FIELD_GET(AMLOGIC_PIN_BANK_MASK,                                  \
					   DT_PHA_BY_IDX(node_id, gpio_ranges, 0, pinctrl_base)),  \
		.pin_base = 0U,                                                                    \
		.pin_count = (uint8_t)DT_PHA_BY_IDX(node_id, gpio_ranges, 0, count),               \
		.ds_word = (uint8_t)AMLOGIC_PADCTRL_DS_WORD(DT_PARENT(node_id)),                   \
		.mux_size = (uint16_t)DT_REG_SIZE_BY_NAME_OR(node_id, mux, 0U),                    \
		.gpio_base = DT_REG_ADDR_BY_NAME(node_id, gpio),                                   \
		.mux_base = DT_REG_ADDR_BY_NAME_OR(node_id, mux, 0),                               \
		.mux_shift = AMLOGIC_PADCTRL_MUX_SHIFT(node_id),                                   \
		.has_gpio = true,                                                                  \
	},

#define AMLOGIC_PADCTRL_MUX_BANK_ENTRY(node_id)                                                    \
	{                                                                                          \
		.bank_id = (uint8_t)DT_PROP(node_id, amlogic_bank_id),                             \
		.pin_base = (uint8_t)DT_PROP(node_id, amlogic_pin_base),                           \
		.pin_count = (uint8_t)DT_PROP(node_id, amlogic_pin_count),                         \
		.ds_word = (uint8_t)AMLOGIC_PADCTRL_DS_WORD(DT_PARENT(node_id)),                   \
		.mux_size = (uint16_t)DT_REG_SIZE_BY_NAME(node_id, mux),                           \
		.gpio_base = 0,                                                                    \
		.mux_base = DT_REG_ADDR_BY_NAME(node_id, mux),                                     \
		.mux_shift = AMLOGIC_PADCTRL_MUX_SHIFT(node_id),                                   \
		.has_gpio = false,                                                                 \
	},

#define AMLOGIC_PADCTRL_BANK_OR_NOTHING(node_id)                                                   \
	COND_CODE_1(DT_NODE_HAS_COMPAT(node_id, amlogic_gpio), \
		    (AMLOGIC_PADCTRL_GPIO_BANK_ENTRY(node_id)), \
		    (COND_CODE_1( \
			     DT_NODE_HAS_COMPAT(node_id, \
						amlogic_pinctrl_bank), \
			     (AMLOGIC_PADCTRL_MUX_BANK_ENTRY(node_id)), ())))

#define AMLOGIC_PADCTRL_INST_BANKS(inst)                                                           \
	DT_FOREACH_CHILD(DT_DRV_INST(inst), AMLOGIC_PADCTRL_BANK_OR_NOTHING)

static const struct aml_padctrl_bank aml_padctrl_banks[] = {
	DT_INST_FOREACH_STATUS_OKAY(AMLOGIC_PADCTRL_INST_BANKS)};

BUILD_ASSERT(ARRAY_SIZE(aml_padctrl_banks) > 0,
	     "The pin controller needs at least one PADCTRL bank child");

/*
 * Build-time checks on the bank description.
 *
 * amlogic,gpio bank:
 *   - the pin count and pinctrl base come from gpio-ranges; the GPIO base
 *     (first cell) must be 0 because the group covers the whole bank from
 *     bank-local pin 0 and the bank table stores bank-local pin bases;
 *   - "ngpios" must equal the gpio-ranges pin count;
 *   - the "gpio" region is required and must cover the pull-enable, pull
 *     direction and drive-strength registers of the whole bank (this is
 *     checkable because the pull and drive-strength fields stay contiguous
 *     across a split bank);
 *   - the drive-strength word index must lie past the fixed per-pin words so
 *     the two fields do not overlap;
 *   - the "mux" region is optional for a pad without a mux register, but if
 *     the node has a second reg entry, reg-names must actually contain "mux";
 *   - amlogic,mux-shift must be a 4-bit aligned offset inside the first mux
 *     word.
 *
 * amlogic,pinctrl-bank mux-only group:
 *   - the bank id, pin base and pin count are explicit properties;
 *   - the "mux" region is required and non-empty;
 *   - amlogic,mux-shift must be a 4-bit aligned offset inside the first mux
 *     word.
 *
 * The "mux" window is only checked for a minimum size: when a bank is split
 * into several mux groups, the "mux" region of the whole-bank
 * group covers only part of the pins and the covered part cannot be derived
 * at preprocessing time; padctrl_pin.c bounds-checks the mux bit offset
 * against the region size at run time.
 *
 * The entry macros use _OR reads for the optional regions so a missing
 * region falls back to 0; the checks below require the mandatory names, so
 * a typo in reg-names fails the build instead of silently disabling the
 * bank.
 */
/*
 * The input, output, output-enable, pull-enable and pull-direction words
 * hold one bit per pin in a single 32-bit word, so a bank has at most 32
 * pins. The drive-strength word holds 2 bits per pin and spans up to two
 * 32-bit words.
 */
#define AMLOGIC_PADCTRL_BANK_MAX_PINS            32U
/* Number of "gpio" region words needed by the pull fields. */
#define AMLOGIC_PADCTRL_PULL_WORDS               (AMLOGIC_GPIO_REG_PULL_WORD + 1U)
/* Number of "gpio" region words needed by the drive-strength fields. */
#define AMLOGIC_PADCTRL_DS_WORDS(ds_word, count) ((ds_word) + (((count) * 2U + 31U) / 32U))

/*
 * The mux field is 4 bits wide and each pin advances by 4 bits from the
 * group pin base, so a 4-bit aligned shift keeps every field inside one
 * 32-bit word. amlogic,mux-shift is stored in a uint8_t and must point
 * inside the first word of the "mux" region: values outside that range
 * would address a later word or truncate in the bank entry.
 */
#define AMLOGIC_PADCTRL_MUX_SHIFT_CHECKS(node_id)                                                  \
	BUILD_ASSERT(AMLOGIC_PADCTRL_MUX_SHIFT(node_id) >= 0 &&                                    \
			     AMLOGIC_PADCTRL_MUX_SHIFT(node_id) < 32 &&                            \
			     (AMLOGIC_PADCTRL_MUX_SHIFT(node_id) % 4) == 0,                        \
		     "mux shift must be 4-bit aligned within the first mux word")

#define AMLOGIC_PADCTRL_GPIO_BANK_CHECKS(node_id)                                                  \
	BUILD_ASSERT(DT_PROP_LEN(node_id, gpio_ranges) == 1U,                                      \
		     "gpio-ranges must contain a single entry");                                   \
	BUILD_ASSERT(DT_PHA_BY_IDX(node_id, gpio_ranges, 0, count) > 0U,                           \
		     "bank pin count out of range");                                               \
	BUILD_ASSERT(DT_PROP(node_id, ngpios) == DT_PHA_BY_IDX(node_id, gpio_ranges, 0, count),    \
		     "ngpios must match the gpio-ranges pin count");                               \
	BUILD_ASSERT((DT_PHA_BY_IDX(node_id, gpio_ranges, 0, pinctrl_base) & ~BIT_MASK(16)) == 0U, \
		     "bank id out of range");                                                      \
	BUILD_ASSERT((DT_PHA_BY_IDX(node_id, gpio_ranges, 0, pinctrl_base) &                       \
		      AMLOGIC_PIN_OFFSET_MASK) == 0U,                                              \
		     "pinctrl-base must be bank id << 8");                                         \
	BUILD_ASSERT(DT_PHA_BY_IDX(node_id, gpio_ranges, 0, gpio_base) == 0U,                      \
		     "gpio-ranges gpio-base must be 0");                                           \
	BUILD_ASSERT(DT_PHA_BY_IDX(node_id, gpio_ranges, 0, count) <=                              \
			     AMLOGIC_PADCTRL_BANK_MAX_PINS,                                        \
		     "bank pin count too large");                                                  \
	BUILD_ASSERT(DT_REG_HAS_NAME(node_id, gpio), "GPIO bank is missing the gpio reg region");  \
	BUILD_ASSERT(DT_NUM_REGS(node_id) == 1U || DT_REG_HAS_NAME(node_id, mux),                  \
		     "reg-names must contain mux for the second reg entry");                       \
	BUILD_ASSERT(DT_REG_SIZE_BY_NAME(node_id, gpio) >=                                         \
			     MAX(AMLOGIC_PADCTRL_DS_WORDS(                                         \
					 AMLOGIC_PADCTRL_DS_WORD(DT_PARENT(node_id)),              \
					 DT_PHA_BY_IDX(node_id, gpio_ranges, 0, count)),           \
				 AMLOGIC_PADCTRL_PULL_WORDS) *                                     \
				     4U,                                                           \
		     "gpio window does not cover the pull and drive-strength registers");          \
	BUILD_ASSERT(DT_REG_SIZE_BY_NAME_OR(node_id, mux, 0U) == 0U ||                             \
			     DT_REG_SIZE_BY_NAME_OR(node_id, mux, 0U) >= 4U,                       \
		     "mux window is empty");                                                       \
	AMLOGIC_PADCTRL_MUX_SHIFT_CHECKS(node_id)

#define AMLOGIC_PADCTRL_MUX_BANK_CHECKS(node_id)                                                   \
	BUILD_ASSERT(DT_PROP(node_id, amlogic_pin_count) > 0U, "bank pin count out of range");     \
	BUILD_ASSERT(DT_PROP(node_id, amlogic_pin_count) <= AMLOGIC_PADCTRL_BANK_MAX_PINS,         \
		     "bank pin count too large");                                                  \
	BUILD_ASSERT(DT_PROP(node_id, amlogic_bank_id) <= 0xffU, "bank id out of range");          \
	BUILD_ASSERT(DT_PROP(node_id, amlogic_pin_base) >= 0 &&                                    \
			     DT_PROP(node_id, amlogic_pin_base) +                                  \
					     DT_PROP(node_id, amlogic_pin_count) <=                \
				     AMLOGIC_PADCTRL_BANK_MAX_PINS,                                \
		     "pin group is out of its bank");                                              \
	BUILD_ASSERT(DT_REG_HAS_NAME(node_id, mux),                                                \
		     "mux-only group is missing the mux reg region");                              \
	BUILD_ASSERT(DT_REG_SIZE_BY_NAME(node_id, mux) >= 4U, "mux window is empty");              \
	AMLOGIC_PADCTRL_MUX_SHIFT_CHECKS(node_id)

/*
 * Gate the checks to the two bank compatibles: pin states and the
 * interrupt aggregator have neither gpio-ranges nor named register
 * regions, so their checks would fail macro expansion. IF_ENABLED() is
 * not usable here because its condition must be a single 0/1 token, not
 * an expression.
 */
#define AMLOGIC_PADCTRL_BANK_ASSERT(node_id)                                                       \
	COND_CODE_1(DT_NODE_HAS_COMPAT(node_id, amlogic_gpio), \
		    (AMLOGIC_PADCTRL_GPIO_BANK_CHECKS(node_id);), \
		    (COND_CODE_1(DT_NODE_HAS_COMPAT(node_id, \
						amlogic_pinctrl_bank), \
				 (AMLOGIC_PADCTRL_MUX_BANK_CHECKS(node_id);), \
				 ())))

#define AMLOGIC_PADCTRL_INST_ASSERTS(inst)                                                         \
	BUILD_ASSERT(AMLOGIC_PADCTRL_DS_WORD(DT_DRV_INST(inst)) > AMLOGIC_GPIO_REG_PULL_WORD,      \
		     "drive-strength word overlaps the per-pin words");                            \
	BUILD_ASSERT(AMLOGIC_PADCTRL_DS_WORD(DT_DRV_INST(inst)) <= 0xffU,                          \
		     "drive-strength word index out of range");                                    \
	DT_FOREACH_CHILD(DT_DRV_INST(inst), AMLOGIC_PADCTRL_BANK_ASSERT)

DT_INST_FOREACH_STATUS_OKAY(AMLOGIC_PADCTRL_INST_ASSERTS)

static struct k_spinlock aml_padctrl_lock;

uint32_t aml_padctrl_read(uintptr_t address)
{
	return sys_read32(address);
}

void aml_padctrl_update(uintptr_t address, uint32_t mask, uint32_t value)
{
	uint32_t reg;
	uint32_t new_value;
	k_spinlock_key_t key;

	key = k_spin_lock(&aml_padctrl_lock);
	reg = sys_read32(address);
	new_value = (reg & ~mask) | (value & mask);
	sys_write32(new_value, address);
	k_spin_unlock(&aml_padctrl_lock, key);

	/* Both the GPIO and the pin controller drivers reach the PADCTRL
	 * registers through the update helpers, so this is the place that
	 * shows the value actually written to hardware. Like the other update
	 * helpers, the log runs after the unlock: the logged values are
	 * snapshots captured under the lock, and a slow log backend must not
	 * extend the spinlocked section.
	 */
	LOG_DBG("write 0x%08lx: 0x%08x & ~0x%08x | 0x%08x -> 0x%08x", (unsigned long)address,
		(unsigned int)reg, (unsigned int)mask, (unsigned int)value,
		(unsigned int)new_value);
}

void aml_padctrl_update_pair(uintptr_t address0, uint32_t mask0, uint32_t value0,
			     uintptr_t address1, uint32_t mask1, uint32_t value1)
{
	uint32_t reg0;
	uint32_t new0;
	uint32_t reg1;
	uint32_t new1;
	k_spinlock_key_t key;

	key = k_spin_lock(&aml_padctrl_lock);
	reg0 = sys_read32(address0);
	new0 = (reg0 & ~mask0) | (value0 & mask0);
	sys_write32(new0, address0);
	reg1 = sys_read32(address1);
	new1 = (reg1 & ~mask1) | (value1 & mask1);
	sys_write32(new1, address1);
	k_spin_unlock(&aml_padctrl_lock, key);

	LOG_DBG("write 0x%08lx: 0x%08x & ~0x%08x | 0x%08x -> 0x%08x", (unsigned long)address0,
		(unsigned int)reg0, (unsigned int)mask0, (unsigned int)value0, (unsigned int)new0);
	LOG_DBG("write 0x%08lx: 0x%08x & ~0x%08x | 0x%08x -> 0x%08x", (unsigned long)address1,
		(unsigned int)reg1, (unsigned int)mask1, (unsigned int)value1, (unsigned int)new1);
}

void aml_padctrl_update_xor(uintptr_t address, uint32_t mask)
{
	uint32_t reg;
	uint32_t new_value;
	k_spinlock_key_t key;

	key = k_spin_lock(&aml_padctrl_lock);
	reg = sys_read32(address);
	new_value = reg ^ mask;
	sys_write32(new_value, address);
	k_spin_unlock(&aml_padctrl_lock, key);

	LOG_DBG("xor 0x%08lx: 0x%08x ^ 0x%08x -> 0x%08x", (unsigned long)address, (unsigned int)reg,
		(unsigned int)mask, (unsigned int)new_value);
}

/*
 * Shared resolution: a pin belongs to a group when its bank id matches and
 * its bank-local offset falls inside [pin_base, pin_base + pin_count). A
 * bank may be split into several mux groups; among the groups that provide
 * the wanted region, the smallest (most specific) one wins, so a split-out
 * group overrides the whole-bank group for the pins it covers. When two
 * candidates have the same pin count, the first one in the bank table wins.
 *
 * A mux request prefers a group with a "mux" region and only falls back to
 * a group without one when no such group covers the pin: a pad with no mux
 * register is always a GPIO, and padctrl_pin.c turns function 0 into a
 * no-op for it. The pull and drive-strength lookups still need a group with
 * a "gpio" region.
 *
 * Both lookups return the bank-local pin. The mux field is laid out
 * relative to the group pin base (see padctrl_pin.c); the pull and
 * drive-strength fields stay contiguous and are indexed by the bank-local
 * pin itself.
 */
static int aml_padctrl_group_lookup(uint16_t pin, bool want_mux,
				    const struct aml_padctrl_bank **bank, uint8_t *offset)
{
	uint8_t bank_id = (uint8_t)FIELD_GET(AMLOGIC_PIN_BANK_MASK, pin);
	uint8_t pin_offset = (uint8_t)FIELD_GET(AMLOGIC_PIN_OFFSET_MASK, pin);
	const struct aml_padctrl_bank *match = NULL;
	const struct aml_padctrl_bank *fallback = NULL;

	for (size_t index = 0U; index < ARRAY_SIZE(aml_padctrl_banks); ++index) {
		const struct aml_padctrl_bank *candidate = &aml_padctrl_banks[index];

		if (candidate->bank_id != bank_id || pin_offset < candidate->pin_base ||
		    (pin_offset - candidate->pin_base) >= candidate->pin_count) {
			continue;
		}

		if (!want_mux && !candidate->has_gpio) {
			continue;
		}

		if (want_mux && candidate->mux_size == 0U) {
			if (fallback == NULL) {
				fallback = candidate;
			} else if (candidate->pin_count < fallback->pin_count) {
				fallback = candidate;
			} else if (candidate->pin_count == fallback->pin_count) {
				LOG_WRN_ONCE("pin 0x%04x covered by fallback groups of equal size "
					     "(bank %u); devicetree child order decides",
					     (unsigned int)pin, (unsigned int)bank_id);
			}
			continue;
		}

		if (match == NULL) {
			match = candidate;
		} else if (candidate->pin_count < match->pin_count) {
			match = candidate;
		} else if (candidate->pin_count == match->pin_count) {
			LOG_WRN_ONCE("pin 0x%04x covered by groups of equal size "
				     "(bank %u); devicetree child order decides",
				     (unsigned int)pin, (unsigned int)bank_id);
		}
	}

	if (match == NULL) {
		match = fallback;
	}

	if (match == NULL) {
		return -EINVAL;
	}

	*bank = match;
	*offset = pin_offset;

	return 0;
}

int aml_padctrl_mux_lookup(uint16_t pin, const struct aml_padctrl_bank **bank, uint8_t *offset)
{
	return aml_padctrl_group_lookup(pin, true, bank, offset);
}

int aml_padctrl_pad_lookup(uint16_t pin, const struct aml_padctrl_bank **bank, uint8_t *offset)
{
	return aml_padctrl_group_lookup(pin, false, bank, offset);
}
