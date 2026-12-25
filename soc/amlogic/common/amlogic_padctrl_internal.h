/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_AMLOGIC_COMMON_AMLOGIC_PADCTRL_INTERNAL_H_
#define ZEPHYR_SOC_AMLOGIC_COMMON_AMLOGIC_PADCTRL_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>

#include <amlogic_padctrl.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Private interface between the bank layout layer (padctrl.c) and the pin
 * field layer (padctrl_pin.c). Not for driver use.
 */

/*
 * One pin group of a PADCTRL controller, described either by an
 * amlogic,gpio child (a bank that also backs a GPIO controller) or by an
 * amlogic,pinctrl-bank child (a mux-only group) of an amlogic,pinctrl
 * node.
 *
 * The description follows the Amlogic pin controller scheme: a GPIO bank
 * carries the named "gpio" and "mux" register regions, gpio-ranges and
 * ngpios, while a mux-only group carries the bank id, pin base and pin
 * count explicitly plus a "mux" region. The per-pin register words inside
 * the "gpio" region are fixed offsets known to the driver, except for the
 * drive-strength word which differs between SoC generations and travels
 * through the "amlogic,ds-word" property of the pin controller node.
 *
 * A hardware bank whose mux fields are not contiguous in the mux registers
 * is described by a mux-only group covering the split-out pins. The two
 * lookups below then resolve the same
 * pin to different groups: the mux field comes from the most specific
 * (smallest) group that has a "mux" region, while the pull and
 * drive-strength fields come from the group that owns the "gpio" region of
 * the whole bank.
 */
struct aml_padctrl_bank {
	/* Bank id, the AMLOGIC_GPIO_<name> value from the SoC header. */
	uint8_t bank_id;
	/* First bank-local pin of the group and number of pins it covers. */
	uint8_t pin_base;
	uint8_t pin_count;
	/* Word index of the 2-bit drive-strength register inside the "gpio"
	 * region, from the "amlogic,ds-word" property of the pin controller
	 * node.
	 */
	uint8_t ds_word;
	/* Size of the "mux" register region in bytes, 0 when the group has
	 * none.
	 */
	uint16_t mux_size;
	/* Base of the "gpio" register region of the group, valid when
	 * has_gpio is true.
	 */
	uintptr_t gpio_base;
	/* Base of the "mux" register region of the group. Valid when
	 * mux_size is non-zero; it may be the window base itself (offset 0).
	 */
	uintptr_t mux_base;
	/* Bit offset of the first mux field inside the mux region. Normally
	 * 0; a pad whose mux field shares a word with another bank keeps its
	 * field at a non-zero offset.
	 */
	uint8_t mux_shift;
	/* True when the group has a "gpio" register region; a mux-only group
	 * does not.
	 */
	bool has_gpio;
};

/*
 * Resolve a global pin number to the group that owns its mux field and
 * return the bank-local pin offset. Picks the most specific (smallest)
 * group with a "mux" region covering the pin, and falls back to the most
 * specific group without one only when no such group exists. Equal-sized
 * candidates resolve to the first matching bank table entry (devicetree
 * child order). Returns -EINVAL when no group covers the pin.
 */
int aml_padctrl_mux_lookup(uint16_t pin, const struct aml_padctrl_bank **bank, uint8_t *offset);

/*
 * Resolve a global pin number to the group that owns the "gpio" region of
 * its bank and return the bank-local pin offset. Returns -EINVAL when no
 * such group exists (a mux-only group has no "gpio" region).
 */
int aml_padctrl_pad_lookup(uint16_t pin, const struct aml_padctrl_bank **bank, uint8_t *offset);

/* Address and bit offset of a per-pin field inside a register region. */
static inline uintptr_t aml_padctrl_field_address(uintptr_t base, uint32_t bit, uint32_t *shift)
{
	*shift = bit % 32U;

	return base + (uintptr_t)(bit / 32U) * sizeof(uint32_t);
}

/*
 * Perform two single-word read-modify-write cycles under one lock so that
 * another context cannot interleave a write between them. Both triples have
 * the same semantics as aml_padctrl_update() and the first write completes
 * before the second one starts.
 */
void aml_padctrl_update_pair(uintptr_t address0, uint32_t mask0, uint32_t value0,
			     uintptr_t address1, uint32_t mask1, uint32_t value1);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_SOC_AMLOGIC_COMMON_AMLOGIC_PADCTRL_INTERNAL_H_ */
