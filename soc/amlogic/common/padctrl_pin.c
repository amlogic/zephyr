/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Shared Amlogic PADCTRL pin field primitives.
 *
 * This file is the "what the pin fields mean" layer: it turns a global pin
 * plus a mux function / bias / drive strength into the right register field
 * write, on top of the layout lookups and the locked read-modify-write of
 * padctrl.c. Both the pin controller and the GPIO bank driver need these
 * primitives, so they live in the SoC common layer instead of in either
 * driver.
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/sys/util.h>

#include <amlogic_padctrl_internal.h>

/*
 * Resolve the mux field of a pin, validating the function, the bank group
 * and the field bounds, and write the function when write is true.
 */
static int aml_padctrl_mux_apply(uint16_t pin, uint8_t func, bool write)
{
	const struct aml_padctrl_bank *bank;
	uintptr_t address;
	uint32_t bit;
	uint32_t shift;
	uint32_t mask;
	uint8_t offset;
	int ret;

	if (func > 0xfU) {
		return -EINVAL;
	}

	ret = aml_padctrl_mux_lookup(pin, &bank, &offset);
	if (ret != 0) {
		return ret;
	}

	if (bank->mux_size == 0U) {
		/* A pad without a mux register is always a GPIO, so selecting
		 * GPIO is a no-op while any peripheral function is impossible.
		 */
		return (func == 0U) ? 0 : -ENOTSUP;
	}

	/* 4-bit mux field per pin, laid out from the group pin base. A bank
	 * split into several mux groups restarts the field layout in its own
	 * group, so the bit offset is relative to
	 * the group pin base plus the group shift. Bounds-check the complete
	 * field against the mux region so an inconsistent devicetree cannot
	 * write past the region. The build-time mux-shift check and the
	 * 4-bit pin stride keep every field inside a single 32-bit word.
	 */
	bit = (uint32_t)bank->mux_shift + (uint32_t)(offset - bank->pin_base) * 4U;
	if (bit + 4U > (uint32_t)bank->mux_size * 8U) {
		return -EINVAL;
	}

	if (!write) {
		return 0;
	}

	address = aml_padctrl_field_address(bank->mux_base, bit, &shift);
	mask = (uint32_t)GENMASK(shift + 3U, shift);
	aml_padctrl_update(address, mask, (uint32_t)FIELD_PREP(mask, func));

	return 0;
}

int aml_padctrl_pinmux_set(uint16_t pin, uint8_t func)
{
	return aml_padctrl_mux_apply(pin, func, true);
}

int aml_padctrl_pinmux_gpio(uint16_t pin)
{
	return aml_padctrl_pinmux_set(pin, 0U);
}

int aml_padctrl_pin_validate(uint16_t pin, uint8_t func, bool need_pad)
{
	const struct aml_padctrl_bank *bank;
	uint8_t offset;
	int ret;

	ret = aml_padctrl_mux_apply(pin, func, false);
	if (ret != 0) {
		return ret;
	}

	if (!need_pad) {
		return 0;
	}

	return aml_padctrl_pad_lookup(pin, &bank, &offset);
}

int aml_padctrl_pin_bias_set(uint16_t pin, enum aml_padctrl_bias bias)
{
	const struct aml_padctrl_bank *bank;
	uintptr_t dir_address;
	uintptr_t enable_address;
	uint32_t dir_shift;
	uint32_t enable_shift;
	uint8_t offset;
	int ret;

	ret = aml_padctrl_pad_lookup(pin, &bank, &offset);
	if (ret != 0) {
		return ret;
	}

	/* 1-bit pull-enable and 1-bit pull-direction per pin, indexed by
	 * the bank-local pin so a split group shares the pull registers of
	 * its whole bank.
	 */
	enable_address = aml_padctrl_field_address(
		bank->gpio_base, AMLOGIC_GPIO_REG_PULLEN_WORD * 32U + (uint32_t)offset,
		&enable_shift);

	switch (bias) {
	case AMLOGIC_PADCTRL_BIAS_DISABLE:
		/* Keep the direction bit: it has no effect while the
		 * pull-enable bit is clear, and a later enable writes the
		 * direction before setting the enable bit.
		 */
		aml_padctrl_update(enable_address, BIT(enable_shift), 0U);
		return 0;
	case AMLOGIC_PADCTRL_BIAS_PULL_UP:
	case AMLOGIC_PADCTRL_BIAS_PULL_DOWN:
		break;
	default:
		/* Reject pull-up + pull-down and disable + pull combinations. */
		return -EINVAL;
	}

	/* Program the direction before enabling the pull so the pin never
	 * sees an enabled pull with a stale direction. The direction bit is
	 * 1 for pull-up and 0 for pull-down in the shared bank layout (word 4
	 * in amlogic_padctrl.h); only the drive-strength word differs between
	 * SoC generations. Both writes happen under one lock acquisition so
	 * another context cannot interleave a partial pull configuration of
	 * the same pin.
	 */
	dir_address = aml_padctrl_field_address(
		bank->gpio_base, AMLOGIC_GPIO_REG_PULL_WORD * 32U + (uint32_t)offset, &dir_shift);
	aml_padctrl_update_pair(dir_address, BIT(dir_shift),
				bias == AMLOGIC_PADCTRL_BIAS_PULL_DOWN ? 0U : BIT(dir_shift),
				enable_address, BIT(enable_shift), BIT(enable_shift));

	return 0;
}

int aml_padctrl_pin_drive_set(uint16_t pin, uint8_t strength)
{
	const struct aml_padctrl_bank *bank;
	uintptr_t address;
	uint32_t shift;
	uint32_t mask;
	uint8_t offset;
	int ret;

	if (strength > AMLOGIC_DRV_LEVEL_MAX) {
		return -EINVAL;
	}

	ret = aml_padctrl_pad_lookup(pin, &bank, &offset);
	if (ret != 0) {
		return ret;
	}

	/* 2-bit drive-strength register per pin, indexed by the bank-local
	 * pin. The field always starts at an even bit offset, so it never
	 * crosses a 32-bit word boundary. The word index differs between
	 * SoC generations and comes from the "amlogic,ds-word" property.
	 */
	address = aml_padctrl_field_address(bank->gpio_base,
					    bank->ds_word * 32U + (uint32_t)offset * 2U, &shift);
	mask = (uint32_t)GENMASK(shift + 1U, shift);
	aml_padctrl_update(address, mask, (uint32_t)FIELD_PREP(mask, strength));

	return 0;
}
