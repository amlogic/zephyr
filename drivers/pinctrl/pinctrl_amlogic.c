/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Amlogic PADCTRL pin controller.
 *
 * This driver implements the pin multiplexing / pin configuration API. The
 * PADCTRL registers are shared with the GPIO bank drivers and the GPIO
 * interrupt aggregator, so the register access and the bank layout live in
 * the SoC-level aml_padctrl helper instead of in this driver.
 *
 * The PADCTRL register windows come from the amlogic,pinctrl devicetree
 * nodes and the per-bank "mux" / "gpio" register ranges from their
 * amlogic,gpio children, so the layout has a single source of truth.
 * SoC pin numbering and the encoded configuration layout come from the SoC
 * dt-bindings header.
 */

#include <errno.h>

#include <zephyr/drivers/pinctrl.h>
#include <zephyr/dt-bindings/pinctrl/amlogic-pinctrl-common.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <amlogic_padctrl.h>

LOG_MODULE_REGISTER(pinctrl_aml, CONFIG_PINCTRL_LOG_LEVEL);

/*
 * Runtime bias request flags taken by the pinctrl decoder. They are the DTS
 * encoding bits shifted down by AMLOGIC_PIN_CFG_BIAS_SHIFT, so the two
 * representations cannot drift apart.
 */
#define AMLOGIC_PIN_BIAS_DISABLE   (AMLOGIC_PIN_CFG_BIAS_DISABLE >> AMLOGIC_PIN_CFG_BIAS_SHIFT)
#define AMLOGIC_PIN_BIAS_PULL_UP   (AMLOGIC_PIN_CFG_BIAS_PULL_UP >> AMLOGIC_PIN_CFG_BIAS_SHIFT)
#define AMLOGIC_PIN_BIAS_PULL_DOWN (AMLOGIC_PIN_CFG_BIAS_PULL_DOWN >> AMLOGIC_PIN_CFG_BIAS_SHIFT)

static int aml_pin_bias_decode(uint8_t bias, enum aml_padctrl_bias *request)
{
	switch (bias) {
	case AMLOGIC_PIN_BIAS_DISABLE:
		*request = AMLOGIC_PADCTRL_BIAS_DISABLE;
		return 0;
	case AMLOGIC_PIN_BIAS_PULL_UP:
		*request = AMLOGIC_PADCTRL_BIAS_PULL_UP;
		return 0;
	case AMLOGIC_PIN_BIAS_PULL_DOWN:
		*request = AMLOGIC_PADCTRL_BIAS_PULL_DOWN;
		return 0;
	default:
		/* Reject pull-up + pull-down and disable + pull combinations. */
		return -EINVAL;
	}
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt, uintptr_t reg)
{
	int ret;

	/*
	 * The PADCTRL windows are described by the enabled amlogic,pinctrl
	 * nodes and resolved per bank, so the optional register argument is
	 * not used. pinctrl_dev_config.reg holds DT_REG_ADDR() of the consumer
	 * node, not the controller base.
	 */
	ARG_UNUSED(reg);

	if ((pins == NULL) && (pin_cnt != 0U)) {
		LOG_ERR("pin configuration array is NULL");
		return -EINVAL;
	}

	/*
	 * Pins are programmed in order and a failure stops the loop; pins
	 * configured by earlier iterations keep their settings, matching the
	 * generic pinctrl API, which has no rollback hook. Decode checks and
	 * the pin/bank lookups are done before the first register write of a
	 * pin, so a malformed encoding or an unrepresentable pin fails without
	 * leaving that pin half configured.
	 */
	for (uint8_t index = 0U; index < pin_cnt; ++index) {
		uint32_t pin_cfg = pins[index];
		uint16_t pin;
		uint8_t func;
		uint8_t bias;
		uint8_t drv;
		enum aml_padctrl_bias request = AMLOGIC_PADCTRL_BIAS_DISABLE;

		/* AML_PINMUX() encodes out-of-range arguments as this value;
		 * reserved bits above the defined fields are rejected too.
		 */
		if ((pin_cfg == AMLOGIC_PIN_CFG_INVALID) ||
		    ((pin_cfg & ~AMLOGIC_PIN_CFG_VALID_MASK) != 0U)) {
			LOG_ERR("invalid pin config 0x%08x", (unsigned int)pin_cfg);
			return -EINVAL;
		}

		pin = (uint16_t)FIELD_GET(AMLOGIC_PIN_CFG_PIN_MASK, pin_cfg);
		func = (uint8_t)FIELD_GET(AMLOGIC_PIN_CFG_FUNC_MASK, pin_cfg);
		bias = (uint8_t)FIELD_GET(AMLOGIC_PIN_CFG_BIAS_MASK, pin_cfg);
		drv = (uint8_t)FIELD_GET(AMLOGIC_PIN_CFG_DRV_MASK, pin_cfg);

		/* Encoded drive strength is level + 1: 0 means unset, 1..4
		 * are valid and 5..7 (including the reserved value 7 that
		 * AMLOGIC_PIN_CFG_DRV() produces for an out-of-range level)
		 * are rejected.
		 */
		if (drv > AMLOGIC_PIN_CFG_DRV_ENCODED_MAX) {
			LOG_ERR("invalid drive strength 0x%x in pin config 0x%08x",
				(unsigned int)drv, (unsigned int)pin_cfg);
			return -EINVAL;
		}

		if (bias != 0U) {
			ret = aml_pin_bias_decode(bias, &request);
			if (ret != 0) {
				LOG_ERR("invalid bias 0x%x in pin config 0x%08x",
					(unsigned int)bias, (unsigned int)pin_cfg);
				return ret;
			}
		}

		ret = aml_padctrl_pin_validate(pin, func, (bias != 0U) || (drv != 0U));
		if (ret != 0) {
			LOG_ERR("pin 0x%04x cannot be configured for config 0x%08x: %d",
				(unsigned int)pin, (unsigned int)pin_cfg, ret);
			return ret;
		}

		ret = aml_padctrl_pinmux_set(pin, func);
		if (ret != 0) {
			LOG_ERR("pin 0x%04x mux 0x%x failed for config 0x%08x: %d",
				(unsigned int)pin, (unsigned int)func, (unsigned int)pin_cfg, ret);
			return ret;
		}

		if (bias != 0U) {
			ret = aml_padctrl_pin_bias_set(pin, request);
			if (ret != 0) {
				LOG_ERR("pin 0x%04x bias 0x%x failed for config 0x%08x: %d",
					(unsigned int)pin, (unsigned int)bias,
					(unsigned int)pin_cfg, ret);
				return ret;
			}
		}

		if (drv != 0U) {
			ret = aml_padctrl_pin_drive_set(pin, drv - 1U);
			if (ret != 0) {
				LOG_ERR("pin 0x%04x drive 0x%x failed for config 0x%08x: %d",
					(unsigned int)pin, (unsigned int)drv, (unsigned int)pin_cfg,
					ret);
				return ret;
			}
		}
	}

	return 0;
}
