/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_AMLOGIC_COMMON_AMLOGIC_PADCTRL_H_
#define ZEPHYR_SOC_AMLOGIC_COMMON_AMLOGIC_PADCTRL_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/dt-bindings/pinctrl/amlogic-pinctrl-common.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Shared Amlogic PADCTRL access, split by responsibility:
 *
 *   padctrl.c     raw register read-modify-write and the bank layout lookup
 *                 (the "how to touch the registers" layer)
 *   padctrl_pin.c pin multiplexing / bias / drive primitives built on that
 *                 lookup (the "what the pin fields mean" layer)
 *
 * The pin controller, the GPIO bank driver and the GPIO interrupt aggregator
 * all program different fields of the same register block, so they share one
 * lock and one bank description. None of the three drivers depends on another
 * driver: they depend on this SoC-level module.
 */

/* Bias request, independent of the GPIO and pinctrl API encodings. */
enum aml_padctrl_bias {
	AMLOGIC_PADCTRL_BIAS_DISABLE = 0,
	AMLOGIC_PADCTRL_BIAS_PULL_UP,
	AMLOGIC_PADCTRL_BIAS_PULL_DOWN,
};

/*
 * Word offsets of the per-pin registers inside the "gpio" register region
 * of a bank. The devicetree describes only the region base and size; these
 * offsets are fixed by the hardware generation, as in the Linux
 * Amlogic pinctrl driver. One bit per pin unless stated otherwise:
 *
 *   word 0: input value
 *   word 1: output value
 *   word 2: output enable (active low)
 *   word 3: pull enable
 *   word 4: pull up/down direction (1 = pull up)
 *   word amlogic,ds-word: drive strength, 2 bits per pin; this is the only
 *           word whose index differs between SoC generations and it is
 *           passed through the devicetree of the pin controller node
 */
#define AMLOGIC_GPIO_REG_IN_WORD     0U
#define AMLOGIC_GPIO_REG_OUT_WORD    1U
#define AMLOGIC_GPIO_REG_OEN_WORD    2U
#define AMLOGIC_GPIO_REG_PULLEN_WORD 3U
#define AMLOGIC_GPIO_REG_PULL_WORD   4U

/* Byte offsets of the same registers, used by the GPIO bank driver. */
#define AMLOGIC_GPIO_REG_IN_OFFSET  (AMLOGIC_GPIO_REG_IN_WORD * 4U)
#define AMLOGIC_GPIO_REG_OUT_OFFSET (AMLOGIC_GPIO_REG_OUT_WORD * 4U)
#define AMLOGIC_GPIO_REG_OEN_OFFSET (AMLOGIC_GPIO_REG_OEN_WORD * 4U)

/* Raw register access. Used for the bank-local registers of the GPIO
 * driver and for the interrupt aggregator registers. The pull-enable and
 * pull-direction bits must only be changed through
 * aml_padctrl_pin_bias_set(), which writes the direction before enabling
 * the pull.
 */
uint32_t aml_padctrl_read(uintptr_t address);
void aml_padctrl_update(uintptr_t address, uint32_t mask, uint32_t value);
void aml_padctrl_update_xor(uintptr_t address, uint32_t mask);

/* Pin-addressed helpers, implemented on top of the bank layout. */
int aml_padctrl_pinmux_set(uint16_t pin, uint8_t func);
int aml_padctrl_pinmux_gpio(uint16_t pin);

/*
 * Check that a pin can be resolved for a mux update and, when need_pad is
 * true, for a bias or drive-strength update, without writing any register.
 * Used to reject an unrepresentable pin configuration before programming
 * any of its fields.
 */
int aml_padctrl_pin_validate(uint16_t pin, uint8_t func, bool need_pad);
int aml_padctrl_pin_bias_set(uint16_t pin, enum aml_padctrl_bias bias);
int aml_padctrl_pin_drive_set(uint16_t pin, uint8_t strength);

/* Encode a bank-local pin as the global Amlogic pin number. */
static inline uint16_t aml_padctrl_global_pin(uint8_t bank_id, uint8_t pin)
{
	return (uint16_t)AMLOGIC_PIN(bank_id, pin);
}

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_SOC_AMLOGIC_COMMON_AMLOGIC_PADCTRL_H_ */
