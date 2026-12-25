/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_AMLOGIC_PINCTRL_COMMON_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_AMLOGIC_PINCTRL_COMMON_H_

#include <zephyr/dt-bindings/dt-util.h>

/*
 * SoC-independent Amlogic pin controller description, the single
 * dt-bindings header shared by all Amlogic SoCs (comparable to the Linux
 * dt-bindings/pinctrl/amlogic,pinctrl.h header).
 *
 * Everything here is shared by all Amlogic SoCs and is safe for the
 * devicetree preprocessor: no CONFIG_* symbols and no devicetree macros.
 *
 * There are deliberately no per-pin macros (GPIOX_0 and the like): a pin
 * configuration names its bank and offset directly through
 * AML_PINMUX(bank, offset, mode), and the bank register windows live in
 * the amlogic,gpio devicetree nodes of the SoC.
 */

/*
 * Global bank ids. Banks 0..30 use the numbering shared with the Linux
 * dt-bindings/pinctrl/amlogic,pinctrl.h header, so a pinmux value built
 * from one of those banks has the same meaning in both trees. Bank ids
 * above that range are Amlogic extensions. A bank id becomes meaningful
 * together with the bank nodes of the SoC devicetree; each SoC uses a
 * subset of the namespace.
 */

/* Normal PIN bank */
#define AMLOGIC_GPIO_A 0U
#define AMLOGIC_GPIO_B 1U
#define AMLOGIC_GPIO_C 2U
#define AMLOGIC_GPIO_D 3U
#define AMLOGIC_GPIO_E 4U
#define AMLOGIC_GPIO_F 5U
#define AMLOGIC_GPIO_G 6U
#define AMLOGIC_GPIO_H 7U
#define AMLOGIC_GPIO_I 8U
#define AMLOGIC_GPIO_J 9U
#define AMLOGIC_GPIO_K 10U
#define AMLOGIC_GPIO_L 11U
#define AMLOGIC_GPIO_M 12U
#define AMLOGIC_GPIO_N 13U
#define AMLOGIC_GPIO_O 14U
#define AMLOGIC_GPIO_P 15U
#define AMLOGIC_GPIO_Q 16U
#define AMLOGIC_GPIO_R 17U
#define AMLOGIC_GPIO_S 18U
#define AMLOGIC_GPIO_T 19U
#define AMLOGIC_GPIO_U 20U
#define AMLOGIC_GPIO_V 21U
#define AMLOGIC_GPIO_W 22U
#define AMLOGIC_GPIO_X 23U
#define AMLOGIC_GPIO_Y 24U
#define AMLOGIC_GPIO_Z 25U

/* Special PIN bank */
#define AMLOGIC_GPIO_DV     26U
#define AMLOGIC_GPIO_AO     27U
#define AMLOGIC_GPIO_CC     28U
#define AMLOGIC_GPIO_TEST_N 29U
#define AMLOGIC_GPIO_ANALOG 30U

/* Amlogic-specific banks, above the Linux global range. */
#define AMLOGIC_GPIO_MCLK 31U
#define AMLOGIC_GPIO_ADC  32U
#define AMLOGIC_GPIO_DSI  33U

/*
 * Global pin number from a bank id and the pin offset inside that bank:
 * bits [15:8] hold the bank id and bits [7:0] the pin offset. This matches
 * the Linux dt-bindings/pinctrl/amlogic,pinctrl.h encoding, so a pinmux
 * value has the same meaning in both trees.
 */
#define AMLOGIC_PIN_BANK_MASK   GENMASK(15, 8)
#define AMLOGIC_PIN_OFFSET_MASK GENMASK(7, 0)
#define AMLOGIC_PIN(bank, pin)                                                                     \
	(FIELD_PREP(AMLOGIC_PIN_BANK_MASK, (bank)) | FIELD_PREP(AMLOGIC_PIN_OFFSET_MASK, (pin)))

/*
 * Encoded pinctrl configuration consumed by the generic driver:
 *   [15:0]  global pin number
 *   [19:16] alternate function
 *   [22:20] bias request
 *   [25:23] drive strength level + 1 (0 encodes "keep current setting")
 *   [31:26] reserved, must be zero
 */
#define AMLOGIC_PIN_CFG_PIN_MASK   GENMASK(15, 0)
#define AMLOGIC_PIN_CFG_FUNC_MASK  GENMASK(19, 16)
#define AMLOGIC_PIN_CFG_BIAS_SHIFT 20U
#define AMLOGIC_PIN_CFG_BIAS_MASK  GENMASK(22, 20)
#define AMLOGIC_PIN_CFG_DRV_MASK   GENMASK(25, 23)

/*
 * Reserved configuration value produced by AML_PINMUX() for arguments
 * outside the valid ranges. pinctrl_configure_pins() rejects it with
 * -EINVAL before writing any register for that pin.
 */
#define AMLOGIC_PIN_CFG_INVALID 0xFFFFFFFFU

/* Mask of the defined fields; bits above bit 25 are reserved. */
#define AMLOGIC_PIN_CFG_VALID_MASK GENMASK(25, 0)

/*
 * AML_PINMUX(bank, offset, mode) has the same call shape as the Linux
 * AML_PINMUX() from dt-bindings/pinctrl/amlogic,pinctrl.h and packs the
 * result into the configuration layout above. Valid argument ranges are
 * bank 0..255, offset 0..255 and mode 0..15; values outside these ranges
 * encode AMLOGIC_PIN_CFG_INVALID instead of being silently truncated.
 * Negative arguments are rejected too: the usual arithmetic conversions
 * turn them into large unsigned values that fail the unsigned comparisons.
 * The macro is normally expanded by the devicetree preprocessor, which has
 * no compile-time assertion facility, so out-of-range arguments are
 * rejected at run time: pinctrl_configure_pins() returns -EINVAL before
 * writing any register for that pin.
 */
#define AML_PINMUX(bank, offset, mode)                                                             \
	((((bank) > 0xFFU) || ((offset) > 0xFFU) || ((mode) > 0xFU))                               \
		 ? AMLOGIC_PIN_CFG_INVALID                                                         \
		 : (FIELD_PREP(AMLOGIC_PIN_CFG_PIN_MASK, AMLOGIC_PIN(bank, offset)) |              \
		    FIELD_PREP(AMLOGIC_PIN_CFG_FUNC_MASK, mode)))

/*
 * Encoded bias bits. They intentionally differ from the runtime bias flags
 * used internally by the driver: shifting these right by
 * AMLOGIC_PIN_CFG_BIAS_SHIFT yields the runtime flag value.
 */
#define AMLOGIC_PIN_CFG_BIAS_DISABLE   BIT(AMLOGIC_PIN_CFG_BIAS_SHIFT)
#define AMLOGIC_PIN_CFG_BIAS_PULL_UP   BIT(AMLOGIC_PIN_CFG_BIAS_SHIFT + 1U)
#define AMLOGIC_PIN_CFG_BIAS_PULL_DOWN BIT(AMLOGIC_PIN_CFG_BIAS_SHIFT + 2U)

/*
 * Encoded drive strength level from a drive-strength-microamp request (see
 * pincfg-node.yaml). The levels are the Linux amlogic pinconf values:
 * 0 = 500 uA, 1 = 2500 uA, 2 = 3000 uA, 3 = 4000 uA. The request is rounded
 * up to the next level and a request above the strongest level clamps to
 * it. A request of 0 uA therefore selects the 500 uA level; omitting the
 * property keeps the current setting. The stored value is level + 1 so that
 * 0 in the encoding means "keep current setting".
 */
#define AMLOGIC_DRV_LEVEL_FROM_UA(ua)                                                              \
	(((ua) <= 500U) ? 0U : ((ua) <= 2500U) ? 1U : ((ua) <= 3000U) ? 2U : 3U)

/*
 * Valid levels are 0..3 and the encoded value is level + 1, so 1..4 are
 * valid after the "0 means unset" value. A level above 3 encodes the
 * reserved value 7 so the decoder rejects it with -EINVAL instead of the
 * truncated level + 1 wrapping to 0 ("keep current setting"). Encoded
 * values 5 and 6 are unreachable through this macro and are rejected by
 * the decoder together with 7.
 */
#define AMLOGIC_DRV_LEVEL_MAX               3U
#define AMLOGIC_PIN_CFG_DRV_ENCODED_MAX     (AMLOGIC_DRV_LEVEL_MAX + 1U)
#define AMLOGIC_PIN_CFG_DRV_ENCODED_INVALID BIT_MASK(3)
#define AMLOGIC_PIN_CFG_DRV(level)                                                                 \
	FIELD_PREP(AMLOGIC_PIN_CFG_DRV_MASK,                                                       \
		   (((level) <= AMLOGIC_DRV_LEVEL_MAX) ? ((level) + 1U)                            \
						       : AMLOGIC_PIN_CFG_DRV_ENCODED_INVALID))

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_AMLOGIC_PINCTRL_COMMON_H_ */
