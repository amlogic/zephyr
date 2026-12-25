/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_AMLOGIC_COMMON_PINCTRL_SOC_H_
#define ZEPHYR_SOC_AMLOGIC_COMMON_PINCTRL_SOC_H_

/*
 * SoC entry point of the Amlogic pin controllers, shared by every Amlogic
 * SoC series. The generic pinctrl subsystem includes <pinctrl_soc.h>, which
 * resolves to this file through the soc/amlogic/common include directory
 * (added by soc/amlogic/common/CMakeLists.txt for every Amlogic SoC
 * series).
 *
 * The shared dt-bindings header defines the global bank ids and the pinmux
 * encoding. The encoding of a pin configuration and the devicetree walking
 * below are identical for every Amlogic SoC, so they live here instead of
 * being copied into each SoC series directory.
 */

#include <zephyr/devicetree.h>
#include <zephyr/dt-bindings/pinctrl/amlogic-pinctrl-common.h>
#include <zephyr/types.h>

typedef uint32_t pinctrl_soc_pin_t;

/*
 * A pin is encoded as the pinmux entry from the shared dt-bindings header
 * ORed with the bias and drive strength of the group it belongs to. A
 * state node contains one child node per group, so pins of one state that
 * need different settings are placed in different groups. This matches the
 * state / group layout used by the other Zephyr SoC pinctrl bindings.
 *
 * The result of each COND_CODE_1() is a complete operand (0U when the
 * property is absent), and every operator sits inside a wrapping
 * parenthesis. COND_CODE_1()'s false branch expands to the literal tokens
 * inside the second parenthesis pair, so () would emit a standalone "()"
 * which is not a valid operand for '|'.
 *
 * The three bias properties are mutually exclusive in a group; if a
 * devicetree sets more than one, the encoded bias value carries several
 * bits and the pin controller decoder rejects it with -EINVAL.
 */
/* clang-format off */
#define Z_PINCTRL_AMLOGIC_PIN_BIAS(group_id) \
	(COND_CODE_1(DT_PROP_OR(group_id, bias_disable, 0), \
		     (AMLOGIC_PIN_CFG_BIAS_DISABLE), (0U)) | \
	 COND_CODE_1(DT_PROP_OR(group_id, bias_pull_up, 0), \
		     (AMLOGIC_PIN_CFG_BIAS_PULL_UP), (0U)) | \
	 COND_CODE_1(DT_PROP_OR(group_id, bias_pull_down, 0), \
		     (AMLOGIC_PIN_CFG_BIAS_PULL_DOWN), (0U)))
/* clang-format on */

#define Z_PINCTRL_AMLOGIC_PIN_DRV(group_id)                                                        \
	COND_CODE_1(DT_NODE_HAS_PROP(group_id, drive_strength_microamp), \
		    (AMLOGIC_PIN_CFG_DRV(AMLOGIC_DRV_LEVEL_FROM_UA( \
			     DT_PROP(group_id, drive_strength_microamp)))), (0U))

#define Z_PINCTRL_STATE_PIN_INIT(group_id, prop, idx)                                              \
	(DT_PROP_BY_IDX(group_id, prop, idx) | Z_PINCTRL_AMLOGIC_PIN_BIAS(group_id) |              \
	 Z_PINCTRL_AMLOGIC_PIN_DRV(group_id)),

/*
 * A pinctrl-N state may reference more than one state node, and each state
 * node contains one or more group children. Iterate the state phandles with
 * the VARGS variant and expand the group children of each state with the
 * non-VARGS variants: the two variants use different generated helpers, so
 * they can be nested in a single preprocessor pass.
 */
#define Z_PINCTRL_AMLOGIC_STATE_PINS(state_id, prop, idx, unused)                                  \
	DT_FOREACH_CHILD_VARGS(DT_PHANDLE_BY_IDX(state_id, prop, idx), DT_FOREACH_PROP_ELEM,       \
			       pinmux, Z_PINCTRL_STATE_PIN_INIT)

#define Z_PINCTRL_STATE_PINS_INIT(node_id, prop)                                                   \
	{DT_FOREACH_PROP_ELEM_VARGS(node_id, prop, Z_PINCTRL_AMLOGIC_STATE_PINS)}

#endif /* ZEPHYR_SOC_AMLOGIC_COMMON_PINCTRL_SOC_H_ */
