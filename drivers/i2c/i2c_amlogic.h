/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_I2C_I2C_AMLOGIC_H_
#define ZEPHYR_DRIVERS_I2C_I2C_AMLOGIC_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/util.h>

/*
 * Register file of the Amlogic I2C V1 token-list controller (A113L datasheet
 * section 10.2.3).
 */
struct i2c_aml_regs {
	uint32_t ctrl;        /* 0x00 */
	uint32_t slave_addr;  /* 0x04 */
	uint32_t tok_list[2]; /* 0x08 / 0x0c */
	uint32_t wdata[2];    /* 0x10 / 0x14 */
	uint32_t rdata[2];    /* 0x18 / 0x1c */
	uint32_t timeout_th;  /* 0x20 */
};

/* CTRL fields. */
#define I2C_AML_CTRL_START          BIT(0)
#define I2C_AML_CTRL_ACK_IGNORE     BIT(1)
#define I2C_AML_CTRL_STATUS         BIT(2)
#define I2C_AML_CTRL_ERROR          BIT(3)
#define I2C_AML_CTRL_CLKDIV_MASK    GENMASK(21, 12)
#define I2C_AML_CTRL_CLKDIVEXT_MASK GENMASK(29, 28)

/* SLAVE_ADDR fields */
#define I2C_AML_ADDR_MASK    GENMASK(7, 0)
#define I2C_AML_SCL_LOW_MASK GENMASK(27, 16)
#define I2C_AML_SCL_LOW_EN   BIT(28)

/* Token list word fields. */
#define I2C_AML_TOKEN_MASK GENMASK(3, 0)

/* Token values, four bits per token, sixteen tokens in the two list words. */
#define I2C_AML_TOKEN_START      1U
#define I2C_AML_TOKEN_ADDR_WRITE 2U
#define I2C_AML_TOKEN_ADDR_READ  3U
#define I2C_AML_TOKEN_DATA       4U
#define I2C_AML_TOKEN_DATA_LAST  5U
#define I2C_AML_TOKEN_STOP       6U

#define I2C_AML_TOKEN_WIDTH     4U
#define I2C_AML_TOKENS_PER_WORD 8U
#define I2C_AML_TOKENS_MAX      16U
#define I2C_AML_DATA_PER_CHUNK  8U

/* Hardware timing limits and abort timeout. */
#define I2C_AML_CLKDIV_MAX       4095U
#define I2C_AML_CLKDIVEXT_SHIFT  10U
#define I2C_AML_ABORT_TIMEOUT_US 1000U

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
enum i2c_aml_irq_state {
	I2C_AML_IRQ_IDLE,
	I2C_AML_IRQ_ARMED,
	I2C_AML_IRQ_DONE,
	I2C_AML_IRQ_ABORTING,
};
#endif

struct i2c_aml_config {
	DEVICE_MMIO_ROM;
	const struct device *clock_dev;
	clock_control_subsys_t clock_id;
	const struct pinctrl_dev_config *pincfg;
	uint32_t bus_frequency;
	uint32_t delay_adjust;
	k_timeout_t transfer_timeout;
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	unsigned int irq;
	void (*irq_config_func)(const struct device *dev);
#endif
};

struct i2c_aml_data {
	DEVICE_MMIO_RAM;
#ifdef CONFIG_MULTITHREADING
	struct k_mutex lock;
#endif
	uint32_t dev_config;
	uint32_t bus_frequency;
	uint32_t input_clock_freq;
	bool abort_pending;
	bool stop_pending;
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	struct k_sem done;
	struct k_spinlock irq_lock;
	enum i2c_aml_irq_state irq_state;
	uint32_t ctrl_snapshot;
#endif
};

#endif /* ZEPHYR_DRIVERS_I2C_I2C_AMLOGIC_H_ */
