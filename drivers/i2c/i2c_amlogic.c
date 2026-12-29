/*
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT amlogic_i2c

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/dt-bindings/i2c/i2c.h>
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
#include <zephyr/irq.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "i2c-priv.h"
#include "i2c_amlogic.h"

LOG_MODULE_REGISTER(i2c_aml, CONFIG_I2C_LOG_LEVEL);

#define DEV_REGS(dev) ((volatile struct i2c_aml_regs *)DEVICE_MMIO_GET(dev))
#define DEV_DATA(dev) ((struct i2c_aml_data *)(dev)->data)

#define I2C_AML_MSG_FLAGS_MASK                                                                     \
	(I2C_MSG_RW_MASK | I2C_MSG_STOP | I2C_MSG_RESTART | I2C_MSG_ADDR_10_BITS)

struct i2c_aml_timing {
	uint16_t clkdiv;
	uint16_t scl_low;
};

struct i2c_aml_tokens {
	uint32_t word[2];
	uint8_t count;
};

struct i2c_aml_transaction {
	k_timepoint_t deadline;
	uint16_t addr;
	bool active; /* START issued without a confirmed STOP. */
};

struct i2c_aml_chunk {
	struct i2c_aml_tokens tokens;
	const uint8_t *tx;
	uint8_t *rx;
	uint32_t len;
};

static inline uint32_t i2c_aml_read_ctrl(const struct device *dev)
{
	return sys_read32((mm_reg_t)&DEV_REGS(dev)->ctrl);
}

static inline void i2c_aml_tokens_append(struct i2c_aml_tokens *tokens, uint32_t token)
{
	uint8_t index;
	uint8_t word_idx;
	uint32_t shift;

	__ASSERT(tokens->count < I2C_AML_TOKENS_MAX, "token list overflow");
	index = tokens->count++;
	word_idx = index / I2C_AML_TOKENS_PER_WORD;
	shift = (index % I2C_AML_TOKENS_PER_WORD) * I2C_AML_TOKEN_WIDTH;
	tokens->word[word_idx] |= (token & I2C_AML_TOKEN_MASK) << shift;
}

static uint32_t i2c_aml_pack_word(const uint8_t *buf, size_t len)
{
	uint8_t bytes[sizeof(uint32_t)] = {0};

	memcpy(bytes, buf, MIN(len, sizeof(bytes)));

	return sys_get_le32(bytes);
}

static void i2c_aml_unpack_word(uint32_t word, uint8_t *buf, size_t len)
{
	uint8_t bytes[sizeof(uint32_t)];

	sys_put_le32(word, bytes);
	memcpy(buf, bytes, MIN(len, sizeof(bytes)));
}

static void i2c_aml_write_wdata(volatile struct i2c_aml_regs *regs, const uint8_t *buf,
				uint32_t len)
{
	size_t first = MIN((size_t)len, sizeof(uint32_t));

	sys_write32(i2c_aml_pack_word(buf, first), (mm_reg_t)&regs->wdata[0]);
	if (len > first) {
		sys_write32(i2c_aml_pack_word(buf + first, len - first), (mm_reg_t)&regs->wdata[1]);
	} else {
		sys_write32(0U, (mm_reg_t)&regs->wdata[1]);
	}
}

static void i2c_aml_read_rdata(volatile struct i2c_aml_regs *regs, uint8_t *buf, uint32_t len)
{
	size_t first = MIN((size_t)len, sizeof(uint32_t));

	i2c_aml_unpack_word(sys_read32((mm_reg_t)&regs->rdata[0]), buf, first);
	if (len > first) {
		i2c_aml_unpack_word(sys_read32((mm_reg_t)&regs->rdata[1]), buf + first,
				    len - first);
	}
}

static int i2c_aml_calc_timing(const struct device *dev, uint32_t speed,
			       struct i2c_aml_timing *timing)
{
	const struct i2c_aml_config *config = dev->config;
	const struct i2c_aml_data *data = DEV_DATA(dev);
	uint64_t clk_rate = data->input_clock_freq;
	uint64_t high;
	uint64_t low;

	if ((speed == 0U) || (clk_rate == 0U)) {
		return -EINVAL;
	}

	if (speed >= I2C_BITRATE_FAST) {
		high = DIV_ROUND_UP(clk_rate * 2ULL, (uint64_t)speed * 5ULL);
		low = DIV_ROUND_UP(clk_rate * 3ULL, (uint64_t)speed * 10ULL);
	} else {
		uint64_t period = DIV_ROUND_UP(clk_rate, (uint64_t)speed);

		high = DIV_ROUND_UP(period, 2ULL);
		low = DIV_ROUND_UP(period, 4ULL);
	}

	if (high <= config->delay_adjust) {
		LOG_ERR("input clock too low for %u Hz", speed);
		return -EINVAL;
	}

	high -= config->delay_adjust;
	if ((high == 0U) || (high > I2C_AML_CLKDIV_MAX) || (low == 0U) ||
	    (low > I2C_AML_CLKDIV_MAX)) {
		LOG_ERR("invalid divider for %u Hz", speed);
		return -EINVAL;
	}

	timing->clkdiv = (uint16_t)high;
	timing->scl_low = (uint16_t)low;

	return 0;
}

static void i2c_aml_apply_timing(const struct device *dev, const struct i2c_aml_timing *timing)
{
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t ctrl = i2c_aml_read_ctrl(dev);
	uint32_t addr = sys_read32((mm_reg_t)&regs->slave_addr);

	ctrl &= ~(I2C_AML_CTRL_CLKDIV_MASK | I2C_AML_CTRL_CLKDIVEXT_MASK);
	ctrl |= FIELD_PREP(I2C_AML_CTRL_CLKDIV_MASK, timing->clkdiv);
	ctrl |= FIELD_PREP(I2C_AML_CTRL_CLKDIVEXT_MASK,
			   (uint32_t)timing->clkdiv >> I2C_AML_CLKDIVEXT_SHIFT);
	sys_write32(ctrl, (mm_reg_t)&regs->ctrl);

	addr &= ~(I2C_AML_SCL_LOW_MASK | I2C_AML_SCL_LOW_EN);
	addr |= FIELD_PREP(I2C_AML_SCL_LOW_MASK, timing->scl_low) | I2C_AML_SCL_LOW_EN;
	sys_write32(addr, (mm_reg_t)&regs->slave_addr);
}

static int i2c_aml_set_speed(const struct device *dev, uint32_t speed)
{
	const struct i2c_aml_data *data = DEV_DATA(dev);
	struct i2c_aml_timing timing;
	int ret;

	ret = i2c_aml_calc_timing(dev, speed, &timing);
	if (ret < 0) {
		return ret;
	}

	i2c_aml_apply_timing(dev, &timing);
	LOG_DBG("%u Hz, input %u Hz, clkdiv %u, scl_low %u", speed, data->input_clock_freq,
		timing.clkdiv, timing.scl_low);

	return 0;
}

static int i2c_aml_validate_msgs(const struct i2c_msg *msgs, uint8_t num_msgs, uint16_t addr)
{
	if (num_msgs == 0U) {
		return 0;
	}

	if (msgs == NULL) {
		return -EINVAL;
	}

	for (size_t i = 0U; i < num_msgs; i++) {
		if ((msgs[i].flags & I2C_MSG_ADDR_10_BITS) != 0U) {
			return -ENOTSUP;
		}
		if ((msgs[i].flags & ~I2C_AML_MSG_FLAGS_MASK) != 0U) {
			return -ENOTSUP;
		}
	}

	if (addr > 0x7fU) {
		return -EINVAL;
	}

	for (size_t i = 0U; i < num_msgs; i++) {
		if (msgs[i].len == 0U) {
			if ((num_msgs != 1U) || i2c_is_read_op(&msgs[i])) {
				return -ENOTSUP;
			}
		} else if (msgs[i].buf == NULL) {
			return -EINVAL;
		}
	}

	return 0;
}

static bool i2c_aml_is_msg_continuation(const struct i2c_msg *prev, const struct i2c_msg *cur)
{
	return (prev->len > 0U) && (cur->len > 0U) && !i2c_is_stop_op(prev) &&
	       !i2c_is_restart_op(cur) && (i2c_is_read_op(prev) == i2c_is_read_op(cur));
}

/* Return true if the token list includes a STOP. */
static bool i2c_aml_encode_chunk(const struct i2c_msg *msgs, size_t count, size_t index,
				 uint32_t offset, struct i2c_aml_chunk *chunk)
{
	const struct i2c_msg *msg = &msgs[index];
	uint32_t remaining = msg->len - offset;
	uint32_t len = MIN(remaining, (uint32_t)I2C_AML_DATA_PER_CHUNK);
	bool read = i2c_is_read_op(msg);
	bool last_chunk = len == remaining;
	bool last_msg = (index + 1U) == count;
	bool send_addr = (offset == 0U) &&
			 ((index == 0U) || !i2c_aml_is_msg_continuation(&msgs[index - 1U], msg));
	bool end_read = read && last_chunk &&
			(last_msg || !i2c_aml_is_msg_continuation(msg, &msgs[index + 1U]));
	bool send_stop = last_chunk && (last_msg || i2c_is_stop_op(msg));

	*chunk = (struct i2c_aml_chunk){0};

	if (send_addr) {
		i2c_aml_tokens_append(&chunk->tokens, I2C_AML_TOKEN_START);
		i2c_aml_tokens_append(&chunk->tokens,
				      read ? I2C_AML_TOKEN_ADDR_READ : I2C_AML_TOKEN_ADDR_WRITE);
	}

	for (uint32_t i = 0U; i < len; i++) {
		bool last_byte = end_read && ((i + 1U) == len);

		i2c_aml_tokens_append(&chunk->tokens,
				      last_byte ? I2C_AML_TOKEN_DATA_LAST : I2C_AML_TOKEN_DATA);
	}

	if (send_stop) {
		i2c_aml_tokens_append(&chunk->tokens, I2C_AML_TOKEN_STOP);
	}

	chunk->tx = (!read && (len > 0U)) ? msg->buf + offset : NULL;
	chunk->rx = (read && (len > 0U)) ? msg->buf + offset : NULL;
	chunk->len = len;

	return send_stop;
}

static int i2c_aml_wait_list_stopped(const struct device *dev, uint32_t timeout_us)
{
	uint32_t timeout_cycles = k_us_to_cyc_ceil32(timeout_us);
	uint32_t start = k_cycle_get_32();

	while (true) {
		uint32_t ctrl = i2c_aml_read_ctrl(dev);

		if ((ctrl & I2C_AML_CTRL_STATUS) == 0U) {
			return 0;
		}

		if (k_cycle_get_32() - start >= timeout_cycles) {
			return -ETIMEDOUT;
		}

		k_busy_wait(1);
	}
}

static inline bool i2c_aml_start_expired(const struct device *dev,
					 const struct i2c_aml_transaction *txn)
{
	if (!sys_timepoint_expired(txn->deadline)) {
		return false;
	}

	/* Before START, active means the previous list succeeded without STOP. */
	DEV_DATA(dev)->stop_pending = txn->active;
	return true;
}

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT

static inline void i2c_aml_clear_pending(const struct device *dev)
{
#if defined(CONFIG_ARCH_HAS_IRQ_PENDING_OPS) && !defined(CONFIG_SHARED_INTERRUPTS)
	const struct i2c_aml_config *config = dev->config;

	k_irq_clear_pending(config->irq);
#else
	ARG_UNUSED(dev);
#endif
}

static void i2c_aml_isr(const void *arg)
{
	const struct device *dev = arg;
	struct i2c_aml_data *data = DEV_DATA(dev);
	k_spinlock_key_t key;

	key = k_spin_lock(&data->irq_lock);
	if (data->irq_state == I2C_AML_IRQ_ARMED) {
		uint32_t ctrl = i2c_aml_read_ctrl(dev);

		/* A late notification while BUSY cannot complete the current list. */
		if ((ctrl & I2C_AML_CTRL_STATUS) != 0U) {
			k_spin_unlock(&data->irq_lock, key);
			return;
		}

		data->ctrl_snapshot = ctrl;
		data->irq_state = I2C_AML_IRQ_DONE;
		k_sem_give(&data->done);
	}

	k_spin_unlock(&data->irq_lock, key);
}

static int i2c_aml_wait_irq(const struct device *dev, k_timepoint_t deadline, bool stale_error,
			    uint32_t *ctrl_snapshot)
{
	const struct i2c_aml_config *config = dev->config;
	struct i2c_aml_data *data = DEV_DATA(dev);
	k_spinlock_key_t key;
	uint32_t ctrl;
	int ret;

	while (true) {
		k_timeout_t wait = sys_timepoint_timeout(deadline);

		/* Check for an unreported error without extending the transaction deadline. */
		if (K_TIMEOUT_EQ(wait, K_FOREVER) || wait.ticks > 1) {
			wait = K_TICKS(1);
		}
		ret = k_sem_take(&data->done, wait);

		key = k_spin_lock(&data->irq_lock);
		if (data->irq_state == I2C_AML_IRQ_DONE) {
			*ctrl_snapshot = data->ctrl_snapshot;
			data->irq_state = I2C_AML_IRQ_IDLE;
			k_spin_unlock(&data->irq_lock, key);
			return 0;
		}

		ctrl = i2c_aml_read_ctrl(dev);
		if ((ctrl & I2C_AML_CTRL_STATUS) != 0U || (ctrl & I2C_AML_CTRL_ERROR) == 0U) {
			stale_error = false;
		} else if (!stale_error) {
			/* Only a fresh, terminal error is conclusive without an IRQ. */
			*ctrl_snapshot = ctrl;
			data->irq_state = I2C_AML_IRQ_IDLE;
			k_spin_unlock(&data->irq_lock, key);
			LOG_WRN_RATELIMIT("%s: error without IRQ %u, CTRL=0x%08x", dev->name,
					  config->irq, ctrl);
			return 0;
		}

		if (ret < 0 && ret != -EAGAIN && ret != -EBUSY) {
			data->irq_state = I2C_AML_IRQ_ABORTING;
			k_spin_unlock(&data->irq_lock, key);
			return ret;
		}
		if (sys_timepoint_expired(deadline)) {
			data->irq_state = I2C_AML_IRQ_ABORTING;
			k_spin_unlock(&data->irq_lock, key);
			LOG_ERR("%s: IRQ %u timeout, CTRL=0x%08x", dev->name, config->irq, ctrl);
			return -ETIMEDOUT;
		}
		k_spin_unlock(&data->irq_lock, key);
	}
}

static int i2c_aml_start_and_wait(const struct device *dev, struct i2c_aml_transaction *txn,
				  uint32_t *ctrl_snapshot)
{
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	struct i2c_aml_data *data = DEV_DATA(dev);
	k_spinlock_key_t key;
	uint32_t ctrl;
	bool stale_error;

	k_sem_reset(&data->done);

	key = k_spin_lock(&data->irq_lock);
	if (data->irq_state != I2C_AML_IRQ_IDLE) {
		k_spin_unlock(&data->irq_lock, key);
		return -EBUSY;
	}
	if (i2c_aml_start_expired(dev, txn)) {
		k_spin_unlock(&data->irq_lock, key);
		return -ETIMEDOUT;
	}
	i2c_aml_clear_pending(dev);
	data->ctrl_snapshot = 0U;
	data->irq_state = I2C_AML_IRQ_ARMED;
	ctrl = i2c_aml_read_ctrl(dev);
	stale_error = (ctrl & I2C_AML_CTRL_ERROR) != 0U;
	ctrl = (ctrl & ~I2C_AML_CTRL_ACK_IGNORE) | I2C_AML_CTRL_START;
	sys_write32(ctrl, (mm_reg_t)&regs->ctrl);
	txn->active = true;

	/* If ERROR was already set, look for a new START for at most one SCL period. */
	if (stale_error) {
		uint32_t scl_us = DIV_ROUND_UP(USEC_PER_SEC, data->bus_frequency);
		uint32_t guard = k_us_to_cyc_ceil32(scl_us);
		uint32_t start = k_cycle_get_32();

		do {
			ctrl = i2c_aml_read_ctrl(dev);
			stale_error = (ctrl & (I2C_AML_CTRL_STATUS | I2C_AML_CTRL_ERROR)) ==
				      I2C_AML_CTRL_ERROR;
		} while (stale_error && (k_cycle_get_32() - start < guard));
	}
	k_spin_unlock(&data->irq_lock, key);

	return i2c_aml_wait_irq(dev, txn->deadline, stale_error, ctrl_snapshot);
}

#else

static int i2c_aml_start_and_wait(const struct device *dev, struct i2c_aml_transaction *txn,
				  uint32_t *ctrl_snapshot)
{
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t scl_us = DIV_ROUND_UP(USEC_PER_SEC, DEV_DATA(dev)->bus_frequency);
	uint32_t guard_cycles = k_us_to_cyc_ceil32(scl_us);
	uint32_t start;
	uint32_t ctrl;
	unsigned int key;
	bool running;

	/* Limit the IRQ-masked sampling window to one SCL period, rounded up to us. */
	key = irq_lock();
	if (i2c_aml_start_expired(dev, txn)) {
		irq_unlock(key);
		return -ETIMEDOUT;
	}
	ctrl = i2c_aml_read_ctrl(dev);
	ctrl = (ctrl & ~I2C_AML_CTRL_ACK_IGNORE) | I2C_AML_CTRL_START;
	start = k_cycle_get_32();
	sys_write32(ctrl, (mm_reg_t)&regs->ctrl);
	txn->active = true;

	do {
		ctrl = i2c_aml_read_ctrl(dev);
		running = (ctrl & I2C_AML_CTRL_STATUS) != 0U;
	} while (!running && (k_cycle_get_32() - start < guard_cycles));
	irq_unlock(key);

	/* Initial idle does not prove completion. Use the transaction deadline. */
	while (true) {
		ctrl = i2c_aml_read_ctrl(dev);
		if ((ctrl & I2C_AML_CTRL_STATUS) != 0U) {
			running = true;
		} else if (running) {
			*ctrl_snapshot = ctrl;
			return 0;
		}

		if (sys_timepoint_expired(txn->deadline)) {
			return -ETIMEDOUT;
		}

		k_busy_wait(1);
	}
}
#endif /* CONFIG_I2C_AMLOGIC_INTERRUPT */

static int i2c_aml_program_chunk(const struct device *dev, struct i2c_aml_transaction *txn,
				 const struct i2c_aml_chunk *chunk, uint32_t *ctrl_snapshot)
{
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t ctrl = i2c_aml_read_ctrl(dev);
	uint32_t slave_addr;

	if ((ctrl & I2C_AML_CTRL_STATUS) != 0U) {
		return -EBUSY;
	}

	ctrl &= ~(I2C_AML_CTRL_START | I2C_AML_CTRL_ACK_IGNORE);
	sys_write32(ctrl, (mm_reg_t)&regs->ctrl);

	slave_addr = sys_read32((mm_reg_t)&regs->slave_addr);
	slave_addr &= ~I2C_AML_ADDR_MASK;
	slave_addr |= FIELD_PREP(I2C_AML_ADDR_MASK, (uint32_t)txn->addr << 1);
	sys_write32(slave_addr, (mm_reg_t)&regs->slave_addr);

	if (chunk->tx != NULL) {
		i2c_aml_write_wdata(regs, chunk->tx, chunk->len);
	}

	sys_write32(chunk->tokens.word[0], (mm_reg_t)&regs->tok_list[0]);
	sys_write32(chunk->tokens.word[1], (mm_reg_t)&regs->tok_list[1]);

	return i2c_aml_start_and_wait(dev, txn, ctrl_snapshot);
}

static int i2c_aml_transfer_chunk(const struct device *dev, struct i2c_aml_transaction *txn,
				  const struct i2c_aml_chunk *chunk)
{
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t ctrl_snapshot;
	uint32_t ctrl;
	int ret;

	ret = i2c_aml_program_chunk(dev, txn, chunk, &ctrl_snapshot);
	if (ret < 0) {
		if (ret != -EBUSY) {
			LOG_DBG("transfer to 0x%02x did not complete (%d)", txn->addr, ret);
		}
		return ret;
	}

	ctrl = i2c_aml_read_ctrl(dev);
	sys_write32(ctrl & ~(I2C_AML_CTRL_START | I2C_AML_CTRL_ACK_IGNORE), (mm_reg_t)&regs->ctrl);

	if ((ctrl_snapshot & I2C_AML_CTRL_ERROR) != 0U) {
		LOG_DBG("transfer to 0x%02x failed, CTRL=0x%08x", txn->addr, ctrl_snapshot);
		return -EIO;
	}

	if (chunk->rx != NULL) {
		i2c_aml_read_rdata(regs, chunk->rx, chunk->len);
	}

	return 0;
}

static int i2c_aml_transfer_msg(const struct device *dev, const struct i2c_msg *msgs, size_t count,
				size_t index, struct i2c_aml_transaction *txn)
{
	uint32_t offset = 0U;

	do {
		struct i2c_aml_chunk chunk;
		bool send_stop;
		int ret;

		send_stop = i2c_aml_encode_chunk(msgs, count, index, offset, &chunk);
		ret = i2c_aml_transfer_chunk(dev, txn, &chunk);
		if (ret < 0) {
			return ret;
		}

		if (send_stop) {
			txn->active = false;
		}
		offset += chunk.len;
	} while (offset < msgs[index].len);

	return 0;
}

/* Only a completed, unterminated list can be followed by this recovery list. */
static int i2c_aml_send_stop(const struct device *dev)
{
	struct i2c_aml_data *data = DEV_DATA(dev);
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t guard = k_us_to_cyc_ceil32(DIV_ROUND_UP(USEC_PER_SEC, data->bus_frequency));
	uint32_t ctrl = i2c_aml_read_ctrl(dev);
	uint32_t start;
	unsigned int key;
	int ret = -ETIMEDOUT;
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	const struct i2c_aml_config *config = dev->config;
	bool mask_irq = !IS_ENABLED(CONFIG_SHARED_INTERRUPTS) && k_irq_is_enabled(config->irq);
#endif

	if ((ctrl & I2C_AML_CTRL_STATUS) != 0U) {
		return -EBUSY;
	}

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	/* On shared lines, the ABORTING state filters completions without masking the IRQ. */
	if (mask_irq) {
		irq_disable(config->irq);
	}
#endif
	ctrl &= ~(I2C_AML_CTRL_START | I2C_AML_CTRL_ACK_IGNORE);
	sys_write32(ctrl, (mm_reg_t)&regs->ctrl);
	sys_write32(I2C_AML_TOKEN_STOP, (mm_reg_t)&regs->tok_list[0]);
	sys_write32(0U, (mm_reg_t)&regs->tok_list[1]);

	/* Sample the short STOP list immediately. Initial idle is not completion. */
	key = irq_lock();
	sys_write32(ctrl | I2C_AML_CTRL_START, (mm_reg_t)&regs->ctrl);
	start = k_cycle_get_32();
	do {
		ctrl = i2c_aml_read_ctrl(dev);
	} while ((ctrl & I2C_AML_CTRL_STATUS) == 0U && (k_cycle_get_32() - start < guard));
	irq_unlock(key);

	if ((ctrl & I2C_AML_CTRL_STATUS) != 0U) {
		ret = i2c_aml_wait_list_stopped(dev, I2C_AML_ABORT_TIMEOUT_US);
	}
	ctrl = i2c_aml_read_ctrl(dev);
	sys_write32(ctrl & ~(I2C_AML_CTRL_START | I2C_AML_CTRL_ACK_IGNORE), (mm_reg_t)&regs->ctrl);
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	i2c_aml_clear_pending(dev);
	if (mask_irq) {
		irq_enable(config->irq);
	}
#endif
	if (ret == 0 && (ctrl & I2C_AML_CTRL_ERROR) != 0U) {
		ret = -EIO;
	}
	return ret;
}

/* Called with the instance mutex held, after the token engine has stopped. */
static int i2c_aml_finish_abort(const struct device *dev)
{
	struct i2c_aml_data *data = DEV_DATA(dev);
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	k_spinlock_key_t key;
#endif

	if (data->stop_pending) {
		int ret = i2c_aml_send_stop(dev);

		if (ret < 0) {
			/* A later request must retry STOP before programming any new list. */
			data->abort_pending = true;
			return ret;
		}
		data->stop_pending = false;
	}
	sys_write32(0U, (mm_reg_t)&regs->tok_list[0]);
	sys_write32(0U, (mm_reg_t)&regs->tok_list[1]);

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	/* The ISR ignores completions while we are aborting. */
	k_sem_reset(&data->done);
	key = k_spin_lock(&data->irq_lock);
	i2c_aml_clear_pending(dev);
	data->ctrl_snapshot = 0U;
	data->irq_state = I2C_AML_IRQ_IDLE;
	k_spin_unlock(&data->irq_lock, key);
#endif
	data->abort_pending = false;

	return 0;
}

static int i2c_aml_prepare_controller(const struct device *dev)
{
	struct i2c_aml_data *data = DEV_DATA(dev);

	if ((i2c_aml_read_ctrl(dev) & I2C_AML_CTRL_STATUS) != 0U) {
		return -EBUSY;
	}

	/* A timed-out abort may have completed after we released the mutex. */
	if (data->abort_pending) {
		return i2c_aml_finish_abort(dev);
	}

	return 0;
}

static int i2c_aml_abort(const struct device *dev)
{
	struct i2c_aml_data *data = DEV_DATA(dev);
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t reg_ctrl;

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	k_spinlock_key_t key = k_spin_lock(&data->irq_lock);

	data->irq_state = I2C_AML_IRQ_ABORTING;
	k_spin_unlock(&data->irq_lock, key);
#endif

	reg_ctrl = i2c_aml_read_ctrl(dev);
	sys_write32(reg_ctrl & ~(I2C_AML_CTRL_START | I2C_AML_CTRL_ACK_IGNORE),
		    (mm_reg_t)&regs->ctrl);

	if (i2c_aml_wait_list_stopped(dev, I2C_AML_ABORT_TIMEOUT_US) < 0) {
		data->abort_pending = true;
		return -ETIMEDOUT;
	}

	return i2c_aml_finish_abort(dev);
}

static int i2c_aml_run_transaction(const struct device *dev, const struct i2c_msg *msgs,
				   uint8_t num_msgs, uint16_t addr)
{
	const struct i2c_aml_config *config = dev->config;
	struct i2c_aml_transaction txn = {
		.deadline = sys_timepoint_calc(config->transfer_timeout),
		.addr = addr,
	};

	for (size_t i = 0U; i < num_msgs; i++) {
		int ret = i2c_aml_transfer_msg(dev, msgs, num_msgs, i, &txn);

		if (ret < 0) {
			/* Only abort a transfer we started and have not stopped. */
			if (txn.active) {
				int abort_ret = i2c_aml_abort(dev);

				if (abort_ret < 0) {
					LOG_ERR("%s: abort failed (%d) after %d", dev->name,
						abort_ret, ret);
					return abort_ret;
				}
			}
			return ret;
		}
	}

	return 0;
}

static int i2c_aml_speed_from_config(uint32_t dev_config, uint32_t *speed)
{
	switch (I2C_SPEED_GET(dev_config)) {
	case I2C_SPEED_STANDARD:
		*speed = I2C_BITRATE_STANDARD;
		return 0;
	case I2C_SPEED_FAST:
		*speed = I2C_BITRATE_FAST;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static inline int i2c_aml_lock(struct i2c_aml_data *data)
{
#ifdef CONFIG_MULTITHREADING
	return k_mutex_lock(&data->lock, K_FOREVER);
#else
	ARG_UNUSED(data);
	/* A synchronous transfer must not be reentered from an ISR. */
	return k_is_in_isr() ? -EWOULDBLOCK : 0;
#endif
}

static inline void i2c_aml_unlock(struct i2c_aml_data *data)
{
#ifdef CONFIG_MULTITHREADING
	k_mutex_unlock(&data->lock);
#else
	ARG_UNUSED(data);
#endif
}

static int i2c_aml_configure(const struct device *dev, uint32_t dev_config)
{
	struct i2c_aml_data *data = DEV_DATA(dev);
	uint32_t speed;
	int ret;

	if ((dev_config & I2C_MODE_CONTROLLER) == 0U) {
		return -ENOTSUP;
	}
	if ((dev_config & ~(I2C_MODE_CONTROLLER | I2C_SPEED_MASK)) != 0U) {
		return -ENOTSUP;
	}

	ret = i2c_aml_speed_from_config(dev_config, &speed);
	if (ret < 0) {
		return ret;
	}

	ret = i2c_aml_lock(data);
	if (ret < 0) {
		return ret;
	}

	ret = i2c_aml_prepare_controller(dev);
	if (ret == 0) {
		ret = i2c_aml_set_speed(dev, speed);
		if (ret == 0) {
			data->dev_config = dev_config;
			data->bus_frequency = speed;
		}
	}

	i2c_aml_unlock(data);

	return ret;
}

static int i2c_aml_get_config(const struct device *dev, uint32_t *dev_config)
{
	struct i2c_aml_data *data = DEV_DATA(dev);
	int ret;

	ret = i2c_aml_lock(data);
	if (ret < 0) {
		return ret;
	}

	*dev_config = data->dev_config;
	i2c_aml_unlock(data);

	return 0;
}

static int i2c_aml_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs,
			    uint16_t addr)
{
	struct i2c_aml_data *data = DEV_DATA(dev);
	int ret;

	ret = i2c_aml_validate_msgs(msgs, num_msgs, addr);
	if (ret < 0) {
		return ret;
	}
	if (num_msgs == 0U) {
		return 0;
	}

	ret = i2c_aml_lock(data);
	if (ret < 0) {
		return ret;
	}

	ret = i2c_aml_prepare_controller(dev);
	if (ret == 0) {
		ret = i2c_aml_run_transaction(dev, msgs, num_msgs, addr);
	}

	i2c_aml_unlock(data);

	return ret;
}

static DEVICE_API(i2c, i2c_aml_api) = {
	.configure = i2c_aml_configure,
	.get_config = i2c_aml_get_config,
	.transfer = i2c_aml_transfer,
};

static int i2c_aml_init_registers(const struct device *dev)
{
	volatile struct i2c_aml_regs *regs = DEV_REGS(dev);
	uint32_t ctrl = i2c_aml_read_ctrl(dev);

	if ((ctrl & I2C_AML_CTRL_STATUS) != 0U) {
		sys_write32(ctrl & ~(I2C_AML_CTRL_START | I2C_AML_CTRL_ACK_IGNORE),
			    (mm_reg_t)&regs->ctrl);
		if (i2c_aml_wait_list_stopped(dev, I2C_AML_ABORT_TIMEOUT_US) < 0) {
			LOG_ERR("controller busy at initialization");
			return -EBUSY;
		}
	}

	sys_write32(0U, (mm_reg_t)&regs->ctrl);
	sys_write32(0U, (mm_reg_t)&regs->slave_addr);
	sys_write32(0U, (mm_reg_t)&regs->tok_list[0]);
	sys_write32(0U, (mm_reg_t)&regs->tok_list[1]);
	sys_write32(0U, (mm_reg_t)&regs->wdata[0]);
	sys_write32(0U, (mm_reg_t)&regs->wdata[1]);

	return 0;
}

static int i2c_aml_init(const struct device *dev)
{
	const struct i2c_aml_config *config = dev->config;
	struct i2c_aml_data *data = DEV_DATA(dev);
	uint32_t speed_cfg;
	uint32_t speed;
	int off_ret;
	int ret;

	speed_cfg = i2c_map_dt_bitrate(config->bus_frequency);
	if ((speed_cfg == 0U) || (i2c_aml_speed_from_config(speed_cfg, &speed) < 0)) {
		LOG_ERR("unsupported bus frequency %u Hz", config->bus_frequency);
		return -ENOTSUP;
	}

#ifdef CONFIG_MULTITHREADING
	ret = k_mutex_init(&data->lock);
	if (ret < 0) {
		return ret;
	}
#endif
#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	ret = k_sem_init(&data->done, 0U, 1U);
	if (ret < 0) {
		return ret;
	}
	data->irq_state = I2C_AML_IRQ_IDLE;
	data->ctrl_snapshot = 0U;
#endif
	data->abort_pending = false;
	data->stop_pending = false;

	if (!device_is_ready(config->clock_dev)) {
		LOG_ERR("clock controller not ready");
		return -ENODEV;
	}

	ret = clock_control_on(config->clock_dev, config->clock_id);
	if (ret < 0) {
		LOG_ERR("failed to enable clock (%d)", ret);
		return ret;
	}

	ret = clock_control_get_rate(config->clock_dev, config->clock_id, &data->input_clock_freq);
	if (ret < 0) {
		LOG_ERR("failed to read input clock rate (%d)", ret);
		goto err_clock;
	}
	if (data->input_clock_freq == 0U) {
		LOG_ERR("input clock reports a zero rate");
		ret = -EIO;
		goto err_clock;
	}

	ret = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("failed to apply pinctrl state (%d)", ret);
		goto err_clock;
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	ret = i2c_aml_init_registers(dev);
	if (ret < 0) {
		goto err_clock;
	}

	ret = i2c_aml_set_speed(dev, speed);
	if (ret < 0) {
		goto err_clock;
	}

	data->bus_frequency = speed;
	data->dev_config = speed_cfg | I2C_MODE_CONTROLLER;

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
	config->irq_config_func(dev);
#endif

	return 0;

err_clock:
	off_ret = clock_control_off(config->clock_dev, config->clock_id);
	if (off_ret < 0) {
		LOG_DBG("clock disable after init failure returned %d", off_ret);
	}

	return ret;
}

#ifdef CONFIG_I2C_AMLOGIC_INTERRUPT
#define I2C_AML_IRQ_CONFIG_DEFINE(index)                                                           \
	COND_CODE_1(DT_INST_IRQ_HAS_IDX(index, 0),                                                 \
		    (static void i2c_aml_irq_config_##index(const struct device *dev)              \
		    {                                                                              \
			    ARG_UNUSED(dev);                                                       \
			    IRQ_CONNECT(DT_INST_IRQN(index), DT_INST_IRQ(index, priority),         \
					i2c_aml_isr, DEVICE_DT_INST_GET(index),                    \
					DT_INST_IRQ(index, flags));                                \
			    irq_enable(DT_INST_IRQN(index));                                       \
		    }),                                                                            \
		    (BUILD_ASSERT(0, "I2C interrupt mode needs a DT interrupt per instance")))
#define I2C_AML_IRQ_CONFIG_FIELD(index)                                                            \
	COND_CODE_1(DT_INST_IRQ_HAS_IDX(index, 0),                                                 \
		    (.irq = DT_INST_IRQN(index),                                                   \
		     .irq_config_func = i2c_aml_irq_config_##index,), ())
#else
#define I2C_AML_IRQ_CONFIG_DEFINE(index)
#define I2C_AML_IRQ_CONFIG_FIELD(index)
#endif

#define I2C_AML_INIT(index)                                                                        \
	I2C_AML_IRQ_CONFIG_DEFINE(index)                                                           \
	PINCTRL_DT_INST_DEFINE(index);                                                             \
	static struct i2c_aml_data i2c_data##index;                                                \
	static const struct i2c_aml_config i2c_aml_config_##index = {                              \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(index)),                                          \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(index)),                            \
		.clock_id = UINT_TO_POINTER(DT_INST_CLOCKS_CELL(index, id)),                       \
		.pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(index),                                   \
		.bus_frequency = DT_INST_PROP(index, clock_frequency),                             \
		.delay_adjust = DT_INST_PROP(index, amlogic_delay_adjust),                         \
		.transfer_timeout = I2C_DT_INST_TRANSFER_TIMEOUT(index),                           \
		I2C_AML_IRQ_CONFIG_FIELD(index)};                                                  \
	I2C_DEVICE_DT_INST_DEFINE(index, i2c_aml_init, NULL, &i2c_data##index,                     \
				  &i2c_aml_config_##index, POST_KERNEL, CONFIG_I2C_INIT_PRIORITY,  \
				  &i2c_aml_api);

DT_INST_FOREACH_STATUS_OKAY(I2C_AML_INIT)
