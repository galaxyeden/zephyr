/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Draeger
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief LP586x LED matrix controller
 */

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/led.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/util.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(lp586x, CONFIG_LED_LOG_LEVEL);

#define LP586X_DISABLE_DELAY_US 3
#define LP586X_ENABLE_DELAY_US  500
#define LP586X_CHIP_EN_DELAY_US 100

/* Base registers */
#define LP586X_CHIP_EN       0x00
#define LP586X_DEV_INITIAL   0x01
#define LP586X_DEV_CONFIG1   0x02
#define LP586X_DEV_CONFIG2   0x03
#define LP586X_DEV_CONFIG3   0x04
#define LP586X_GLOBAL_BRI    0x05
#define LP586X_GROUP0_BRI    0x06
#define LP586X_GROUP1_BRI    0x07
#define LP586X_GROUP2_BRI    0x08
#define LP586X_R_CURRENT_SET 0x09
#define LP586X_G_CURRENT_SET 0x0A
#define LP586X_B_CURRENT_SET 0x0B
#define LP586X_DOT_GRP_SEL   0x0C
#define LP586X_DOT_ONOFF     0x43
#define LP586X_FAULT_STATE   0x64
#define LP586X_DOT_LOD       0x65
#define LP586X_DOT_LSD       0x86
#define LP586X_LOD_CLEAR     0xA7
#define LP586X_LSD_CLEAR     0xA8
#define LP586X_RESET         0xA9
#define LP586X_PWM_BRI(n)    (0x200 + (n))

/* Register values */
#define CHIP_EN                       BIT(0)
#define DEV_INITIAL_PWM_LOW_FREQ_EN   BIT(0)
#define DEV_INITIAL_VSYNC_EN          BIT(1)
#define DEV_INITIAL_16BIT_PWM_EN      BIT(2)
#define DEV_INITIAL_MAX_LINE_NUM(n)   ((n) << 3)
#define DEV_CONFIG1_PHASE_SHIFT_EN    BIT(1)
#define DEV_CONFIG1_EXP_SCALE_EN      BIT(2)
/* Down deghosting level 1 and up deghosting enabled, as the hardware defaults */
#define DEV_CONFIG3_DEFAULT           0x41
#define DEV_CONFIG3_MAX_CURRENT(mc)   ((mc) << 1)
#define RESET_SW                      0xFF

#define LP586X_SINKS_PER_LINE 18
#define LP586X_MAX_LINES      11
#define LP586X_MAX_CHANNELS   (LP586X_SINKS_PER_LINE * LP586X_MAX_LINES)

#define LP586X_ANY_ON_BUS(bus)                                                                     \
	(DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(ti_lp5860, bus) ||                                       \
	 DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(ti_lp5861, bus) ||                                       \
	 DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(ti_lp5862, bus) ||                                       \
	 DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(ti_lp5864, bus) ||                                       \
	 DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(ti_lp5866, bus) ||                                       \
	 DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(ti_lp5868, bus))

#define LP586X_BUS_I2C LP586X_ANY_ON_BUS(i2c)
#define LP586X_BUS_SPI LP586X_ANY_ON_BUS(spi)

/*
 * The LP586x embeds the upper 2 bits of the 10-bit register address into the
 * 7-bit I2C device address. Compute the effective I2C address for a register.
 */
#define LP586X_I2C_EFF_ADDR(base, reg) ((uint8_t)(((base) & ~0x03U) | (((reg) >> 8) & 0x03U)))

/*
 * SPI frames start with two address bytes: the first one holds bits [9:2] of
 * the register address, the second one holds bits [1:0] in its two MSBs,
 * followed by the R/W bit (1 for write).
 */
#define LP586X_SPI_ADDR_H(reg) ((uint8_t)(((reg) >> 2) & 0xFF))
#define LP586X_SPI_ADDR_L(reg) ((uint8_t)(((reg) & 0x03) << 6))
#define LP586X_SPI_WRITE       BIT(5)

union lp586x_bus {
#if LP586X_BUS_I2C
	struct i2c_dt_spec i2c;
#endif
#if LP586X_BUS_SPI
	struct spi_dt_spec spi;
#endif
};

typedef bool (*lp586x_bus_is_ready_fn)(const union lp586x_bus *bus);
typedef int (*lp586x_bus_write_fn)(const union lp586x_bus *bus, uint16_t reg, const uint8_t *data,
				   size_t len);

struct lp586x_bus_io {
	lp586x_bus_is_ready_fn is_ready;
	lp586x_bus_write_fn write;
};

struct lp586x_config {
	union lp586x_bus bus;
	const struct lp586x_bus_io *bus_io;
	const struct gpio_dt_spec gpio_enable;
	uint8_t max_channels;
	uint8_t num_lines;
	uint8_t max_current;
	uint8_t num_leds;
	bool vsync_en;
	bool phase_shift_en;
	bool exp_scale_en;
	const struct led_info *leds_info;
};

#if LP586X_BUS_I2C
static bool lp586x_i2c_is_ready(const union lp586x_bus *bus)
{
	return i2c_is_ready_dt(&bus->i2c);
}

static int lp586x_i2c_write(const union lp586x_bus *bus, uint16_t reg, const uint8_t *data,
			    size_t len)
{
	uint8_t buf[1 + LP586X_MAX_CHANNELS];

	if (len > LP586X_MAX_CHANNELS) {
		return -EINVAL;
	}

	buf[0] = reg & 0xFF;
	memcpy(&buf[1], data, len);

	return i2c_write(bus->i2c.bus, buf, len + 1, LP586X_I2C_EFF_ADDR(bus->i2c.addr, reg));
}

static const struct lp586x_bus_io lp586x_bus_io_i2c = {
	.is_ready = lp586x_i2c_is_ready,
	.write = lp586x_i2c_write,
};
#endif /* LP586X_BUS_I2C */

#if LP586X_BUS_SPI
static bool lp586x_spi_is_ready(const union lp586x_bus *bus)
{
	return spi_is_ready_dt(&bus->spi);
}

static int lp586x_spi_write(const union lp586x_bus *bus, uint16_t reg, const uint8_t *data,
			    size_t len)
{
	uint8_t header[2] = {
		LP586X_SPI_ADDR_H(reg),
		LP586X_SPI_ADDR_L(reg) | LP586X_SPI_WRITE,
	};
	const struct spi_buf buffers[] = {
		{.buf = header, .len = sizeof(header)},
		{.buf = (uint8_t *)data, .len = len},
	};
	const struct spi_buf_set tx = {
		.buffers = buffers,
		.count = ARRAY_SIZE(buffers),
	};

	return spi_write_dt(&bus->spi, &tx);
}

static const struct lp586x_bus_io lp586x_bus_io_spi = {
	.is_ready = lp586x_spi_is_ready,
	.write = lp586x_spi_write,
};
#endif /* LP586X_BUS_SPI */

static int lp586x_write(const struct device *dev, uint16_t reg, const uint8_t *data, size_t len)
{
	const struct lp586x_config *config = dev->config;

	return config->bus_io->write(&config->bus, reg, data, len);
}

static int lp586x_write_reg(const struct device *dev, uint16_t reg, uint8_t value)
{
	return lp586x_write(dev, reg, &value, 1);
}

static const struct led_info *lp586x_led_to_info(const struct lp586x_config *config, uint32_t led)
{
	if (led < config->num_leds) {
		return &config->leds_info[led];
	}

	return NULL;
}

static int lp586x_get_info(const struct device *dev, uint32_t led, const struct led_info **info)
{
	const struct lp586x_config *config = dev->config;
	const struct led_info *led_info = lp586x_led_to_info(config, led);

	if (!led_info) {
		return -EINVAL;
	}

	*info = led_info;

	return 0;
}

static int lp586x_write_channels(const struct device *dev, uint32_t start_channel,
				 uint32_t num_channels, const uint8_t *channels)
{
	const struct lp586x_config *config = dev->config;

	if (start_channel >= config->max_channels ||
	    num_channels > config->max_channels - start_channel) {
		return -EINVAL;
	}

	if (num_channels == 0) {
		return 0;
	}

	/* PWM registers are auto-incremented by the controller in burst mode */
	return lp586x_write(dev, LP586X_PWM_BRI(start_channel), channels, num_channels);
}

static int lp586x_set_brightness(const struct device *dev, uint32_t led, uint8_t value)
{
	const struct lp586x_config *config = dev->config;
	const struct led_info *led_info = lp586x_led_to_info(config, led);

	if (!led_info) {
		return -ENODEV;
	}

	if (led_info->num_colors != 1) {
		LOG_ERR("Set_brightness called for a multi-color LED (num_colors=%d)",
			led_info->num_colors);
		return -EINVAL;
	}

	return lp586x_write_reg(dev, LP586X_PWM_BRI(led_info->index),
				(value * 0xFF) / LED_BRIGHTNESS_MAX);
}

static int lp586x_set_color(const struct device *dev, uint32_t led, uint8_t num_colors,
			    const uint8_t *color)
{
	const struct lp586x_config *config = dev->config;
	const struct led_info *led_info = lp586x_led_to_info(config, led);

	if (!led_info) {
		return -ENODEV;
	}

	if (num_colors != led_info->num_colors) {
		LOG_ERR("Invalid number of colors: got=%d, expected=%d", num_colors,
			led_info->num_colors);
		return -EINVAL;
	}

	int err = lp586x_write_channels(dev, led_info->index, led_info->num_colors, color);

	if (err) {
		LOG_ERR("Failed to set color (error %d)", err);
		return err;
	}

	return 0;
}

static int lp586x_hw_enable(const struct device *dev, bool enable)
{
	const struct lp586x_config *config = dev->config;
	int err;

	if (config->gpio_enable.port == NULL) {
		return 0;
	}

	err = gpio_pin_set_dt(&config->gpio_enable, enable);
	if (err < 0) {
		LOG_ERR("Failed to set enable gpio (error %d)", err);
		return err;
	}

	k_usleep(enable ? LP586X_ENABLE_DELAY_US : LP586X_DISABLE_DELAY_US);

	return 0;
}

static int lp586x_reset(const struct device *dev)
{
	int err = lp586x_write_reg(dev, LP586X_RESET, RESET_SW);

	if (err) {
		LOG_ERR("Failed to write RESET register (error %d)", err);
		return err;
	}

	return 0;
}

static int lp586x_enable(const struct device *dev, bool enable)
{
	int err = lp586x_write_reg(dev, LP586X_CHIP_EN, enable ? CHIP_EN : 0);

	if (err) {
		LOG_ERR("Failed to set EN Bit in CHIP_EN register (error %d)", err);
		return err;
	}

	k_usleep(LP586X_CHIP_EN_DELAY_US);
	return 0;
}

static int lp586x_initialize(const struct device *dev)
{
	const struct lp586x_config *config = dev->config;
	/* DEV_INITIAL to DEV_CONFIG3 are consecutive and written in a single burst */
	uint8_t regs[4] = {0};
	int err;

	regs[0] = DEV_INITIAL_MAX_LINE_NUM(config->num_lines);
	if (config->vsync_en) {
		regs[0] |= DEV_INITIAL_VSYNC_EN;
	}

	if (config->phase_shift_en) {
		regs[1] |= DEV_CONFIG1_PHASE_SHIFT_EN;
	}
	if (config->exp_scale_en) {
		regs[1] |= DEV_CONFIG1_EXP_SCALE_EN;
	}

	regs[3] = DEV_CONFIG3_DEFAULT | DEV_CONFIG3_MAX_CURRENT(config->max_current);

	err = lp586x_write(dev, LP586X_DEV_INITIAL, regs, sizeof(regs));
	if (err) {
		LOG_ERR("Failed to write configuration registers (error %d)", err);
		return err;
	}

	return 0;
}

static int lp586x_init(const struct device *dev)
{
	const struct lp586x_config *config = dev->config;
	int err;

	if (!config->bus_io->is_ready(&config->bus)) {
		LOG_ERR("Bus device not ready");
		return -ENODEV;
	}

	for (uint8_t led = 0; led < config->num_leds; led++) {
		const struct led_info *led_info = lp586x_led_to_info(config, led);
		uint32_t channel = led_info->index + led_info->num_colors - 1;

		if (led_info->num_colors == 0 || channel >= config->max_channels) {
			LOG_ERR("Invalid LED channel %d (max %d)", channel, config->max_channels);
			return -EINVAL;
		}
	}

	if (config->gpio_enable.port != NULL) {
		if (!gpio_is_ready_dt(&config->gpio_enable)) {
			LOG_ERR_DEVICE_NOT_READY(config->gpio_enable.port);
			return -ENODEV;
		}

		err = gpio_pin_configure_dt(&config->gpio_enable, GPIO_OUTPUT_INACTIVE);
		if (err < 0) {
			LOG_ERR("Failed to initialize enable gpio (error %d)", err);
			return err;
		}
	}

	err = lp586x_hw_enable(dev, true);
	if (err < 0) {
		LOG_ERR("Failed to enable hardware (error %d)", err);
		return err;
	}

	err = lp586x_reset(dev);
	if (err < 0) {
		LOG_ERR("Failed to reset (error %d)", err);
		return err;
	}

	err = lp586x_enable(dev, true);
	if (err < 0) {
		LOG_ERR("Failed to enable (error %d)", err);
		return err;
	}

	err = lp586x_initialize(dev);
	if (err < 0) {
		LOG_ERR("Failed to initialize (error %d)", err);
		return err;
	}

	return 0;
}

#ifdef CONFIG_PM_DEVICE
static int lp586x_pm_action(const struct device *dev, enum pm_device_action action)
{
	switch (action) {
	case PM_DEVICE_ACTION_SUSPEND:
		return lp586x_enable(dev, false);
	case PM_DEVICE_ACTION_RESUME:
		return lp586x_enable(dev, true);
	default:
		return -ENOTSUP;
	}
}
#endif /* CONFIG_PM_DEVICE */

static DEVICE_API(led, lp586x_led_api) = {
	.get_info = lp586x_get_info,
	.set_brightness = lp586x_set_brightness,
	.set_color = lp586x_set_color,
	.write_channels = lp586x_write_channels,
};

#define COLOR_MAPPING(led_node_id)                                                                 \
	const uint8_t color_mapping_##led_node_id[] = DT_PROP(led_node_id, color_mapping);

#define LED_INFO(led_node_id)                                                                      \
	{                                                                                          \
		.label = DT_PROP(led_node_id, label),                                              \
		.index = DT_PROP(led_node_id, index),                                              \
		.num_colors = DT_PROP_LEN(led_node_id, color_mapping),                             \
		.color_mapping = color_mapping_##led_node_id,                                      \
	},

#define LP586X_SPI_OPERATION (SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB)

#define LP586X_BUS_INIT(n)                                                                         \
	COND_CODE_1(DT_INST_ON_BUS(n, spi),                                                        \
		    (.bus = {.spi = SPI_DT_SPEC_INST_GET(n, LP586X_SPI_OPERATION)},                \
		     .bus_io = &lp586x_bus_io_spi,),                                               \
		    (.bus = {.i2c = I2C_DT_SPEC_INST_GET(n)},                                      \
		     .bus_io = &lp586x_bus_io_i2c,))

#define LP586X_SCAN_LINES(n, nlines) DT_INST_PROP_OR(n, scan_lines, nlines)

#define LP586X_DEVICE(n, id, nlines)                                                               \
	BUILD_ASSERT(IN_RANGE(LP586X_SCAN_LINES(n, nlines), 1, nlines),                            \
		     "scan-lines must be between 1 and " #nlines " for LP" #id);                   \
                                                                                                   \
	DT_INST_FOREACH_CHILD(n, COLOR_MAPPING)                                                    \
                                                                                                   \
	static const struct led_info lp##id##_leds_##n[] = {DT_INST_FOREACH_CHILD(n, LED_INFO)};   \
                                                                                                   \
	static const struct lp586x_config lp##id##_config_##n = {                                  \
		LP586X_BUS_INIT(n)                                                                 \
		.gpio_enable = GPIO_DT_SPEC_INST_GET_OR(n, enable_gpios, {0}),                     \
		.max_channels = LP586X_SINKS_PER_LINE * LP586X_SCAN_LINES(n, nlines),              \
		.num_lines = LP586X_SCAN_LINES(n, nlines),                                         \
		.max_current = DT_INST_ENUM_IDX(n, max_current_ma),                                \
		.num_leds = ARRAY_SIZE(lp##id##_leds_##n),                                         \
		.vsync_en = DT_INST_PROP(n, vsync_en),                                             \
		.phase_shift_en = DT_INST_PROP(n, phase_shift_en),                                 \
		.exp_scale_en = DT_INST_PROP(n, exp_scale_en),                                     \
		.leds_info = lp##id##_leds_##n,                                                    \
	};                                                                                         \
                                                                                                   \
	PM_DEVICE_DT_INST_DEFINE(n, lp586x_pm_action);                                             \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, lp586x_init, PM_DEVICE_DT_INST_GET(n), NULL,                      \
			      &lp##id##_config_##n, POST_KERNEL, CONFIG_LED_INIT_PRIORITY,         \
			      &lp586x_led_api);

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT ti_lp5860
DT_INST_FOREACH_STATUS_OKAY_VARGS(LP586X_DEVICE, 5860, 11)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT ti_lp5861
DT_INST_FOREACH_STATUS_OKAY_VARGS(LP586X_DEVICE, 5861, 1)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT ti_lp5862
DT_INST_FOREACH_STATUS_OKAY_VARGS(LP586X_DEVICE, 5862, 2)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT ti_lp5864
DT_INST_FOREACH_STATUS_OKAY_VARGS(LP586X_DEVICE, 5864, 4)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT ti_lp5866
DT_INST_FOREACH_STATUS_OKAY_VARGS(LP586X_DEVICE, 5866, 6)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT ti_lp5868
DT_INST_FOREACH_STATUS_OKAY_VARGS(LP586X_DEVICE, 5868, 8)
