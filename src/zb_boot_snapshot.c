/*
 * Zigbee Gas Counter - An open-source Zigbee gas counter project.
 * Copyright (c) 2026 Ignacio Hernández-Ros.
 *
 * This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International License. To view a copy of this license, visit
 * https://creativecommons.org/licenses/by-nc-sa/4.0/
 *
 * You may use, modify, and share this work for personal and non-commercial purposes, as long
 * as you credit the original author(s) and share any derivatives under the same license.
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(boot_snapshot, LOG_LEVEL_INF);

#include "zb_boot_snapshot.h"

static struct gm_boot_snapshot boot_snapshot = {
	.valid = false,
	.reset_cause_ret = -ENODATA,
	.supported_ret = -ENODATA,
	.clear_ret = -ENODATA,
	.main_button_latch = -1,
	.reed_latch = -1,
};

/*
 * Wake pins are taken from devicetree, so they may be on any GPIO port
 * (e.g. the nRF52840 Dongle uses SW1 on P1.06 and the reed on P0.02).
 */
#define MAIN_BTN_NODE DT_ALIAS(main_button)
#define REED_NODE     DT_ALIAS(reed_input)

#define GPIO_PORT_REG(node) \
	((NRF_GPIO_Type *)DT_REG_ADDR(DT_GPIO_CTLR(node, gpios)))

#define MAIN_BTN_PORT GPIO_PORT_REG(MAIN_BTN_NODE)
#define MAIN_BTN_PIN  DT_GPIO_PIN(MAIN_BTN_NODE, gpios)
#define REED_PORT     GPIO_PORT_REG(REED_NODE)
#define REED_PIN      DT_GPIO_PIN(REED_NODE, gpios)

struct gpio_pin_snapshot {
    uint32_t latch;
    uint32_t input;
    uint32_t pin_cnf;
    uint32_t detectmode;
};

static struct {
    struct gpio_pin_snapshot main_button;
    struct gpio_pin_snapshot reed;
} early_gpio;

static void gpio_pin_snapshot_take(struct gpio_pin_snapshot *s,
				   NRF_GPIO_Type *port, uint32_t pin)
{
    s->latch = port->LATCH;
    s->input = port->IN;
    s->pin_cnf = port->PIN_CNF[pin];
    s->detectmode = port->DETECTMODE;
}

/**
 * @brief Gives access to the boot_snapshot report collected early during boot
 * 
 * @return const struct gm_boot_snapshot* 
 */
const struct gm_boot_snapshot *gm_boot_snapshot_get(void)
{
	return &boot_snapshot;
}

static int gm_boot_snapshot_init(void)
{
	int ret;

	ret = hwinfo_get_reset_cause(&boot_snapshot.reset_cause);
	boot_snapshot.reset_cause_ret = ret;

	ret = hwinfo_get_supported_reset_cause(
		&boot_snapshot.supported_reset_cause);
	boot_snapshot.supported_ret = ret;

	boot_snapshot.valid = false;
	struct gpio_pin_snapshot late_btn;
	struct gpio_pin_snapshot late_reed;

	gpio_pin_snapshot_take(&late_btn, MAIN_BTN_PORT, MAIN_BTN_PIN);
	gpio_pin_snapshot_take(&late_reed, REED_PORT, REED_PIN);

	boot_snapshot.main_button_latch = (late_btn.latch & BIT(MAIN_BTN_PIN)) ? 1 : 0;
	boot_snapshot.reed_latch = (late_reed.latch & BIT(REED_PIN)) ? 1 : 0;

	LOG_DBG("nRF52840 FICR VARIANT=0x%08x",
		NRF_FICR->INFO.VARIANT);

	LOG_DBG("EARLY BTN : LATCH=%08x IN=%08x PIN_CNF=%08x DETECTMODE=%08x",
		early_gpio.main_button.latch, early_gpio.main_button.input,
		early_gpio.main_button.pin_cnf, early_gpio.main_button.detectmode);
	LOG_DBG("EARLY REED: LATCH=%08x IN=%08x PIN_CNF=%08x DETECTMODE=%08x",
		early_gpio.reed.latch, early_gpio.reed.input,
		early_gpio.reed.pin_cnf, early_gpio.reed.detectmode);
	LOG_DBG("LATE BTN  : LATCH=%08x IN=%08x PIN_CNF=%08x DETECTMODE=%08x",
		late_btn.latch, late_btn.input, late_btn.pin_cnf, late_btn.detectmode);
	LOG_DBG("LATE REED : LATCH=%08x IN=%08x PIN_CNF=%08x DETECTMODE=%08x",
		late_reed.latch, late_reed.input, late_reed.pin_cnf, late_reed.detectmode);

	/* LATCH is write-1-to-clear: clear exactly what was read on each port. */
	MAIN_BTN_PORT->LATCH = late_btn.latch;
	if (REED_PORT != MAIN_BTN_PORT) {
		REED_PORT->LATCH = late_reed.latch;
	}
	boot_snapshot.clear_ret = hwinfo_clear_reset_cause();
	boot_snapshot.valid = true;

	return 0;
}
SYS_INIT(gm_boot_snapshot_init, POST_KERNEL, CONFIG_GAS_DEVICE_INIT_PRIORITY);

bool gm_boot_snapshot_was_system_off_gpio(void)
{
	return boot_snapshot.valid &&
	       boot_snapshot.reset_cause_ret == 0 &&
	       (boot_snapshot.reset_cause & RESET_LOW_POWER_WAKE);
}

bool gm_boot_snapshot_was_watchdog(void)
{
	return boot_snapshot.valid &&
	       boot_snapshot.reset_cause_ret == 0 &&
	       (boot_snapshot.reset_cause & RESET_WATCHDOG);
}

bool gm_boot_snapshot_was_software(void)
{
	return boot_snapshot.valid &&
	       boot_snapshot.reset_cause_ret == 0 &&
	       (boot_snapshot.reset_cause & RESET_SOFTWARE);
}

static int gm_early_gpio_snapshot(void)
{
    gpio_pin_snapshot_take(&early_gpio.main_button, MAIN_BTN_PORT, MAIN_BTN_PIN);
    gpio_pin_snapshot_take(&early_gpio.reed, REED_PORT, REED_PIN);

    return 0;
}

SYS_INIT(gm_early_gpio_snapshot, PRE_KERNEL_1, 0);