/*
 * Panel power-on, as the d2 kernel does it (board-m2-display.c, VIDEO_HD_PT).
 * From gregdogg/d2xnu src/panel_power.c: L8 is programmed to 3.1 V while off and read
 * back before it is enabled, so no wrong voltage can reach the panel.
 */
#include "d2panel.h"

#define L8_VPROG_3V1        0x0Du
#define L8_T2_FINE_BIT      0x02u   /* bank 2: fine step */
#define L8_T4_RANGE_EXT     0x01u   /* bank 4: range extension */
#define PM_L8_TEST          0x0BDu
#define LDO_CTRL_ENABLE     0x80u
#define LDO_CTRL_PULLDOWN   0x40u
#define LDO_CTRL_LPM        0x20u
#define LDO_CTRL_VPROG      0x1Fu
#define REG_BANK_WRITE      0x80u
#define REG_BANK(n)         ((uint8_t)((n) << 4))
#define LDO_TEST_VPROG_UPD  0x08u
#define LDO_TEST_RANGE_SEL  0x04u

#define LCD_22V_EN_GPIO     4u      /* board rev >= 9 (board-m2.c gpio_rev table) */
#define LCD_22V_EN_MIN_REV  9u
#define LCD_RST_PMGPIO      43u
#define PMGPIO_BANK1_OUT_LO 0x98u   /* write | bank 1 | mode output | value 0 */
#define PMGPIO_BANK1_OUT_HI 0x99u

static int fail(int rc)
{
    crumb(CR_PWR_RC, CRUMB_ERR(-rc));
    return rc;
}

static int l8_test_read(uint32_t bank)
{
    int rc = ssbi_write(PM_L8_TEST, REG_BANK(bank));
    if (rc < 0)
        return rc;
    rc = ssbi_read(PM_L8_TEST);
    return rc < 0 ? rc : (rc & 0x0F);
}

static void step(enum pwr_step s)
{
    crumb(CR_PWR_STEP, s);
    dsb();
}

static int set_reset_pin(int high)
{
    return ssbi_write((uint16_t)PM_GPIO_REG(LCD_RST_PMGPIO),
                      high ? PMGPIO_BANK1_OUT_HI : PMGPIO_BANK1_OUT_LO);
}

int panel_power_on(uint32_t board_rev)
{
    int ctrl, t2, t4, rc;

    step(PWR_START);
    if (board_rev < LCD_22V_EN_MIN_REV || board_rev == 0xFFFFFFFFu)
        return fail(-11);
    if ((ctrl = ssbi_read(PM_L8_CTRL)) < 0) return fail(ctrl);
    if ((t2 = l8_test_read(2)) < 0) return fail(t2);
    if ((t4 = l8_test_read(4)) < 0) return fail(t4);
    step(PWR_L8_READ);

    /* 3.1 V with L8 still off: vprog first (0x0D is at most 3.1 V in either range), then
     * fine step and range extension (they latch on the next ctrl write), then ctrl again. */
    uint8_t off_ctrl = (uint8_t)((ctrl & LDO_CTRL_PULLDOWN) | L8_VPROG_3V1);   /* HPM, off */
    if ((rc = ssbi_write(PM_L8_CTRL, off_ctrl)) < 0) return fail(rc);
    if ((rc = ssbi_write(PM_L8_TEST, (uint8_t)((t2 & 0x01) | REG_BANK_WRITE | REG_BANK(2)
                         | LDO_TEST_VPROG_UPD | L8_T2_FINE_BIT))) < 0) return fail(rc);
    if ((rc = ssbi_write(PM_L8_TEST, (uint8_t)((t4 & 0x0E) | REG_BANK_WRITE | REG_BANK(4)
                         | L8_T4_RANGE_EXT))) < 0) return fail(rc);
    if ((rc = ssbi_write(PM_L8_CTRL, off_ctrl)) < 0) return fail(rc);
    step(PWR_L8_PROGRAMMED);

    /* Verify before any voltage reaches the panel. */
    if ((ctrl = ssbi_read(PM_L8_CTRL)) < 0) return fail(ctrl);
    if ((t2 = l8_test_read(2)) < 0) return fail(t2);
    if ((t4 = l8_test_read(4)) < 0) return fail(t4);
    if ((ctrl & (LDO_CTRL_ENABLE | LDO_CTRL_LPM | LDO_CTRL_VPROG)) != L8_VPROG_3V1
        || (t2 & (L8_T2_FINE_BIT | LDO_TEST_RANGE_SEL)) != L8_T2_FINE_BIT
        || (t4 & L8_T4_RANGE_EXT) != L8_T4_RANGE_EXT)
        return fail(-10);
    step(PWR_L8_VERIFIED);

    /* Hold the panel in reset before any rail comes up. */
    if ((rc = set_reset_pin(0)) < 0) return fail(rc);

    /* LCD_22V_EN high, 20 ms, L8 on, 25 ms (the resume path's wait), then the reset pulse. */
    writel(2, TLMM_GPIO_IO(LCD_22V_EN_GPIO));            /* GPIO_OUT bit */
    delay_ticks(TICKS_MS(20));
    step(PWR_22V_ON);

    if ((rc = ssbi_write(PM_L8_CTRL, (uint8_t)(off_ctrl | LDO_CTRL_ENABLE))) < 0) return fail(rc);
    delay_ticks(TICKS_MS(25));
    if ((ctrl = ssbi_read(PM_L8_CTRL)) >= 0)
        crumb(CR_L8_CTRL, (uint32_t)ctrl);
    step(PWR_L8_ON);

    /* active_reset_ldi(), VIDEO_HD_PT branch: 1, 500 us, 0, 5 ms, 1, 500 us. */
    if ((rc = set_reset_pin(1)) < 0) return fail(rc);
    delay_ticks(TICKS_US(500));
    if ((rc = set_reset_pin(0)) < 0) return fail(rc);
    delay_ticks(TICKS_MS(5));
    if ((rc = set_reset_pin(1)) < 0) return fail(rc);
    delay_ticks(TICKS_US(500));
    step(PWR_RESET_DONE);
    crumb(CR_PWR_RC, 0);
    return 0;
}
