/*
 * SGH-I747M (d2can, MSM8960) display bring-up for the XNU loader stub: PM8921 panel
 * power, MIPI DSI1 link, S6E8AA0 panel init, MDP4 scan-out in DSI video mode.
 *
 * Ported from gregdogg/d2xnu (src/ssbi.c, panel_power.c, dsi.c, mdp.c), where this
 * sequence lit the panel on the phone (docs/notes/display-bringup.md, 2026-12-04). It
 * replays the d2 kernel's board-m2-display.c / mipi_dsi_on() / mipi_samsung_disp_on().
 *
 * Runs in the stub with the MMU and caches off, before XNU: aboot switches the panel
 * off before the handoff (GPIO 4 low, L8 off, panel in reset, DSI clocks off), so
 * nothing XNU or the loader draws can reach the glass without this.
 *
 * Build-time defines (from mkxnu_d2can_3248.py): PANEL_FB (framebuffer PA, 720x1280
 * XRGB8888, stride 2880), TLM_PA (telemetry block, 0 = none), TAGS_PA (aboot's ATAGs).
 */
#ifndef D2PANEL_H
#define D2PANEL_H

#include <stddef.h>
#include <stdint.h>

#ifndef PANEL_FB
#error "PANEL_FB: framebuffer physical address"
#endif
#ifndef TLM_PA
#define TLM_PA 0
#endif

#define XRES            720u
#define YRES            1280u
#define FB_BPP          4u
#define FB_STRIDE       (XRES * FB_BPP)

/* ---- registers (LineageOS android_kernel_samsung_d2) ---- */
#define MDP_BASE            0x05100000u
#define MDP_DMA_P_CONFIG    (MDP_BASE + 0x90000u)
#define MDP_DMA_P_SIZE      (MDP_BASE + 0x90004u)
#define MDP_DMA_P_ADDR      (MDP_BASE + 0x90008u)
#define MDP_DMA_P_STRIDE    (MDP_BASE + 0x9000Cu)
#define MDP_DSI_VIDEO_EN    (MDP_BASE + 0xE0000u)

#define DSI_BASE            0x04700000u
#define DSI_CTRL            (DSI_BASE + 0x0000u)
#define DSI_STATUS          (DSI_BASE + 0x0004u)

#define MMSS_CC_BASE        0x04000000u
#define MM_AHB_EN_REG       (MMSS_CC_BASE + 0x0008u)
#define MM_DSI1_BYTE_CC     (MMSS_CC_BASE + 0x0090u)
#define MM_DSI1_ESC_CC      (MMSS_CC_BASE + 0x00CCu)
#define MM_DSI_PIXEL_CC     (MMSS_CC_BASE + 0x0130u)

#define TLMM_BASE           0x00800000u
#define TLMM_GPIO_IO(n)     (TLMM_BASE + 0x1004u + 0x10u * (n))

/* KPSS GPT: free-running 32 kHz sleep clock (delays) */
#define TMR_BASE            0x0200A000u
#define GPT_COUNT           (TMR_BASE + 0x08u)
#define GPT_ENABLE          (TMR_BASE + 0x0Cu)
#define GPT_HZ              32765u
#define TICKS_US(us)        (((us) * 32765u + 999999u) / 1000000u + 1u)
#define TICKS_MS(ms)        (((ms) * 32765u + 999u) / 1000u + 1u)

/* PM8921 */
#define PM_L8_CTRL          0x0BCu
#define PM_GPIO_REG(n)      (0x150u + (n) - 1u)
#define PM_GPIO_BANK_SHIFT  4u

static inline uint32_t readl(uint32_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static inline void writel(uint32_t v, uint32_t a) { *(volatile uint32_t *)(uintptr_t)a = v; }
static inline void dsb(void) { __asm__ volatile("dsb" ::: "memory"); }

/* ---- telemetry: block + 0x40..0x7F, this boot only (mkxnu --decode: "panel") ---- */
enum crumb {
    CR_MAGIC,       /* "PANL" once the bring-up started */
    CR_PWR_STEP,    /* enum pwr_step reached */
    CR_PWR_RC,      /* 0, or 0xEE000000 | -rc */
    CR_DSI_STEP,    /* enum dsi_step reached */
    CR_DSI_RC,
    CR_CMDS,        /* init commands sent | timeouts << 16 */
    CR_LATE,        /* late_on commands sent | timeouts << 16 */
    CR_PANEL_ID,    /* ID bytes DA | DB << 8 | DC << 16 */
    CR_DSI_PLL,     /* PLL status after enabling */
    CR_DSI_CTRL,    /* DSI_CTRL at the end (0x1F3: video mode, 4 lanes) */
    CR_VIDEO_EN,    /* MDP DSI video timing generator (1 = on) */
    CR_ACK_ERR,     /* DSI acknowledge errors */
    CR_BOARD_REV,   /* ATAG_REVISION, or 0xFFFFFFFF */
    CR_L8_CTRL,     /* PM8921 L8 control after enabling (0xCD: on, 3.1 V) */
    CR_TICKS,       /* GPT ticks the whole bring-up took */
    CR_DSI_STATUS,
    CR_COUNT
};
#define CRUMB_ERR(e)        (0xEE000000u | ((uint32_t)(e) & 0xFFFFFFu))
#define PANEL_MAGIC         0x4C4E4150u         /* "PANL" */

static inline void crumb(enum crumb c, uint32_t v)
{
    if (TLM_PA)
        writel(v, TLM_PA + 0x40u + 4u * (uint32_t)c);
}

uint32_t gpt_now(void);
void delay_ticks(uint32_t n);

int ssbi_read(uint16_t addr);
int ssbi_write(uint16_t addr, uint8_t val);

enum pwr_step {
    PWR_START = 1, PWR_L8_READ, PWR_L8_PROGRAMMED, PWR_L8_VERIFIED, PWR_22V_ON, PWR_L8_ON,
    PWR_RESET_DONE,
};
int panel_power_on(uint32_t board_rev);

enum dsi_step {
    DSI_STEP_RESETS = 1, DSI_STEP_PHY, DSI_STEP_PLL_LOCKED, DSI_STEP_CLOCKS, DSI_STEP_HOST,
    DSI_STEP_CMDS, DSI_STEP_VIDEO, DSI_STEP_MDP_TG, DSI_STEP_DONE,
};
#define DSI_ERR_PLL      (-20)
#define DSI_ERR_CMD      (-21)
int dsi_panel_on(uint32_t fb, uint32_t stride, uint32_t bpp);

void mdp_scanout_setup(uint32_t fb, uint32_t w, uint32_t h, uint32_t stride, uint32_t bpp);

/* Entry from the stub: returns 0 with the panel scanning out PANEL_FB, else < 0. */
int panel_bringup(void);

#endif
