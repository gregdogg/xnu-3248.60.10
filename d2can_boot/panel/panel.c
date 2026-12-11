/* Loader-stub entry for the d2can display bring-up (see d2panel.h). */
#include "d2panel.h"

#define ATAG_CORE      0x54410001u
#define ATAG_REVISION  0x54410007u

/* The GPT may tick between bus reads; take a value only once two reads agree. */
uint32_t gpt_now(void)
{
    uint32_t a, b = readl(GPT_COUNT);
    do {
        a = b;
        b = readl(GPT_COUNT);
    } while (a != b);
    return a;
}

void delay_ticks(uint32_t n)
{
    uint32_t start = gpt_now();
    while (gpt_now() - start < n)
        ;
}

/* ATAG_REVISION from aboot's list, or 0xFFFFFFFF. */
static uint32_t board_rev(void)
{
#ifdef TAGS_PA
    const volatile uint32_t *t = (const volatile uint32_t *)(uintptr_t)TAGS_PA;
    uint32_t pos = 0;
    if (t[1] != ATAG_CORE)
        return 0xFFFFFFFFu;
    while (pos + 2 <= 1024) {
        uint32_t size = t[pos];
        if (size < 2 || pos + size > 1024)
            break;
        if (t[pos + 1] == ATAG_REVISION)
            return t[pos + 2];
        pos += size;
    }
#endif
    return 0xFFFFFFFFu;
}

int panel_bringup(void)
{
    if (TLM_PA)
        for (uint32_t i = 0; i < CR_COUNT; i++)
            writel(0, TLM_PA + 0x40u + 4u * i);
    crumb(CR_MAGIC, PANEL_MAGIC);
    writel(1, GPT_ENABLE);
    uint32_t t0 = gpt_now();

    /* Black frame first: it is scanned out as soon as the timing generator starts. */
    volatile uint32_t *fb = (volatile uint32_t *)(uintptr_t)PANEL_FB;
    for (uint32_t i = 0; i < FB_STRIDE / 4u * YRES; i++)
        fb[i] = 0;
    dsb();

    uint32_t rev = board_rev();
    crumb(CR_BOARD_REV, rev);
    int rc = panel_power_on(rev);
    if (rc == 0)
        rc = dsi_panel_on(PANEL_FB, FB_STRIDE, FB_BPP);
    crumb(CR_TICKS, gpt_now() - t0);
    return rc;
}
