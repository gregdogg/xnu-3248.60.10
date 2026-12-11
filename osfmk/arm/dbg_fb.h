/*
 * dbg_fb.h - boot checkpoint markers drawn on the boot framebuffer.
 *
 * dbg_mark(n) lights square n (16x16 px, 18 px pitch) in one row 64 px above
 * the bottom of the screen. Count the lit squares from the left to see the
 * last checkpoint reached.
 *
 * The framebuffer is the loader's (boot_args Video). arm_init() points the
 * markers at its physical address, which locore.s identity-maps until
 * arm_vm_init() switches page tables; arm_vm_init() then turns them off
 * until the platform expert maps the framebuffer and calls dbg_fb_set().
 */
#ifndef _ARM_DBG_FB_H_
#define _ARM_DBG_FB_H_

#include <stdint.h>

#define DBG_MARK_SIZE   16u
#define DBG_MARK_PITCH  18u

extern volatile uint8_t *dbg_fb_base;       /* 0: markers off */
extern uint32_t dbg_fb_stride, dbg_fb_bpp, dbg_fb_width, dbg_fb_height;

extern void dbg_fb_set(uintptr_t base, uint32_t stride, uint32_t width,
                       uint32_t height, uint32_t depth);

/*
 * Early telemetry (boot-arg tlm=<PA>, d2can loader): the boot record, reached
 * through locore.s's identity map of the framebuffer's 6 MB until
 * arm_vm_init() switches tables. Checkpoints and early console text go there,
 * so they survive a watchdog reset even when nothing reaches the screen.
 */
#define DBG_TLM_K_MAGIC     0x18    /* record words: "KERN" */
#define DBG_TLM_K_POS       0x1A    /* console bytes written */
#define DBG_TLM_K_EARLY     0x21    /* last checkpoint (+0x84) */
#define DBG_TLM_K_MASK      0x22    /* checkpoints reached, bit n (+0x88) */
#define DBG_TLM_K_SUB       0x23    /* last sub-checkpoint (+0x8C) */
#define DBG_TLM_K_TEST      0x3F    /* catcher self-test, MMU on (+0xFC) */
#define DBG_MARK_VM_SWITCH  16      /* arm_vm_init: about to switch tables */
extern volatile uint32_t *dbg_tlm;
extern uint32_t dbg_tlm_vbar;
extern void dbg_tlm_attach(const char *cmdline, uintptr_t fb, uintptr_t virt, uint32_t memsize);
extern void dbg_tlm_putc(char c);
extern void dbg_tlm_sub(uint32_t n);

static inline void dbg_mark(uint32_t n)
{
    volatile uint8_t *fb = dbg_fb_base;
    uint32_t x0 = n * DBG_MARK_PITCH, row;

    if (dbg_tlm) {
        dbg_tlm[DBG_TLM_K_EARLY] = n;
        dbg_tlm[DBG_TLM_K_MASK] |= 1u << n;
    }
    if (!fb || dbg_fb_height < 64 + DBG_MARK_SIZE || x0 + DBG_MARK_SIZE > dbg_fb_width)
        return;
    row = dbg_fb_height - 64;
    for (uint32_t y = row; y < row + DBG_MARK_SIZE; y++) {
        volatile uint8_t *p = fb + y * dbg_fb_stride + x0 * dbg_fb_bpp;
        for (uint32_t i = 0; i < DBG_MARK_SIZE * dbg_fb_bpp; i++)
            p[i] = 0xFF;
    }
}

#endif /* _ARM_DBG_FB_H_ */
