/*
 * dbg_fb.h - boot checkpoint markers drawn on the early framebuffer.
 *
 * dbg_mark(n) lights square n (16x16 px, 18 px pitch) in a single row near the
 * bottom of the 768x1280 24bpp screen. Count the lit squares from the left to
 * see the last checkpoint reached; colour accuracy does not matter.
 *
 * Before the TTB switch the framebuffer is reached through the trampoline's
 * identity map (0x88E00000); afterwards through the static section map created
 * in arm_vm_init() (0xF8E00000).
 */
#ifndef _ARM_DBG_FB_H_
#define _ARM_DBG_FB_H_

#include <stdint.h>

#define DBG_FB_PHYS     0x88e00000u
#define DBG_FB_VA       0xF8E00000u
#define DBG_FB_STRIDE   2304u
#define DBG_MARK_ROW    1200u
#define DBG_MARK_SIZE   16u
#define DBG_MARK_PITCH  18u

static inline void dbg_mark(uint32_t n)
{
    uint32_t ttbcr;
    volatile uint8_t *fb;

    __asm__ volatile("mrc p15, 0, %0, c2, c0, 2" : "=r"(ttbcr));
    fb = (volatile uint8_t *)(((ttbcr & 7) == 2) ? DBG_FB_VA : DBG_FB_PHYS);

    for (uint32_t y = DBG_MARK_ROW; y < DBG_MARK_ROW + DBG_MARK_SIZE; y++) {
        volatile uint8_t *p = fb + y * DBG_FB_STRIDE + n * DBG_MARK_PITCH * 3;
        for (uint32_t x = 0; x < DBG_MARK_SIZE; x++, p += 3) {
            p[0] = 0xFF;
            p[1] = 0xFF;
            p[2] = 0xFF;
        }
    }
}

#endif /* _ARM_DBG_FB_H_ */
