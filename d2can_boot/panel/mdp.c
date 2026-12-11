/*
 * MDP4 scan-out path for DSI video mode (mdp4_dsi_video_on): RGB1 pipe fetches the
 * framebuffer -> layer mixer 0 (base stage) -> overlay processor 0 direct out -> DMA_P ->
 * DSI. From gregdogg/d2xnu src/mdp.c. DMA_P does not read memory itself in this mode; its
 * address, stride and size registers are still set so readers (the loader's trampoline,
 * telemetry) see the real framebuffer there.
 */
#include "d2panel.h"

#define MDP_PIPE_RGB1         2u
#define MDP_RGB1(off)         (MDP_BASE + 0x40000u + (off))
#define MDP_OVP0(off)         (MDP_BASE + 0x10000u + (off))
#define MDP_LAYERMIXER_IN_CFG (MDP_BASE + 0x10100u)
#define MDP_OVERLAY_FLUSH     (MDP_BASE + 0x18000u)
#define MDP_DMA_P_OUT_XY      (MDP_BASE + 0x90010u)

/* RGB888: tight unpack, 3 elements, 3 bytes per pixel, unpack R, G, B. */
#define MDP_FMT_RGB888        ((1u << 17) | (2u << 13) | (2u << 9) | (3u << 4) | (3u << 2) | 3u)
#define MDP_PATTERN_RGB888    ((1u << 16) | (0u << 8) | 2u)
/* Little-endian words 0x00RRGGBB, as XNU's 32-bit console writes (BGRA_8888, alpha off). */
#define MDP_FMT_XRGB8888      ((1u << 17) | (3u << 13) | (3u << 9) | (3u << 6) | (3u << 4) | \
                               (3u << 2) | 3u)
#define MDP_PATTERN_XRGB8888  ((3u << 24) | (2u << 16) | (0u << 8) | 1u)
#define MDP_STAGE_BASE        1u

void mdp_scanout_setup(uint32_t fb, uint32_t w, uint32_t h, uint32_t stride, uint32_t bpp)
{
    uint32_t size = (h << 16) | w;
    uint32_t mix = readl(MDP_LAYERMIXER_IN_CFG);

    /* RGB1 pipe (mdp4_overlay_rgb_setup), no scaling, no flip */
    writel(size, MDP_RGB1(0x00));
    writel(0, MDP_RGB1(0x04));
    writel(size, MDP_RGB1(0x08));
    writel(0, MDP_RGB1(0x0C));
    writel(fb, MDP_RGB1(0x10));
    writel(stride, MDP_RGB1(0x40));
    writel(bpp == 4u ? MDP_FMT_XRGB8888 : MDP_FMT_RGB888, MDP_RGB1(0x50));
    writel(bpp == 4u ? MDP_PATTERN_XRGB8888 : MDP_PATTERN_RGB888, MDP_RGB1(0x54));
    writel(readl(MDP_RGB1(0x58)) & (1u << 16), MDP_RGB1(0x58));   /* op mode: keep CSC bit */
    writel(0, MDP_RGB1(0x5C));
    writel(0, MDP_RGB1(0x60));

    /* overlay processor 0, direct out (mdp4_overlayproc_cfg, non-BLT) */
    writel(size, MDP_OVP0(0x08));
    writel(fb, MDP_OVP0(0x0C));
    writel(stride, MDP_OVP0(0x10));
    writel(0x01, MDP_OVP0(0x04));

    /* DMA_P takes the mixer output (mdp4_overlay_dmap_xy) */
    writel(fb, MDP_DMA_P_ADDR);
    writel(stride, MDP_DMA_P_STRIDE);
    writel(size, MDP_DMA_P_SIZE);
    writel(0, MDP_DMA_P_OUT_XY);

    /* mixer 0: unstage mixer 0's pipes (stage values 1-8), RGB1 at the base stage; leave
     * mixer 1's (values 9-15) alone (mdp4_mixer_stage_commit) */
    for (uint32_t i = 0; i < 8; i++) {
        uint32_t s = (mix >> (4u * i)) & 0xFu;
        if (s >= 1u && s <= 8u)
            mix &= ~(0xFu << (4u * i));
    }
    mix = (mix & ~(0xFu << (4u * MDP_PIPE_RGB1))) | (MDP_STAGE_BASE << (4u * MDP_PIPE_RGB1));
    writel(mix, MDP_LAYERMIXER_IN_CFG);

    /* latch mixer 0 + RGB1 (mdp4_overlay_reg_flush) */
    writel(1u | (1u << (2u + MDP_PIPE_RGB1)), MDP_OVERLAY_FLUSH);
    dsb();
}
