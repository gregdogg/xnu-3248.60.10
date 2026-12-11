/*
 * MIPI DSI1 host + S6E8AA0 panel bring-up for the d2 (MSM8960, MDP4, video mode),
 * replaying the d2 kernel's mipi_dsi_on() / mipi_samsung_disp_on() with register values
 * checked against a capture from TWRP with the screen on. From gregdogg/d2xnu src/dsi.c.
 */
#include "d2panel.h"

/* ---- registers (msm_dss_io_8960.c, mipi_dsi_host.c, clock-8960.c) ---- */
#define DSI(off)            (DSI_BASE + (off))
#define DSI_VID_CTRL        DSI(0x00Cu)
#define DSI_VID_DATA_CTRL   DSI(0x01Cu)
#define DSI_VID_H_ACTIVE    DSI(0x020u)
#define DSI_VID_V_ACTIVE    DSI(0x024u)
#define DSI_VID_TOTAL       DSI(0x028u)
#define DSI_VID_HSYNC       DSI(0x02Cu)
#define DSI_VID_VSYNC       DSI(0x030u)
#define DSI_VID_VSYNC_VPOS  DSI(0x034u)
#define DSI_CMD_DMA_CTRL    DSI(0x038u)
#define DSI_DMA_BASE        DSI(0x044u)
#define DSI_DMA_LEN         DSI(0x048u)
#define DSI_ACK_ERR         DSI(0x064u)
#define DSI_RDBK_DATA0      DSI(0x068u)
#define DSI_TRIG_CTRL       DSI(0x080u)
#define DSI_DMA_TRIGGER     DSI(0x08Cu)
#define DSI_LANE_CTRL       DSI(0x0A8u)
#define DSI_LANE_SWAP       DSI(0x0ACu)
#define DSI_CLKOUT_TIMING   DSI(0x0C0u)
#define DSI_EOT_CTRL        DSI(0x0C8u)
#define DSI_ERR_INT_MASK0   DSI(0x108u)
#define DSI_INTR_CTRL       DSI(0x10Cu)
#define DSI_SOFT_RESET      DSI(0x114u)
#define DSI_CLK_CTRL        DSI(0x118u)
#define DSI_PHY_SW_RESET    DSI(0x128u)
#define DSI_PLL_CTRL(i)     DSI(0x200u + 4u * (i))
#define DSI_PLL_STATUS      DSI(0x280u)
#define DSI_LN(i, off)      DSI(0x300u + 0x40u * (i) + (off))
#define DSI_LNCK(off)       DSI(0x400u + (off))
#define DSI_PHY_TIMING(i)   DSI(0x440u + 4u * (i))
#define DSI_PHY_CTRL(i)     DSI(0x470u + 4u * (i))
#define DSI_PHY_STRENGTH(i) DSI(0x480u + 4u * (i))
#define DSI_BIST_CTRL0      DSI(0x48Cu)
#define DSI_BIST_CTRL1      DSI(0x490u)
#define DSI_BIST_CTRL4      DSI(0x49Cu)
#define DSI_LDO_CTRL        DSI(0x4B0u)
#define DSI_REG_CTRL(i)     DSI(0x500u + 4u * (i))
#define DSI_CAL_PWR_CFG     DSI(0x518u)
#define DSI_CAL_HW_TRIGGER  DSI(0x528u)
#define DSI_CAL_SW_CFG2     DSI(0x534u)
#define DSI_CAL_HW_CFG0     DSI(0x538u)
#define DSI_CAL_HW_CFG1     DSI(0x53Cu)
#define DSI_CAL_HW_CFG3     DSI(0x544u)
#define DSI_CAL_HW_CFG4     DSI(0x548u)
#define DSI_CAL_STATUS      DSI(0x550u)

#define INTR_CMD_DMA_DONE       (1u << 0)
#define INTR_CMD_DMA_DONE_MASK  (1u << 1)
#define INTR_CMD_MDP_DONE_MASK  (1u << 9)
#define INTR_VIDEO_DONE_MASK    (1u << 17)
#define INTR_ERROR_MASK         (1u << 25)

#define MM_DSI1_CC          (MMSS_CC_BASE + 0x004Cu)
#define MM_DSI1_NS          (MMSS_CC_BASE + 0x0054u)
#define MM_DSI1_ESC_NS      (MMSS_CC_BASE + 0x011Cu)
#define MM_DSI_PIXEL_NS     (MMSS_CC_BASE + 0x0138u)
#define MM_SW_RESET_AHB     (MMSS_CC_BASE + 0x020Cu)
#define MM_SW_RESET_CORE    (MMSS_CC_BASE + 0x0210u)
#define RST_AHB_DSI1        ((1u << 6) | (1u << 5))   /* dsi1_m_p, dsi1_s_p */
#define RST_CORE_DSI1       ((1u << 20) | (1u << 7))  /* amp_p, dsi1 core */
#define AHB_EN_DSI1         ((1u << 24) | (1u << 18) | (1u << 9))
#define MMSS_SFPB_CFG       0x05700058u

#define MDP_DSI_VIDEO(off)  (MDP_BASE + 0xE0000u + (off))

/* DSI data types and command-DMA packet header */
#define DTYPE_GEN_WRITE   0x03
#define DTYPE_GEN_WRITE1  0x13
#define DTYPE_GEN_WRITE2  0x23
#define DTYPE_DCS_WRITE   0x05
#define DTYPE_GEN_LWRITE  0x29
#define DTYPE_DCS_LWRITE  0x39
#define DTYPE_DCS_READ    0x06
#define DTYPE_MAX_PKTSIZE 0x37
#define DSI_HDR_LAST      (1u << 31)
#define DSI_HDR_LONG_PKT  (1u << 30)
#define DSI_HDR_BTA       (1u << 29)
#define DSI_HDR_DTYPE(t)  (((uint32_t)(t) & 0x3Fu) << 16)
#define DSI_HDR_DATA2(d)  (((uint32_t)(d) & 0xFFu) << 8)
#define DSI_HDR_DATA1(d)  ((uint32_t)(d) & 0xFFu)
#define DSI_HDR_WC(n)     ((uint32_t)(n) & 0xFFFFu)
#define DSI_MAX_PAYLOAD   40u
#define DSI_BUF_WORDS     (1u + DSI_MAX_PAYLOAD / 4u)

struct dsi_cmd {
    uint8_t dtype;
    uint8_t wait_ms;
    uint8_t len;
    const uint8_t *data;
};

/* ---- the panel's data (mipi_samsung_oled_video_hd_pt.c, 4.8" S6E8AA0 lists) ---- */
static const uint8_t mtp_key_enable1[] = { 0xF0, 0x5A, 0x5A };
static const uint8_t mtp_key_enable2[] = { 0xF1, 0x5A, 0x5A };
static const uint8_t sleep_out[] = { 0x11 };
static const uint8_t panel_cond_set_4_8[] = {
    0xF8,
    0x19, 0x35, 0x00, 0x00, 0x00, 0x94, 0x00, 0x3C, 0x7D, 0x10,
    0x27, 0x08, 0x6E, 0x00, 0x00, 0x00, 0x00, 0x04, 0x08, 0x6E,
    0x00, 0x00, 0x00, 0x00, 0x08, 0x08, 0x23, 0x37, 0xC0, 0xC1,
    0x01, 0x81, 0xC1, 0x00, 0xC3, 0xF6, 0xF6, 0xC1,
};
static const uint8_t display_cond_set[] = { 0xF2, 0x80, 0x03, 0x0D };
/* FA 01 + the driver's static 300 cd gamma table (the kernel derives one from MTP). */
static const uint8_t gamma_cond_set[] = {
    0xFA, 0x01,
    0x43, 0x14, 0x45, 0xAD, 0xBE, 0xA9, 0xB0, 0xC3, 0xAF, 0xC1, 0xCD, 0xC0,
    0x95, 0xA2, 0x91, 0xAC, 0xB5, 0xAA, 0x00, 0xB0, 0x00, 0xA0, 0x00, 0xCC,
};
static const uint8_t gamma_set_update[] = { 0xF7, 0x03, 0, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t etc_cond_set1[] = { 0xF6, 0x00, 0x02, 0x00 };
static const uint8_t etc_cond_set2_4_8[] = {
    0xB6, 0x0C, 0x02, 0x03, 0x32, 0xC0, 0x44, 0x44, 0xC0, 0x00,
};
static const uint8_t etc_cond_set3_4_8[] = {
    0xD9, 0x14, 0x40, 0x0C, 0xCB, 0xCE, 0x6E, 0xC4, 0x07, 0x40, 0x41, 0xC1, 0x00, 0x60, 0x19,
};
static const uint8_t etc_cond_set8_4_8[] = { 0xF4, 0xCF, 0x0A, 0x15, 0x10, 0x19, 0x33, 0x02 };
static const uint8_t elvss_cond_set[] = { 0xB1, 0x04, 0x00, 0, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t acl_set_zero[37] = { 0xC1 };
static const uint8_t acl_on[] = { 0xC0, 0x01, 0, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t display_on[] = { 0x29 };
static const uint8_t normal_mode_on[] = { 0x13 };
static const uint8_t max_pkt_4[] = { 4, 0 };
static const uint8_t read_id1[] = { 0xDA }, read_id2[] = { 0xDB }, read_id3[] = { 0xDC };

#define CMD(t, w, a) { (t), (w), (uint8_t)sizeof(a), (a) }

static const struct dsi_cmd panel_init_cmds[] = {
    CMD(DTYPE_GEN_LWRITE, 0, mtp_key_enable1),
    CMD(DTYPE_GEN_LWRITE, 0, mtp_key_enable2),
    CMD(DTYPE_GEN_WRITE, 10, sleep_out),
    CMD(DTYPE_DCS_LWRITE, 0, panel_cond_set_4_8),
    CMD(DTYPE_GEN_LWRITE, 0, display_cond_set),
    CMD(DTYPE_GEN_LWRITE, 0, gamma_cond_set),
    CMD(DTYPE_GEN_WRITE1, 0, gamma_set_update),
    CMD(DTYPE_GEN_LWRITE, 0, etc_cond_set1),
    CMD(DTYPE_GEN_LWRITE, 0, etc_cond_set2_4_8),
    CMD(DTYPE_GEN_LWRITE, 0, etc_cond_set3_4_8),
    CMD(DTYPE_GEN_LWRITE, 120, etc_cond_set8_4_8),
    CMD(DTYPE_GEN_LWRITE, 0, elvss_cond_set),
    CMD(DTYPE_GEN_LWRITE, 0, acl_set_zero),
    CMD(DTYPE_GEN_LWRITE, 0, acl_on),
    CMD(DTYPE_GEN_WRITE, 0, display_on),
};
#define PANEL_INIT_COUNT (sizeof(panel_init_cmds) / sizeof(panel_init_cmds[0]))

static const struct dsi_cmd panel_late_cmds[] = {
    CMD(DTYPE_GEN_WRITE, 0, normal_mode_on),
    CMD(DTYPE_GEN_WRITE, 5, display_on),
};
#define PANEL_LATE_COUNT (sizeof(panel_late_cmds) / sizeof(panel_late_cmds[0]))

/* ---- link parameters: panel phy db, PLL as TWRP programmed it (500 MHz bit clock) ---- */
static const uint8_t phy_regulator[5] = { 0x0F, 0x0A, 0x04, 0x00, 0x20 };
static const uint8_t phy_timing[12] = {
    0xB8, 0x8E, 0x1F, 0x00, 0x97, 0x99, 0x22, 0x90, 0x23, 0x03, 0x04, 0xA0,
};
static const uint8_t phy_ctrl[4] = { 0x5F, 0x00, 0x00, 0x10 };
static const uint8_t phy_strength[3] = { 0xFF, 0x00, 0x06 };
static const uint8_t pll_ctrl[20] = {
    0x00, 0xF2, 0x01, 0x1A, 0x00, 0x50, 0x48, 0x63, 0x31, 0x0F,
    0x03, 0x00, 0x14, 0x03, 0x00, 0x02, 0x00, 0x20, 0x00, 0x01,
};

/* 720x1280, hspw 2, hbp 30, hfp 278, vspw 1, vbp 2, vfp 53 (as TWRP had them) */
#define H_SPW 2u
#define H_BP  30u
#define H_FP  278u
#define V_SPW 1u
#define V_BP  2u
#define V_FP  53u

/* MDP4 DSI video timing generator, offsets 0x04..0x38, as TWRP programmed it. */
static const struct { uint16_t off; uint32_t val; } mdp_tg[] = {
    { 0x04, 0x04060002u }, { 0x08, 0x0014FF50u }, { 0x0C, 0x00000406u },
    { 0x10, 0x02EF0020u }, { 0x14, 0x00000C12u }, { 0x18, 0x00142A11u },
    { 0x1C, 0 }, { 0x20, 0 }, { 0x24, 0 }, { 0x28, 0 },
    { 0x2C, 0x80000000u }, { 0x30, 0 }, { 0x38, 0 },
};

static void step(enum dsi_step s)
{
    crumb(CR_DSI_STEP, s);
    dsb();
}

static void set_bits(uint32_t addr, uint32_t bits)
{
    writel(readl(addr) | bits, addr);
}

/* Poll until (value & mask) == want, for at most `ticks` GPT ticks; returns the last value. */
static uint32_t poll(uint32_t addr, uint32_t mask, uint32_t want, uint32_t ticks)
{
    uint32_t start = gpt_now(), v;
    while (((v = readl(addr)) & mask) != want && gpt_now() - start < ticks)
        ;
    return v;
}

/* One command-DMA packet, as mipi_dsi_cmd_dma_add(); returns its byte count or 0. */
static size_t dsi_build_pkt(uint32_t buf[DSI_BUF_WORDS], const struct dsi_cmd *c)
{
    const uint8_t *p = c->data;
    uint32_t hdr = DSI_HDR_LAST;

    switch (c->dtype) {
    case DTYPE_GEN_WRITE:
    case DTYPE_GEN_WRITE1:
    case DTYPE_GEN_WRITE2:
        if (c->len == 0)
            hdr |= DSI_HDR_DTYPE(DTYPE_GEN_WRITE);
        else if (c->len == 1)
            hdr |= DSI_HDR_DTYPE(DTYPE_GEN_WRITE1) | DSI_HDR_DATA1(p[0]);
        else
            hdr |= DSI_HDR_DTYPE(DTYPE_GEN_WRITE2) | DSI_HDR_DATA1(p[0]) | DSI_HDR_DATA2(p[1]);
        buf[0] = hdr;
        return 4;
    case DTYPE_DCS_READ:
        if (c->len == 0)
            return 0;
        buf[0] = hdr | DSI_HDR_BTA | DSI_HDR_DTYPE(DTYPE_DCS_READ) | DSI_HDR_DATA1(p[0]);
        return 4;
    case DTYPE_MAX_PKTSIZE:
        if (c->len < 2)
            return 0;
        buf[0] = hdr | DSI_HDR_DTYPE(DTYPE_MAX_PKTSIZE) | DSI_HDR_DATA1(p[0]) | DSI_HDR_DATA2(p[1]);
        return 4;
    case DTYPE_DCS_WRITE:
        if (c->len == 0)
            return 0;
        buf[0] = hdr | DSI_HDR_DTYPE(DTYPE_DCS_WRITE) | DSI_HDR_DATA1(p[0]);
        return 4;
    case DTYPE_GEN_LWRITE:
    case DTYPE_DCS_LWRITE: {
        if (c->len == 0 || c->len > DSI_MAX_PAYLOAD)
            return 0;
        uint32_t padded = (c->len + 3u) & ~3u;
        for (uint32_t w = 0; w < padded / 4u; w++) {
            uint32_t word = 0;
            for (uint32_t b = 0; b < 4; b++) {
                uint32_t i = 4u * w + b;
                word |= (uint32_t)(i < c->len ? p[i] : 0xFFu) << (8u * b);
            }
            buf[1 + w] = word;
        }
        buf[0] = hdr | DSI_HDR_LONG_PKT | DSI_HDR_DTYPE(c->dtype) | DSI_HDR_WC(c->len);
        return 4u + padded;
    }
    default:
        return 0;
    }
}

/* Read by the DSI DMA engine by physical address; MMU and D-cache are off. */
static uint32_t dma_buf[DSI_BUF_WORDS] __attribute__((aligned(8)));
static uint32_t intr_mask;

/* Send one command, wait up to 40 ms for DMA done (as the kernel). 0, or -1. */
static int dsi_tx(const struct dsi_cmd *c)
{
    size_t len = dsi_build_pkt(dma_buf, c);
    if (len == 0)
        return -1;
    writel(intr_mask | INTR_CMD_DMA_DONE, DSI_INTR_CTRL);
    writel((uint32_t)(uintptr_t)dma_buf, DSI_DMA_BASE);
    writel((uint32_t)len, DSI_DMA_LEN);
    dsb();
    writel(1, DSI_DMA_TRIGGER);
    dsb();
    uint32_t v = poll(DSI_INTR_CTRL, INTR_CMD_DMA_DONE, INTR_CMD_DMA_DONE, TICKS_MS(40));
    writel(intr_mask | INTR_CMD_DMA_DONE, DSI_INTR_CTRL);
    if (c->wait_ms)
        delay_ticks(TICKS_MS(c->wait_ms));
    return (v & INTR_CMD_DMA_DONE) ? 0 : -1;
}

/* Send a list; returns sent | timeouts << 16. */
static uint32_t dsi_tx_list(const struct dsi_cmd *cmds, size_t n)
{
    uint32_t timeouts = 0;
    for (size_t i = 0; i < n; i++)
        if (dsi_tx(&cmds[i]) < 0)
            timeouts++;
    return (uint32_t)n | timeouts << 16;
}

/* One panel ID byte (mipi_dsi_cmds_rx): max return size, then a DCS read with BTA. */
static uint32_t read_panel_reg(const uint8_t *reg)
{
    const struct dsi_cmd size = { DTYPE_MAX_PKTSIZE, 0, 2, max_pkt_4 };
    const struct dsi_cmd rd = { DTYPE_DCS_READ, 0, 1, reg };
    if (dsi_tx(&size) < 0 || dsi_tx(&rd) < 0)
        return 0xEE;
    delay_ticks(TICKS_MS(1));
    return readl(DSI_RDBK_DATA0) & 0xFFu;
}

static void mmss_prepare(void)
{
    uint32_t ahb = readl(MM_SW_RESET_AHB), core = readl(MM_SW_RESET_CORE);
    /* The kernel never resets DSI1; aboot might have left it held. Release only its bits. */
    if (ahb & RST_AHB_DSI1)
        writel(ahb & ~RST_AHB_DSI1, MM_SW_RESET_AHB);
    if (core & RST_CORE_DSI1)
        writel(core & ~RST_CORE_DSI1, MM_SW_RESET_CORE);
    set_bits(MM_AHB_EN_REG, AHB_EN_DSI1);   /* mipi_dsi_ahb_ctrl(1) */
    set_bits(MMSS_SFPB_CFG, 0x1800u);       /* mipi_dsi_sfpb_cfg */
    step(DSI_STEP_RESETS);
}

static void phy_init(void)
{
    writel(0x050, DSI_PLL_CTRL(5));         /* mipi_dsi_phy_ctrl(1) */

    writel(1, DSI_PHY_SW_RESET);
    dsb();
    delay_ticks(1);
    writel(0, DSI_PHY_SW_RESET);
    dsb();
    delay_ticks(1);
    writel(0x003, DSI_REG_CTRL(0));
    writel(0x001, DSI_REG_CTRL(1));
    writel(0x001, DSI_REG_CTRL(2));
    writel(0x000, DSI_REG_CTRL(3));
    writel(0x100, DSI_REG_CTRL(4));
    writel(0x04, DSI_LDO_CTRL);
    for (uint32_t i = 0; i < 3; i++)
        writel(phy_strength[i], DSI_PHY_STRENGTH(i));
    for (uint32_t i = 0; i < 4; i++)
        writel(phy_ctrl[i], DSI_PHY_CTRL(i));
    for (uint32_t i = 0; i < 5; i++)
        writel(phy_regulator[i], DSI_REG_CTRL(i));

    /* calibration */
    writel(0x03, DSI_CAL_PWR_CFG);
    writel(0x00, DSI_CAL_SW_CFG2);
    writel(0x5A, DSI_CAL_HW_CFG1);
    writel(0x10, DSI_CAL_HW_CFG3);
    writel(0x01, DSI_CAL_HW_CFG4);
    writel(0x01, DSI_CAL_HW_CFG0);
    writel(0x01, DSI_CAL_HW_TRIGGER);
    dsb();
    delay_ticks(TICKS_MS(5));
    writel(0x00, DSI_CAL_HW_TRIGGER);
    (void)poll(DSI_CAL_STATUS, 0x10, 0, TICKS_MS(5));

    /* lanes */
    for (uint32_t i = 0; i < 4; i++) {
        writel(0x80, DSI_LN(i, 0x00));
        writel(0x45, DSI_LN(i, 0x04));
        writel(0x00, DSI_LN(i, 0x08));
        writel(0x00, DSI_LN(i, 0x0C));
        writel(0x01, DSI_LN(i, 0x14));
        writel(0x66, DSI_LN(i, 0x18));
    }
    writel(0x40, DSI_LNCK(0x00));
    writel(0x67, DSI_LNCK(0x04));
    writel(0x00, DSI_LNCK(0x08));
    writel(0x00, DSI_LNCK(0x0C));
    writel(0x01, DSI_LNCK(0x14));
    writel(0x88, DSI_LNCK(0x18));

    /* bist */
    writel(0x0F, DSI_BIST_CTRL4);
    writel(0x03, DSI_BIST_CTRL1);
    writel(0x03, DSI_BIST_CTRL0);
    writel(0x00, DSI_BIST_CTRL4);

    for (uint32_t i = 1; i < 20; i++)
        writel(pll_ctrl[i], DSI_PLL_CTRL(i));
    writel(pll_ctrl[0], DSI_PLL_CTRL(0));
    for (uint32_t i = 0; i < 12; i++)
        writel(phy_timing[i], DSI_PHY_TIMING(i));
    dsb();
    step(DSI_STEP_PHY);
}

/* Root-enable then branch-enable an MMSS RCG clock, keeping its other bits. */
static void rcg_on(uint32_t cc)
{
    uint32_t v = readl(cc);
    writel(v | 0x4u, cc);
    writel(v | 0x5u, cc);
}

static int clocks_on(void)
{
    set_bits(DSI_PLL_CTRL(0), 1);
    dsb();
    uint32_t st = poll(DSI_PLL_STATUS, 1, 1, TICKS_MS(10));
    crumb(CR_DSI_PLL, st);
    if (!(st & 1))
        return DSI_ERR_PLL;
    step(DSI_STEP_PLL_LOCKED);

    /* 4 lanes, RGB888: pixel = PLL / 3, core = PLL / 1, both from the DSI PLL. */
    writel(0x2003, MM_DSI_PIXEL_NS);
    writel(0x5, MM_DSI_PIXEL_CC);
    writel(0x0003, MM_DSI1_NS);
    writel(0x5, MM_DSI1_CC);
    rcg_on(MM_DSI1_BYTE_CC);                /* byte NS 0xB01 is already right (div 1) */
    writel(0x3B01, MM_DSI1_ESC_NS);         /* escape = byte / 4 */
    rcg_on(MM_DSI1_ESC_CC);
    dsb();
    step(DSI_STEP_CLOCKS);
    return 0;
}

static void host_init(void)
{
    writel(1, DSI_SOFT_RESET);
    dsb();
    writel(0, DSI_SOFT_RESET);
    dsb();

    writel(((H_SPW + H_BP + XRES) << 16) | (H_SPW + H_BP), DSI_VID_H_ACTIVE);
    writel(((V_SPW + V_BP + YRES) << 16) | (V_SPW + V_BP), DSI_VID_V_ACTIVE);
    writel(((V_SPW + V_BP + YRES + V_FP - 1u) << 16) | (H_SPW + H_BP + XRES + H_FP - 1u),
           DSI_VID_TOTAL);
    writel(H_SPW << 16, DSI_VID_HSYNC);
    writel(0, DSI_VID_VSYNC);
    writel(V_SPW << 16, DSI_VID_VSYNC_VPOS);

    /* pulse mode, hfp/hsa/eof-bllp/bllp power stop, burst, RGB888, VC 0 */
    writel((1u << 28) | (1u << 24) | (1u << 16) | (1u << 15) | (1u << 12) |
           (2u << 8) | (3u << 4), DSI_VID_CTRL);
    writel(0, DSI_VID_DATA_CTRL);
    writel(0x10000000u, DSI_CMD_DMA_CTRL);  /* commands in high-speed mode */
    writel(0x44, DSI_TRIG_CTRL);            /* software triggers */
    writel(0, DSI_LANE_SWAP);
    writel((0x19u << 8) | 0x30u, DSI_CLKOUT_TIMING);
    writel(0, DSI_EOT_CTRL);
    writel(0x13FF37E0u, DSI_ERR_INT_MASK0);
    intr_mask = INTR_CMD_DMA_DONE_MASK | INTR_CMD_MDP_DONE_MASK | INTR_ERROR_MASK;
    writel(intr_mask, DSI_INTR_CTRL);
    writel(0x23F, DSI_CLK_CTRL);
    writel((1u << 8) | 0xF0u | (1u << 2) | 1u, DSI_CTRL);   /* 4 lanes, command mode, on */
    set_bits(DSI_LANE_CTRL, 1u << 28);      /* clock lane held in HS, as TWRP left it */
    dsb();
    step(DSI_STEP_HOST);
}

static void record_link_state(void)
{
    crumb(CR_DSI_STATUS, readl(DSI_STATUS));
    crumb(CR_ACK_ERR, readl(DSI_ACK_ERR));
    crumb(CR_DSI_CTRL, readl(DSI_CTRL));
    crumb(CR_VIDEO_EN, readl(MDP_DSI_VIDEO_EN));
}

int dsi_panel_on(uint32_t fb, uint32_t stride, uint32_t bpp)
{
    mmss_prepare();
    phy_init();
    int rc = clocks_on();
    if (rc < 0) {
        crumb(CR_DSI_RC, CRUMB_ERR(-rc));
        record_link_state();
        return rc;
    }
    host_init();

    uint32_t cmds = dsi_tx_list(panel_init_cmds, PANEL_INIT_COUNT);
    crumb(CR_CMDS, cmds);
    step(DSI_STEP_CMDS);

    /* Is the panel listening? Its ID bytes, as mipi_samsung_manufacture_id() reads them. */
    crumb(CR_PANEL_ID, read_panel_reg(read_id1) | read_panel_reg(read_id2) << 8 |
                       read_panel_reg(read_id3) << 16);

    /* mipi_dsi_op_mode_config(DSI_VIDEO_MODE) */
    intr_mask = INTR_CMD_DMA_DONE_MASK | INTR_VIDEO_DONE_MASK;
    writel(intr_mask, DSI_INTR_CTRL);
    writel((readl(DSI_CTRL) & ~7u) | 3u, DSI_CTRL);
    dsb();
    step(DSI_STEP_VIDEO);

    /* RGB1 -> mixer 0 -> overlay 0 -> DMA_P, then the timing generator. */
    writel(0, MDP_DSI_VIDEO_EN);
    mdp_scanout_setup(fb, XRES, YRES, stride, bpp);
    for (size_t i = 0; i < sizeof(mdp_tg) / sizeof(mdp_tg[0]); i++)
        writel(mdp_tg[i].val, MDP_DSI_VIDEO(mdp_tg[i].off));
    dsb();
    writel(1, MDP_DSI_VIDEO_EN);
    dsb();
    step(DSI_STEP_MDP_TG);

    /* A few frames, then late_on in the blanking period with command mode alongside video. */
    delay_ticks(TICKS_MS(50));
    uint32_t ctrl = readl(DSI_CTRL);
    writel(ctrl | 4u, DSI_CTRL);
    uint32_t late = dsi_tx_list(panel_late_cmds, PANEL_LATE_COUNT);
    writel(ctrl, DSI_CTRL);
    dsb();
    crumb(CR_LATE, late);
    step(DSI_STEP_DONE);

    record_link_state();
    rc = ((cmds >> 16) > PANEL_INIT_COUNT / 2u) ? DSI_ERR_CMD : 0;
    crumb(CR_DSI_RC, rc < 0 ? CRUMB_ERR(-rc) : 0);
    return rc;
}
