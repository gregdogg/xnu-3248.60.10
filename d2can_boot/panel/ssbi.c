/* PM8921 access through the MSM8960 SSBI PMIC arbiter. From gregdogg/d2xnu src/ssbi.c. */
#include "d2panel.h"

#define SSBI_BASE               0x00500000u
#define SSBI_PA_CMD_RDWRN       (1u << 24)
#define SSBI_PA_TRANS_DONE      (1u << 27)
#define SSBI_PA_TRANS_DENIED    (1u << 26)
#define SSBI_POLL_LIMIT         100000u

static int transfer(uint32_t cmd)
{
    writel(cmd, SSBI_BASE);
    for (uint32_t i = 0; i < SSBI_POLL_LIMIT; i++) {
        uint32_t st = readl(SSBI_BASE + 4u);
        if (st & SSBI_PA_TRANS_DENIED)
            return -1;
        if (st & SSBI_PA_TRANS_DONE)
            return (int)(st & 0xFFu);
    }
    return -2;
}

int ssbi_read(uint16_t addr)
{
    return transfer(SSBI_PA_CMD_RDWRN | ((uint32_t)(addr & 0x7FFFu) << 8));
}

int ssbi_write(uint16_t addr, uint8_t val)
{
    int rc = transfer(((uint32_t)(addr & 0x7FFFu) << 8) | val);
    return rc < 0 ? rc : 0;
}
