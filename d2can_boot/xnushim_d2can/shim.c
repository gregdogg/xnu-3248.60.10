#include <stdint.h>

#define KPSS_TMR_PA     0x0200a000u
#define DGT_MATCH_VAL   0x20u
#define DGT_COUNT_VAL   0x24u
#define DGT_ENABLE      0x28u
#define DGT_CLEAR       0x2cu
#define DGT_CLK_CTL     0x30u
#define WDT0_RST        0x38u
#define WDT0_EN         0x40u
#define WDT0_BARK_TIME  0x4cu
#define WDT0_BITE_TIME  0x5cu
#define TIMER_PPI_ID    18u

#define GICD_PA         0x02000000u
#define GICC_PA         0x02002000u
#define GICD_CTLR       0x000u
#define GICD_TYPER      0x004u
#define GICD_IGROUPR    0x080u
#define GICD_ISENABLER  0x100u
#define GICD_ICENABLER  0x180u
#define GICD_ISPENDR    0x200u
#define GICD_ICPENDR    0x280u
#define GICD_IPRIORITYR 0x400u
#define GICD_ITARGETSR  0x800u
#define GICD_SGIR       0xf00u
#define GICC_CTLR       0x00u
#define GICC_PMR        0x04u
#define GICC_IAR        0x0cu
#define GICC_EOIR       0x10u
#define IPI_SGI         0u

#define CPU_DECREMENTER      0x70u
#define CPU_IRQ_HANDLER      0xbcu
#define CPU_DATA_FROM_THREAD 0x5acu
#define MIN_DECREMENTER      68u
#define DGT_HZ               6750000ull

typedef uintptr_t (*ml_io_map_t)(uintptr_t pa, uint32_t size);
#define ml_io_map          ((ml_io_map_t)0x800c0bf5)
#define cpu_signal_handler ((void (*)(void))0x800bd86d)
typedef void *buf_t;
#define buf_biodone        ((void (*)(buf_t))0x800db15d)
#define buf_seterror       ((void (*)(buf_t, int))0x800da991)
#define buf_setresid       ((void (*)(buf_t, uint32_t))0x800daa0d)
#define buf_count          ((uint32_t (*)(buf_t))0x800da9f9)
#define mdevstrategy       ((void (*)(buf_t))0x800d4461)

uintptr_t kpss_tmr, gicd, gicc;
uint32_t exy_ncpus = 1, exy_wdt_sec = 0;
volatile uint32_t exy_usb_hb;
uint64_t exy_deadline[4] __attribute__((aligned(8)));
extern uint32_t dgt_wrap_state[2];
uint32_t exy_smp_boot_info[5] __attribute__((aligned(32))) = {
    0x00020001u, 0x80000000u, 0x80300000u, 0x02800000u, 0u
};
uint32_t exy_smp_cpu_data_pa[4] __attribute__((aligned(32)));
uint32_t exy_smp_entered[4] __attribute__((aligned(32)));
uint32_t exy_smp_started __attribute__((aligned(32)));
uint32_t exy_mailbox[40] __attribute__((aligned(64)));
uint32_t exy_emmc_lba, exy_var_lba, exy_var_sectors, exy_gpu_on;
void *exy_tc_head;

struct {
    uint32_t sets, v, deadline, cnt, tcon, cstat, comp, signals;
    uint32_t active, pending, rpr, hppir, tb_calls, tb_last, dec_calls, irqs;
    uint32_t irq_handler, cpu_signal, pad[6];
} exy_dbg __attribute__((aligned(32)));

struct { uint32_t reads, errors, pad[2]; uint32_t ring[64][4]; } exy_emmc_log __attribute__((aligned(32)));
struct { uint32_t count, pad[7]; uint32_t ring[16][8]; } exy_fault_log __attribute__((aligned(32)));
struct { uint32_t reads, writes, iacks, last_iack, unk_rd, unk_wr, unk_val, hw; } exy_aic_dbg __attribute__((aligned(32)));

#define LOG_MAGIC 0x474f4c58u
#define LOG_SIZE  0x40000u
struct { uint32_t magic, pos; char buf[LOG_SIZE]; } exy_log;

static inline uint32_t rd(uintptr_t a) { return *(volatile uint32_t *)a; }
static inline void wr(uintptr_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline void wr8(uintptr_t a, uint8_t v) { *(volatile uint8_t *)a = v; }

static inline uint32_t cur_cpu_id(void)
{
    uint32_t mpidr;
    __asm__ volatile("mrc p15, 0, %0, c0, c0, 5" : "=r"(mpidr));
    return mpidr & 3u;
}

static void clean_line(volatile void *p)
{
    __asm__ volatile("mcr p15, 0, %0, c7, c10, 1\ndsb" :: "r"(p) : "memory");
}

static uint64_t dgt_now(void)
{
    uint32_t lo = rd(kpss_tmr + DGT_COUNT_VAL);
    uint32_t last = dgt_wrap_state[0], hi = dgt_wrap_state[1];
    if (lo < last) {
        hi++;
        dgt_wrap_state[1] = hi;
    }
    dgt_wrap_state[0] = lo;
    return ((uint64_t)hi << 32) | lo;
}

static uint8_t *cpu_data(void)
{
    uintptr_t thread;
    __asm__ volatile("mrc p15, 0, %0, c13, c0, 4" : "=r"(thread));
    return *(uint8_t **)(thread + CPU_DATA_FROM_THREAD);
}

void exy_cpu_signal(void *source, void *target)
{
    (void)source; (void)target;
    uint32_t me = cur_cpu_id();
    exy_dbg.signals++;
    __asm__ volatile("dsb" ::: "memory");
    wr(gicd + GICD_SGIR, ((1u << me) << 16) | (1u << 15) | IPI_SGI);
}

__attribute__((section(".drv.text")))
int exy_cpu_start(void *self, uint32_t start_paddr, uint32_t arg_paddr)
{
    (void)self; (void)start_paddr; (void)arg_paddr;
    return 0;
}

__attribute__((section(".drv.text")))
void exy_cpu_quiesce(void *self) { (void)self; }

extern uint32_t exy_rtc_read_epoch(void);
extern void exy_rtc_write_epoch(uint32_t sec);
uint32_t exy_gmt_time(void) { return exy_rtc_read_epoch(); }
void exy_set_gmt_time(uint32_t sec) { exy_rtc_write_epoch(sec); }
int exy_get_utc_time(void *self, uint32_t *sec, uint32_t *usec)
{
    (void)self;
    if (sec) *sec = exy_rtc_read_epoch();
    if (usec) *usec = 0u;
    return 0;
}
void exy_set_utc_time(void *self, uint32_t sec, uint32_t usec)
{
    (void)self; (void)usec;
    exy_rtc_write_epoch(sec);
}

void exy_log_flush(void)
{
    uint32_t end = exy_log.pos;
    uint32_t start = (end > 8192u) ? (end - 8192u) : 0u;
    for (uint32_t p = start & ~31u; p <= end; p += 32u)
        clean_line(&exy_log.buf[p % LOG_SIZE]);
    clean_line(&exy_log);
    __asm__ volatile("dsb" ::: "memory");
}

__attribute__((section(".drv.text")))
int exy_halt_restart(unsigned type)
{
    if (type != 0 && type != 1 && type != 3)
        return 0;
    exy_log_flush();
    if (kpss_tmr) {
        wr(kpss_tmr + WDT0_EN, 0u);
        wr(kpss_tmr + WDT0_RST, 1u);
        wr(kpss_tmr + WDT0_BARK_TIME, 0x100u);
        wr(kpss_tmr + WDT0_BITE_TIME, 0x200u);
        wr(kpss_tmr + WDT0_EN, 1u);
    }
    for (;;)
        __asm__ volatile("wfi");
}

__attribute__((section(".drv.text")))
void exy_md_strategy(buf_t bp) { mdevstrategy(bp); }

#define AIC_INFO       0x0004u
#define AIC_CONFIG     0x0010u
#define AIC_WHOAMI     0x2000u
#define AIC_IACK       0x2004u
#define AIC_IPI_SET    0x2008u
#define AIC_TARGET     0x3000u
#define AIC_SW_SET     0x4000u
#define AIC_SW_CLR     0x4080u
#define AIC_MASK_SET   0x4100u
#define AIC_MASK_CLR   0x4180u
#define AIC_HW_STATE   0x4200u
#define AIC_EXT_INTS   192u
#define AIC_IACK_IPI   (4u << 16)
#define AIC_IACK_OTHER 1u
#define GIC_WORDS      6u

static uint32_t aic_config;

static uint32_t aic_iack(void)
{
    for (;;) {
        uint32_t iar = rd(gicc + GICC_IAR), id = iar & 0x3ffu;
        if (id == 1023u)
            return 0u;
        if (id == TIMER_PPI_ID) {
            wr(gicd + GICD_ISPENDR, 1u << TIMER_PPI_ID);
            wr(gicc + GICC_EOIR, iar);
            return 0u;
        }
        wr(gicc + GICC_EOIR, iar);
        if (id < 16u)
            return AIC_IACK_IPI | AIC_IACK_OTHER;
    }
}

uint32_t exy_aic_read(void *self, uint32_t off)
{
    (void)self;
    uint32_t w = (off & 0x7fu) / 4u + 1u;
    exy_aic_dbg.reads++;
    if (off == AIC_INFO) return ((exy_ncpus - 1u) << 16) | AIC_EXT_INTS;
    if (off == AIC_CONFIG) return aic_config;
    if (off == AIC_WHOAMI) return cur_cpu_id();
    if (off == AIC_IACK) {
        uint32_t v = aic_iack();
        exy_aic_dbg.iacks++;
        exy_aic_dbg.last_iack = v;
        return v;
    }
    if (off >= AIC_TARGET && off < AIC_TARGET + 4u * AIC_EXT_INTS) {
        uint32_t id = (off - AIC_TARGET) / 4u + 32u;
        return id < 32u * GIC_WORDS ? *(volatile uint8_t *)(gicd + GICD_ITARGETSR + id) : 0u;
    }
    if (off >= AIC_MASK_SET && off < AIC_MASK_CLR + 0x80u)
        return w < GIC_WORDS ? ~rd(gicd + GICD_ISENABLER + 4u * w) : ~0u;
    if ((off >= AIC_HW_STATE && off < AIC_HW_STATE + 0x80u) ||
        (off >= AIC_SW_SET && off < AIC_SW_CLR + 0x80u))
        return w < GIC_WORDS ? rd(gicd + GICD_ISPENDR + 4u * w) : 0u;
    return 0u;
}

void exy_aic_write(void *self, uint32_t off, uint32_t v)
{
    (void)self;
    uint32_t w = (off & 0x7fu) / 4u + 1u;
    exy_aic_dbg.writes++;
    if (off == AIC_CONFIG) aic_config = v;
    else if (off == AIC_IPI_SET) {
        uint32_t me = cur_cpu_id();
        uint32_t mask = (v & 0x0fu) | ((v & 0x80000000u) ? (1u << me) : 0u);
        if (!mask) mask = 1u << me;
        __asm__ volatile("dsb" ::: "memory");
        wr(gicd + GICD_SGIR, (mask << 16) | (1u << 15) | IPI_SGI);
    } else if (off >= AIC_TARGET && off < AIC_TARGET + 4u * AIC_EXT_INTS) {
        uint32_t id = (off - AIC_TARGET) / 4u + 32u;
        if (id < 32u * GIC_WORDS)
            wr8(gicd + GICD_ITARGETSR + id, v & 0xffu);
    } else if (off >= AIC_MASK_SET && off < AIC_MASK_SET + 0x80u && w < GIC_WORDS)
        wr(gicd + GICD_ICENABLER + 4u * w, v);
}

void exy_irq(void *target, void *refcon, void *nub, int source)
{
    (void)target; (void)refcon; (void)nub; (void)source;
    exy_dbg.irqs++;
    for (uint32_t ev; (ev = aic_iack()); )
        if (ev == (AIC_IACK_IPI | AIC_IACK_OTHER))
            cpu_signal_handler();
}

uintptr_t exy_timer_init(uintptr_t aic_unused)
{
    (void)aic_unused;
    kpss_tmr = ml_io_map(KPSS_TMR_PA, 0x1000u);
    gicd = ml_io_map(GICD_PA, 0x1000u);
    gicc = ml_io_map(GICC_PA, 0x1000u);

    wr(kpss_tmr + DGT_CLK_CTL, 3u); /* 27 MHz / 4 = 6.75 MHz */
    wr(kpss_tmr + DGT_MATCH_VAL, ~0u);
    wr(kpss_tmr + DGT_CLEAR, 1u);
    wr(kpss_tmr + DGT_ENABLE, 1u);
    dgt_wrap_state[0] = rd(kpss_tmr + DGT_COUNT_VAL);
    dgt_wrap_state[1] = 0u;

    wr(gicd + GICD_CTLR, 0u);
    uint32_t regs = (rd(gicd + GICD_TYPER) & 0x1fu) + 1u;
    for (uint32_t i = 0; i < regs; i++) {
        wr(gicd + GICD_ICENABLER + 4u * i, ~0u);
        wr(gicd + GICD_ICPENDR + 4u * i, ~0u);
        wr(gicd + GICD_IGROUPR + 4u * i, ~0u);
    }
    for (uint32_t i = 0; i < 8u * regs; i++)
        wr(gicd + GICD_IPRIORITYR + 4u * i, 0x80808080u);
    wr(gicd + GICD_IGROUPR, ~(1u << TIMER_PPI_ID));
    wr8(gicd + GICD_IPRIORITYR + TIMER_PPI_ID, 0x00u);
    wr(gicd + GICD_CTLR, 3u);
    wr(gicc + GICC_PMR, 0xf0u);
    wr(gicc + GICC_CTLR, 0x0fu);
    wr(gicd + GICD_ISENABLER, (1u << TIMER_PPI_ID) | (1u << IPI_SGI));

    uint8_t *cpu = cpu_data();
    if (!*(void **)(cpu + CPU_IRQ_HANDLER))
        *(void **)(cpu + CPU_IRQ_HANDLER) = (void *)exy_irq;
    return kpss_tmr;
}

void exy_putc(char c)
{
    uint32_t p = __sync_fetch_and_add(&exy_log.pos, 1u);
    exy_log.buf[p % LOG_SIZE] = c;
    exy_log.magic = LOG_MAGIC;
}

void exy_set_decrementer(uint32_t v, uint32_t b, uint32_t c, uint8_t *cpu)
{
    (void)b; (void)c;
    uint32_t id = *(volatile uint16_t *)cpu & 3u;
    *(volatile uint32_t *)(cpu + CPU_DECREMENTER) = v;
    if (v < MIN_DECREMENTER) v = MIN_DECREMENTER;
    if (v > (uint32_t)(10ull * DGT_HZ)) v = (uint32_t)(10ull * DGT_HZ);
    uint32_t cpsr;
    __asm__ volatile("mrs %0, cpsr\ncpsid if" : "=r"(cpsr) :: "memory");
    uint64_t now = dgt_now();
    exy_deadline[id] = now + v;
    if (id == 0u) {
        wr(kpss_tmr + DGT_MATCH_VAL, (uint32_t)now + v);
        wr(kpss_tmr + WDT0_RST, 1u);
    }
    __asm__ volatile("msr cpsr_c, %0" :: "r"(cpsr) : "memory");
    exy_dbg.sets++;
    exy_dbg.v = v;
}

void exy_amfi_init_tc(void **head) { *head = exy_tc_head; }

#define vm_fault_internal ((uint32_t (*)(void *, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))0x800792c5)
uint32_t exy_user_vm_fault_c(void *map, uint32_t va, uint32_t prot, uint32_t wiring,
                             uint32_t a4, uint32_t a5, uint32_t a6, uint32_t a7, const uint32_t *ss)
{
    (void)ss;
    return vm_fault_internal(map, va, prot, wiring, a4, a5, a6, a7);
}

__attribute__((naked)) uint32_t exy_user_vm_fault(void)
{
    __asm__ volatile(
        "push {r4, lr}\n"
        "sub sp, sp, #24\n"
        "ldr r12, [sp, #32]\n" "str r12, [sp]\n"
        "ldr r12, [sp, #36]\n" "str r12, [sp, #4]\n"
        "ldr r12, [sp, #40]\n" "str r12, [sp, #8]\n"
        "ldr r12, [sp, #44]\n" "str r12, [sp, #12]\n"
        "ldr r12, [sp, #144]\n" "str r12, [sp, #16]\n"
        "bl exy_user_vm_fault_c\n"
        "add sp, sp, #24\n"
        "pop {r4, pc}\n");
}
