#!/usr/bin/env python3
"""Build out/xnu-d2can-3248.img: an Android boot image that boots the XNU-3248
ARM kernel built from this tree on the Samsung SGH-I747M (d2can, MSM8960).

    fastboot boot out/xnu-d2can-3248.img      (or flash it to BOOT)

aboot loads the boot image's "kernel" (a small inflate stub) at 0x80208000 and its
"ramdisk" (the zlib-compressed XNU memory image) as high as it fits below the
top 4 MB of the RAM window (the address is in the boot image header), then jumps
to the stub with the MMU and caches off. The stub identity-maps memory in 1 MB
sections, turns the MMU and caches on, inflates the image to its physical
addresses (uncached this takes about a minute; cached well under a second),
writes everything back, restores aboot's SCTLR and jumps to the trampoline. That
fills boot_args Video from the live MDP4 DMA_P scanout aboot left running
(packed RGB888, stride 0x870 on d2can: the console draws 24 bpp) and enters XNU
like iBoot would (MMU off, r0 = boot_args, physical). With --kick, on a
command-mode panel (MDP DSI_VIDEO_EN and LCDC_EN both 0) the loader and XNU
start DMA_P after drawing (boot-arg -mdp-kick). Off by default: the d2can
S6E8AA0 is a DSI video-mode panel that aboot powers off before the handoff, so
nothing reaches its glass until the panel is brought up again.

RAM window: PHYS (0x80300000; aboot owns 0x80000000..0x80300000) up to
PHYS + MEMSIZE = 0x88600000, just below Samsung's sec_log at 0x88600008. With a
live framebuffer its top 4 MB are kept from XNU: aboot's splash is at 0x88300000
there, and the fallback buffer at 0x88200000.

Memory image, from PHYS:
    kernel segments    VA 0x80001000.. -> PA VA - VIRT + PHYS (from the Mach-O)
    DeviceTree         page aligned after the kernel's last segment
    boot_args          one page
    trampoline         one page
    [ramdisk]          --ramdisk, announced as /chosen/memory-map/RAMDisk
    topOfKernelData    16 KB aligned: locore.s builds its L1 table here and
                       arm_vm_init() its page tables after it

Unlike mkxnu_d2can.py this patches nothing in the kernel: the board support is
in the kernel (pexpert/arm/pe_apq8060.c), so there are no KPATCH/AMFI/shim
offsets to keep in step with a kernelcache.

Progress without UART: bands 0..3 are painted on the screen by the stub and the
trampoline (0 stub entry, 1 image inflated, 2 trampoline, 3 green: boot_args
Video filled from DMA_P / red: DMA_P unusable), then the kernel draws dbg_mark()
squares near the bottom (1..15, arm_init checkpoints) and its text console. The
kernel also keeps a RAM log ring at the address printed as log= (same layout as
the shim's exy_log).

Telemetry (--tlm, default 0x88700000, in the carveout above the RAM window that a
warm reset into TWRP leaves alone): the stub and the trampoline record a magic,
a boot counter, stage progress, the raw MDP4 DMA_P registers, SCTLR/CPSR/r0-r2
and the watchdog state at aboot handoff, sanity words (zlib header, Mach-O magic
after inflating) and the framebuffer handed to XNU. XNU (boot-arg tlm=) maps the
block once its board code starts and copies its console log there, since TWRP's
own kernel overwrites XNU's RAM. The previous boot's record and log are kept
too. Dump the block in TWRP and decode it with --decode (layout: TLM_* below).

DMA_P fallback: if aboot's DMA_P buffer address is 0 or not in 0x8xxxxxxx (or
lies in XNU's RAM, where the kernel would overwrite it), the stub points DMA_P at
a cleared buffer in the top 4 MB of the RAM window (--no-fb-fallback: off). Raw
values are logged either way. Whether the MDP picks up the new address depends
on how aboot left it running.

Usage: mkxnu_d2can_3248.py [--args "-v serial=3"] [--ramdisk root.hfs] [--stop] [-o out/xnu-d2can-3248.img]
       [--model iPod5,1] [--compatible "N78AP iPod5,1 AppleARM"] [--board-id N] [--chip-id N]
       [--prop /product:KEY=u32:N] [--dt DeviceTree.bin] [--no-panel]

Display: aboot switches the S6E8AA0 panel off before the jump, so the stub powers it
(PM8921 L8, GPIO 4, reset on PMIC GPIO 43), brings up DSI1 and starts MDP4 video scan-out
of its own 720x1280 32-bpp buffer at the top of the RAM window (d2can_boot/panel, ported
from gregdogg/d2xnu). Progress is in the telemetry header at +0x40; --no-panel skips it.

Size limits: kernel + DeviceTree + ramdisk are inflated below the compressed copy, which
sits at the top of the RAM window (about 110 MB of ramdisk with the default window), and
the boot image must fit the 10 MB BOOT partition (so the compressed image is under 10 MB).

Decode a telemetry dump (TWRP: dd if=/dev/mem bs=4096 skip=$((0x88700)) count=$((0x81))):
       mkxnu_d2can_3248.py --decode tlm.bin
"""
import argparse, os, shutil, struct, subprocess, sys, tempfile, time, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
KERNEL = os.path.join(ROOT, "BUILD/obj/DEVELOPMENT_ARM_MSM8960_TOUCHPAD/kernel.development.msm8960_touchpad")
DTREE = os.path.join(ROOT, "fw/DeviceTree.n94ap.bin")
INFLATE_C = os.path.join(HERE, "xnushim_d2can/inflate_stub.c")
PANEL_DIR = os.path.join(HERE, "panel")    # S6E8AA0 + DSI1 + MDP4 bring-up, ported from gregdogg/d2xnu
PANEL_SRCS = ("panel.c", "panel_power.c", "ssbi.c", "dsi.c", "mdp.c")
OUT = os.path.join(ROOT, "out/xnu-d2can-3248.img")

PHYS, VIRT = 0x80300000, 0x80000000
MEMSIZE = 0x08300000            # RAM window 0x80300000..0x88600000 (/proc/iomem: RAM to 0x885fffff, sec_log at 0x88600008)
KMEM = MEMSIZE                  # what XNU gets: the window less the fallback framebuffer (set in main)
PAGE = 0x1000
L1_ALIGN = 0x4000
VM_INIT_RESERVE = 0x180000      # arm_vm_init: 2 L1 + identity/managed L2 + 1 MB L2 + vectors after top
MDP_DMA_P = 0x05190000          # MDP4 DMA_P: +0 config, +4 h << 16 | w, +8 buffer PA, +0xc stride
MDP_BASE = 0x05100000           # MDP4: DMA_P start +0xc, LCDC_EN +0xc0000, DSI_VIDEO_EN +0xe0000
MDP_DMA_P_START = MDP_BASE + 0x0C
MDP_LCDC_EN = MDP_BASE + 0xC0000
MDP_DSI_VIDEO_EN = MDP_BASE + 0xE0000
KICK_FLAG = 0x80207FF4          # stub -> trampoline: 1 = command-mode panel, kick DMA_P after drawing
SCTLR_SAVE = 0x80207FF0         # aboot's SCTLR while the stub runs with caches on (just above the stack)
KICK = False                    # --kick sets it
CACHED_INFLATE = True           # --uncached-inflate clears it
PANEL = True                    # --no-panel clears it: power the panel and start DSI video in the stub
STUB_MAX = 0x20000              # stub + panel code + stack stay below PHYS
KPSS_TMR = 0x0200A000           # KPSS timer block: WDT0_RST +0x38, EN +0x40, STS +0x44, BARK +0x4c, BITE +0x5c
WDT_HZ = 32768                  # WDT0 counts the sleep clock

# Fallback scanout buffer: top of the RAM window, kept from XNU. Defaults are d2can's panel.
FB_RESERVE = 0x400000           # 4 MB >= 1280 rows * 2944 bytes
FB_FALLBACK_PA = 0              # set in main(): PHYS + MEMSIZE - FB_RESERVE, or 0 = no fallback
FB_DEFAULT_SIZE = (1280 << 16) | 720
FB_DEFAULT_STRIDE = 720 * 3     # aboot programs DMA_P for packed RGB888 (stride 0x870 on d2can)

# Telemetry block (survives a warm reset into TWRP). Offsets are shared with
# pexpert/arm/pe_apq8060.c (tlm_*) and decode_tlm().
TLM_PA = 0x88700000
TLM_MAGIC = 0x4D4C5458          # "XTLM"
TLM_VERSION = 1
TLM_REC, TLM_PREV = 0x100, 0x200            # current / previous boot record, 0x100 bytes each
TLM_RING, TLM_PREV_RING = 0x1000, 0x41000   # current / previous XNU console log
TLM_RING_SIZE = 0x40000
TLM_SPAN = 0x81000
# record fields
R_STAGE, R_STAGES = 0x00, 0x04
R_DMAP = 0x08                   # DMA_P +0, +4, +8, +0xc at handoff (4 words)
R_SCTLR, R_CPSR, R_R0, R_R1, R_R2 = 0x18, 0x1C, 0x20, 0x24, 0x28
R_WDT_EN, R_WDT_STS = 0x2C, 0x30
R_ZIMG_WORD, R_KERN_WORD = 0x34, 0x38       # first word of the zlib image / of __TEXT after inflating
R_DMAP8_STUB = 0x3C                         # DMA_P +8 after the stub's fallback check
R_BOOT_ARGS, R_ENTRY, R_KLOG = 0x40, 0x44, 0x48
R_FB_PA, R_FB_SRC = 0x4C, 0x50              # framebuffer handed to XNU; source: 0 none, 1 live, 2 fallback, 3 --fb
R_K_MAGIC, R_K_STAGE, R_K_POS, R_K_TICKS = 0x60, 0x64, 0x68, 0x6C   # written by XNU
R_T_INF0, R_T_INF1 = 0x54, 0x58                # PMU cycle counter / 64 around inflate_boot
R_KERN_LAST = 0x5C                             # last word of the image after inflating
R_EXP_FIRST, R_EXP_LAST = 0x70, 0x74           # what those two words should be
R_MDP_VIDEO, R_MDP_LCDC = 0x78, 0x7C           # MDP DSI_VIDEO_EN / LCDC_EN at handoff (both 0: command mode)
R_SCTLR_INF = 0x80                             # SCTLR while inflating (MMU + caches on)
R_K_EARLY, R_K_MASK = 0x84, 0x88               # XNU arm_init checkpoint: last, and bit n per one reached
# Early exception catcher (vectors at TLM_PA + TLM_SPAN, VBAR set by the trampoline and by arm_init):
# Header +0x20..+0x3C, cleared by the stub each boot: a clock for this boot.
# PMCCNTR counts CPU cycles / 64 from caches_on; the KPSS GPT counts the 32 kHz sleep clock.
H_NSUB, H_CYC_ENTRY, H_CYC_KERN, H_CYC_LAST = 0x20, 0x24, 0x28, 0x2C   # arm_init.c: sub writes, cycles
H_GPT_WDT, H_GPT_PMU, H_GPT_ENTRY, H_WDT_S = 0x30, 0x34, 0x38, 0x3C   # GPT at watchdog start, PMU reset,
                                                                     # XNU entry; --wdt seconds
GPT_COUNT_OFF, GPT_ENABLE_OFF, GPT_HZ = 0x08, 0x0C, 32765
TLM_PANEL = 0x40                               # header +0x40..+0x7F: panel bring-up (d2can_boot/panel)
PANEL_MAGIC = 0x4C4E4150                       # "PANL"
PANEL_FIELDS = ["magic", "power step", "power rc", "DSI step", "DSI rc", "init cmds", "late cmds", "panel ID",
                "DSI PLL", "DSI_CTRL", "MDP video EN", "DSI ACK_ERR", "board rev", "L8 ctrl", "ticks", "DSI status"]
PWR_STEPS = {1: "start", 2: "L8 read", 3: "L8 programmed", 4: "L8 verified", 5: "+2.2 V on", 6: "L8 on", 7: "reset done"}
DSI_STEPS = {1: "resets", 2: "PHY", 3: "PLL locked", 4: "clocks", 5: "host", 6: "init cmds", 7: "video mode",
             8: "MDP timing", 9: "done"}
R_EXC = 0x90                                   # +0 magic, then the words named in EXC_FIELDS
EXC_MAGIC = 0x50435845                         # "EXCP"
EXC_FIELDS = ["vector", "lr", "spsr", "cpsr", "DFSR", "DFAR", "IFSR", "IFAR", "SCTLR", "TTBR0"] + \
             [f"r{i}" for i in range(13)] + ["sp (interrupted mode)", "lr (interrupted mode)"]
EVEC_MAGIC = 0x43455658                        # "XVEC", at the vector table + 0x20: arm_init checks it
# Catcher self-tests: write TEST to the word, execute an undefined instruction; the catcher
# answers PASS and returns. The trampoline tests with the MMU off, arm_init with it on.
R_TEST_TRAMP, R_TEST_KERN = 0xF8, 0xFC
TEST_MAGIC, PASS_MAGIC = 0x54534554, 0x53534150  # "TEST", "PASS"
R_K_SUB = 0x8C                                 # XNU sub-checkpoint around attach/PE_early_puts (last one)
K_SUBS = {0x11: "attach: KERN written", 0x15: "attach: -tlmnovbar, XNU vectors kept", 0x12: "attach: VBAR -> catcher", 0x13: "attach: catcher self-test passed",
          0x21: "PE_early_puts entered", 0x22: "PE_early_puts: back from dbg_tlm_putc",
          0x23: "PE_early_puts: back from PE_semihost_write_char", 0x24: "PE_early_puts: string done",
          0x31: "dbg_tlm_putc entered", 0x32: "dbg_tlm_putc: byte stored", 0x33: "dbg_tlm_putc: position stored"}
VECTORS = ["reset", "undefined instruction", "svc", "prefetch abort", "data abort", "unused", "irq", "fiq"]
K_MAGIC = 0x4E52454B            # "KERN"
STAGES = {1: "stub entered", 2: "inflating", 3: "inflated", 4: "trampoline", 5: "video decided", 6: "entering XNU"}
K_MARKS = {1: "arm_init entered", 2: "cpu_bootstrap", 3: "thread_bootstrap", 4: "cpu_init",
           5: "processor_bootstrap", 6: "PE_init_platform (early)", 7: "PE_init_kprintf",
           16: "arm_vm_init switching tables", 8: "arm_vm_init done", 9: "kernel_early_bootstrap",
           10: "PE_init_platform (board code)", 11: "caches on", 12: "timers started", 13: "CPU identified",
           14: "VFP", 15: "machine_startup"}
K_STAGES = {1: "telemetry attached", 2: "framebuffer init", 3: "interrupt controller", 4: "timebase", 5: "first timer tick"}

# Android boot image, as mkxnu_d2can.py: aboot puts these where the stub expects them.
STUB_PA = 0x80208000            # boot image "kernel"
STUB_SP = 0x80207ff0
TAGS_PA = 0x80200100
SECOND_PA = 0x81100000
BOOT_PAGE = 2048
BOOT_PARTITION = 10485760

# Overwritten where the IPSW DeviceTree has them (one-node-name match).
DT_SET = {
    ("cpu0", "timebase-frequency"): 6_750_000,      # KPSS DGT, pe_apq8060.c
    ("cpu0", "fixed-frequency"): 6_750_000,
    ("cpu0", "clock-frequency"): 1_500_000_000,     # Krait MSM8960
    ("cpu0", "bus-frequency"): 200_000_000,
    ("cpu0", "memory-frequency"): 533_000_000,
    ("cpu0", "peripheral-frequency"): 100_000_000,
    ("clcd", "dot-pitch"): 306,                     # Galaxy S3 306 PPI
}

# Device identity for iOS userspace (BaseBoard / libMobileGestalt / lockdownd).
# Defaults as mkxnu_d2can.py; --board-id, --chip-id, --model, --prop change them.
IDENTITY = dict(
    display_scale=2,
    board_id=8,                                     # n94ap (iPhone4,1)
    chip_id=0x8940,                                 # S5L8940X (A5)
    ecid=(0x4558594E, 0x34343132),                  # deterministic ECID
    platform_uuid=b"S3IOS935MSM8960!",              # 16 bytes: IOPlatformUUID
    serial=b"D2CANXNU3248",
)
NVRAM_SIZE = 0x2000     # kIODTNVRAMImageSize: IODTNVRAM copies nvram-proxy-data into a buffer this big


def dt_ensure(epoch, ident):
    """Properties set on every boot, nodes created if missing: {path: {key: bytes}}."""
    return {
        "/chosen": {
            # early_random() takes 64 bytes; short seeds are padded with timing jitter (random.c)
            "random-seed": os.urandom(64),
            # AppleARMPE::getGMTTimeOfDay(): calendar seconds at boot (no RTC driver)
            "rtc-epoch": u32s(epoch & 0xFFFFFFFF),
            # PE_init_platform: lets PE_i_can_has_debugger() honour debug= boot-args
            "debug-enabled": u32s(1),
            "firmware-version": b"m0xnu-d2can-xnu3248\0",
            # IODTNVRAM: exactly kIODTNVRAMImageSize (a longer one overflows its buffer)
            "nvram-proxy-data": nvram_image(NVRAM_SIZE, ident["platform_uuid"]),
            # BaseBoard BSPlatform / libMobileGestalt require non-zero display-scale & board/chip IDs
            "display-scale": u32s(ident["display_scale"]),
            "board-id": u32s(ident["board_id"]),
            "chip-id": u32s(ident["chip_id"]),
            "unique-chip-id": u32s(*ident["ecid"]),
        },
        # AppleARMPE publishes IOPlatformUUID from this when NVRAM has none
        "/options": {"platform-uuid": ident["platform_uuid"]},
        # IOPlatformSerialNumber (IODTPlatformExpert)
        "/": {"serial-number": ident["serial"] + b"\0"},
        # libMobileGestalt looks these nodes up; an IPSW DeviceTree fills in their keys
        "/product": {},
        "/defaults": {},
    }


# secure-root-prefix: Apple's AppleARMPE waits for image verification when it is set;
# this kernel's AppleARMPE never reads it, renamed anyway so no later driver does.
DT_RENAME = {
    ("device-tree", "secure-root-prefix"): "x-secure-root-prefix",
    ("chosen", "secure-root-prefix"): "x-secure-root-prefix",
}

# No driver built into this kernel binds below /arm-io, and the IPSW's A5 blocks are
# absent on MSM8960: every /arm-io child gets compatible = "disabled". Top-level board
# devices are disabled the same way.
ARM_IO_KEEP = set()
TOP_OFF = {"buttons", "dock", "charger", "baseband", "backlight", "sacm"}


def nvram_image(n, uuid=b"S3IOS935MSM8960!"):
    """CHRP NVRAM image: "common" partition with 16-byte platform-uuid so IOPlatformUUID / gethostuuid() work."""
    assert len(uuid) == 16 and b"%" not in uuid and b"\0" not in uuid, "platform-uuid: 16 bytes, no % or NUL"
    def part(sig, size, name, body=b""):
        h = bytearray(struct.pack("<BBH12s", sig, 0, size // 16, name))
        c = h[0]
        for b in h[2:]:  # CHRP header checksum: 8-bit sum with end-around carry
            c += b
            c = (c & 0xFF) + (c >> 8)
        h[1] = c
        return bytes(h) + body + bytes(size - 16 - len(body))
    half = n // 2 & ~15
    common_vars = b"platform-uuid=" + uuid + b"\x00"
    img = part(0x70, half, b"common", common_vars) + part(0x7F, n - half, b"wwwwwwwwwwww")
    assert len(img) == n and n % 16 == 0
    return img


def align(x, a):
    return (x + a - 1) & ~(a - 1)


def p2v(p):
    return p - PHYS + VIRT


def v2p(v):
    return v - VIRT + PHYS


# --- Mach-O ---------------------------------------------------------------------------

def macho(m):
    """32-bit ARM MH_EXECUTE: segments [(name, va, vmsize, fileoff, filesize)], entry, symbols."""
    magic, cputype, _, filetype, ncmds = struct.unpack_from("<IiiII", m)
    assert (magic, cputype, filetype) == (0xFEEDFACE, 12, 2), "need a 32-bit ARM MH_EXECUTE kernel"
    segs, entry, syms, off = [], None, {}, 28
    for _ in range(ncmds):
        cmd, size = struct.unpack_from("<II", m, off)
        if cmd == 1:  # LC_SEGMENT
            name = m[off + 8:off + 24].rstrip(b"\0").decode()
            va, vs, fo, fs = struct.unpack_from("<IIII", m, off + 24)
            if vs:
                segs.append((name, va, vs, fo, fs))
        elif cmd == 5:  # LC_UNIXTHREAD: flavor, count, r0..r12, sp, lr, pc
            flavor, count = struct.unpack_from("<II", m, off + 8)
            assert flavor == 1 and count >= 17, "LC_UNIXTHREAD is not ARM_THREAD_STATE"
            entry = struct.unpack_from("<I", m, off + 16 + 15 * 4)[0]
        elif cmd == 2:  # LC_SYMTAB
            symoff, nsyms, stroff, _ = struct.unpack_from("<IIII", m, off + 8)
            for i in range(nsyms):
                strx, ntype, _, _, value = struct.unpack_from("<IBBhI", m, symoff + 12 * i)
                if ntype & 0x0E == 0x0E:  # N_SECT
                    end = m.index(b"\0", stroff + strx)
                    syms[m[stroff + strx:end].decode(errors="replace")] = value
        off += size
    assert segs and entry is not None, "no segments or no LC_UNIXTHREAD"
    return sorted(segs, key=lambda s: s[1]), entry, syms


# --- Apple DeviceTree -----------------------------------------------------------------
# node: u32 nprops, u32 nchildren, props, children
# prop: char name[32], u32 length (bit 31: placeholder iBoot fills), value padded to 4

class Node:
    def __init__(self, props=None, children=None):
        self.props = props or []      # [[name, bytes]]
        self.children = children or []

    def get(self, key):
        for p in self.props:
            if p[0] == key:
                return p[1]
        return None

    def set(self, key, val):
        for p in self.props:
            if p[0] == key:
                p[1] = val
                return
        self.props.append([key, val])

    @property
    def name(self):
        v = self.get("name")
        return v.split(b"\0")[0].decode() if v else ""

    def child(self, name):
        return next((c for c in self.children if c.name == name), None)

    def walk(self, parent=None):
        yield self, parent
        for c in self.children:
            yield from c.walk(self)


def dt_parse(buf):
    def node(off):
        nprops, nchildren = struct.unpack_from("<II", buf, off)
        off += 8
        n = Node()
        for _ in range(nprops):
            key = buf[off:off + 32].split(b"\0")[0].decode()
            ln = struct.unpack_from("<I", buf, off + 32)[0] & 0x7FFFFFFF  # iBoot clears bit 31
            n.props.append([key, bytes(buf[off + 36:off + 36 + ln])])
            off += 36 + align(ln, 4)
        for _ in range(nchildren):
            c, off = node(off)
            n.children.append(c)
        return n, off
    root, end = node(0)
    assert end <= len(buf), "DeviceTree truncated"
    return root


def dt_emit(n):
    out = bytearray(struct.pack("<II", len(n.props), len(n.children)))
    for key, val in n.props:
        assert len(key) < 32, key
        out += key.encode().ljust(32, b"\0") + struct.pack("<I", len(val))
        out += val + bytes(align(len(val), 4) - len(val))
    for c in n.children:
        out += dt_emit(c)
    return bytes(out)


def u32s(*v):
    return struct.pack(f"<{len(v)}I", *v)


def cstr(s):
    return s.encode() + b"\0"


def dt_builtin():
    """Minimal DeviceTree for this kernel's built-in drivers (no IPSW DeviceTree needed)."""
    N = lambda props, children=(): Node([[k, v] for k, v in props], list(children))
    cpu0 = N([("name", cstr("cpu0")), ("device_type", cstr("cpu")), ("reg", u32s(0)),
              ("compatible", b"qcom,krait\0ARM,v7\0"), ("timebase-frequency", u32s(0)),
              ("fixed-frequency", u32s(0)), ("clock-frequency", u32s(0)), ("bus-frequency", u32s(0)),
              ("memory-frequency", u32s(0)), ("peripheral-frequency", u32s(0))])
    return N([("name", cstr("device-tree")), ("compatible", b"SGH-I747M\0MSM8960\0"),
              ("model", cstr("SGH-I747M")), ("#address-cells", u32s(1)), ("#size-cells", u32s(1))], [
        N([("name", cstr("chosen"))], [N([("name", cstr("memory-map"))])]),
        N([("name", cstr("options"))]),
        N([("name", cstr("memory")), ("device_type", cstr("memory")), ("reg", u32s(PHYS, KMEM))]),
        N([("name", cstr("cpus")), ("#address-cells", u32s(1)), ("#size-cells", u32s(0))], [cpu0]),
        N([("name", cstr("arm-io")), ("compatible", b"msm8960-io\0arm-io\0"), ("device_type", cstr("soc")),
           ("#address-cells", u32s(1)), ("#size-cells", u32s(1)), ("ranges", u32s(0, 0, 0x10000000)),
           ("reg", u32s(0, 0x10000000))]),
    ])


def dt_node(root, path):
    """Node at an absolute path, created (with a name property) where missing."""
    n = root
    for part in [p for p in path.split("/") if p]:
        c = n.child(part)
        if c is None:
            c = Node([["name", cstr(part)]])
            n.children.append(c)
        n = c
    return n


def dt_fixup(root, epoch, ramdisk=None, ident=None, extra=()):
    """Do to the DeviceTree what iBoot would, for this kernel.

    ramdisk = (phys, size): announced as /chosen/memory-map/RAMDisk (what rd=md0 mounts).
    """
    cpus = root.child("cpus")
    assert cpus and cpus.child("cpu0"), "DeviceTree has no /cpus/cpu0"
    # Uniprocessor port: AppleARMCPU binds every device_type "cpu" node; keep only cpu0.
    cpus.children = [cpus.child("cpu0")]
    chosen = root.child("chosen")
    assert chosen, "DeviceTree has no /chosen"
    for n, parent in root.walk():
        name, pname = n.name, parent.name if parent else None
        for (node, key), val in DT_SET.items():
            old = n.get(key)
            if node == name and old is not None:
                if callable(val):
                    val = val(len(old))
                if not isinstance(val, bytes):
                    val = u32s(*val) if isinstance(val, tuple) else u32s(val)
                n.set(key, val)
        for (node, key), new in DT_RENAME.items():
            for p in n.props:
                if node == name and p[0] == key:
                    p[0] = new
        if (pname == "arm-io" and name not in ARM_IO_KEEP) or (pname == "device-tree" and name in TOP_OFF):
            # IONameMatch looks at name, compatible, device_type and model
            n.set("compatible", b"disabled\0")
            for key in ("device_type", "model"):
                if n.get(key) is not None:
                    n.set(key, b"disabled\0")
    for path, props in dt_ensure(epoch, ident or IDENTITY).items():
        node = dt_node(root, path)
        for key, val in props.items():
            node.set(key, val)
    for path, key, val in extra:     # --prop, last word
        dt_node(root, path).set(key, val)
    if ramdisk:
        mm = chosen.child("memory-map")
        if mm is None:
            mm = Node([["name", cstr("memory-map")]])
            chosen.children.append(mm)
        mm.set("RAMDisk", u32s(*ramdisk))
    return root


# --- ARM code -------------------------------------------------------------------------

def tools():
    """arm-none-eabi binutils/gcc if installed, else clang + ld.lld + llvm-objcopy."""
    if shutil.which("arm-none-eabi-gcc"):
        return dict(asm=["arm-none-eabi-as", "-march=armv7-a"],
                    cc=["arm-none-eabi-gcc", "-mthumb", "-march=armv7-a", "-mfloat-abi=soft"],
                    ld=["arm-none-eabi-ld"], objcopy="arm-none-eabi-objcopy")
    tgt = ["--target=armv7a-none-eabi", "-march=armv7-a", "-mfloat-abi=soft"]
    for t in ("clang", "ld.lld", "llvm-objcopy"):
        if not shutil.which(t):
            sys.exit(f"need arm-none-eabi-{{as,gcc,ld,objcopy}} or {t}")
    return dict(asm=["clang", *tgt, "-c", "-x", "assembler"],
                cc=["clang", *tgt, "-mthumb"], ld=["ld.lld"], objcopy="llvm-objcopy")


def link_binary(objs, ld_script, d):
    t = tools()
    elf, out = os.path.join(d, "out.elf"), os.path.join(d, "out.bin")
    subprocess.run([*t["ld"], "-T", ld_script, *objs, "-o", elf], check=True)
    subprocess.run([t["objcopy"], "-O", "binary", elf, out], check=True)
    return open(out, "rb").read()


def assemble(src, base):
    t = tools()
    with tempfile.TemporaryDirectory() as d:
        s, o, lds = (os.path.join(d, n) for n in ("a.S", "a.o", "a.ld"))
        open(s, "w").write(".syntax unified\n.arm\n.global _start\n_start:\n" + src)
        subprocess.run([*t["asm"], s, "-o", o], check=True)
        open(lds, "w").write(f"SECTIONS {{ . = {base:#x}; .text : {{ *(.text*) *(.rodata*) }} }}\n")
        return link_binary([o], lds, d)


# Paints band r0 (0..15, panel height / 16 each) with colour r1 on the live DMA_P framebuffer.
# Clobbers r0-r3; needs sp.
BEACON = f"""
beacon:
\tpush\t{{r4-r6, lr}}
\tldr\tr2, ={MDP_DMA_P:#x}
\tldr\tr3, [r2, #8]
\tldr\tr4, [r2, #4]
\tldr\tr5, [r2, #12]
\tmov\tr6, r3, lsr #28\t\t@ buffer must lie in 0x8xxxxxxx
\tcmp\tr6, #8
\tbne\t2f
\tmovs\tr4, r4, lsr #20\t\t@ band height = panel height / 16
\tbeq\t2f
\tcmp\tr5, #0
\tbeq\t2f
\tmul\tr6, r0, r4\t\t\t@ first row of this band
\tmla\tr3, r6, r5, r3
\tmul\tr6, r4, r5
\tmov\tr6, r6, lsr #2\t\t@ words
1:\tstr\tr1, [r3], #4
\tsubs\tr6, r6, #1
\tbne\t1b
\tdsb
\tldr\tr2, ={KICK_FLAG:#x}\t\t@ command-mode panel: push the frame out
\tldr\tr2, [r2]
\tcmp\tr2, #1
\tldreq\tr3, ={MDP_DMA_P_START:#x}
\tstreq\tr2, [r3]
2:\tpop\t{{r4-r6, pc}}
\t.ltorg
"""
# Bands 8/9/10 = SCTLR.M / .C / .I at handoff.
PROBE = """
\tmrc\tp15, 0, r8, c1, c0, 0
\ttst\tr8, #0x1
\tmov\tr0, #8
\tldr\tr1, =0xFFFFFFFF
\tblne\tbeacon
\ttst\tr8, #0x4
\tmov\tr0, #9
\tldr\tr1, =0xFFFFFFFF
\tblne\tbeacon
\ttst\tr8, #0x1000
\tmov\tr0, #10
\tldr\tr1, =0xFFFFFFFF
\tblne\tbeacon
"""


def band(n, color):
    return f"\tmov\tr0, #{n}\n\tldr\tr1, ={color:#x}\n\tbl\tbeacon\n"


def tlm_on():
    return TLM_PA != 0


def stage(n):
    """Record stage n (1..15) in the telemetry block. Clobbers r0-r3."""
    return f"\tmov\tr0, #{n}\n\tbl\ttlm_stage\n" if tlm_on() else ""


def tlm_store(off, reg, scratch="r12"):
    """Store reg in the current record at off (no cache clean: the next stage() cleans)."""
    return f"\tldr\t{scratch}, ={TLM_PA:#x}\n\tstr\t{reg}, [{scratch}, #{TLM_REC + off:#x}]\n" if tlm_on() else ""


def helpers():
    """Routines shared by the stub and the trampoline (each has its own copy)."""
    out = BEACON
    if tlm_on():
        out += f"""
@ tlm_stage: r0 = stage. Records it and cleans the header + current record to RAM
@ (no-op with the MMU off at handoff; matters if aboot left the D-cache on). Clobbers r0-r3.
tlm_stage:
\tldr\tr3, ={TLM_PA:#x}
\tstr\tr0, [r3, #{TLM_REC + R_STAGE:#x}]
\tmov\tr1, #1
\tldr\tr2, [r3, #{TLM_REC + R_STAGES:#x}]
\torr\tr2, r2, r1, lsl r0
\tstr\tr2, [r3, #{TLM_REC + R_STAGES:#x}]
\tadd\tr2, r3, #{TLM_REC + 0x100:#x}
1:\tmcr\tp15, 0, r3, c7, c10, 1
\tadd\tr3, r3, #32
\tcmp\tr3, r2
\tblo\t1b
\tdsb
\tbx\tlr
\t.ltorg
"""
    if FB_FALLBACK_PA:
        lo, hi = PHYS, PHYS + KMEM
        out += f"""
@ fbfix: make DMA_P scan out a buffer we may draw to. r0 = 0: any 0x8xxxxxxx buffer will do
@ (stub, before inflating); r0 = 1: also refuse one overlapping XNU's RAM. Otherwise point
@ DMA_P at the cleared fallback buffer (size/stride defaults if aboot left them 0).
@ Clobbers r0-r3.
fbfix:
\tpush\t{{r4-r7, lr}}
\tldr\tr2, ={MDP_DMA_P:#x}
\tldr\tr3, [r2, #8]
\tldr\tr5, [r2, #4]
\tldr\tr6, [r2, #12]
\tmov\tr7, r3, lsr #28
\tcmp\tr7, #8
\tbne\t1f
\tmovs\tr7, r5, lsr #16\t\t@ height
\tbeq\t1f
\tcmp\tr6, #0
\tbeq\t1f
\tcmp\tr0, #0
\tbeq\t9f
\tmul\tr7, r6, r7
\tadds\tr7, r3, r7\t\t@ buffer end
\tbcs\t1f
\tldr\tr1, ={hi:#x}
\tcmp\tr3, r1
\tbhs\t9f\t\t\t@ starts above XNU RAM
\tldr\tr1, ={lo:#x}
\tcmp\tr7, r1
\tbls\t9f\t\t\t@ ends below it
1:\tldr\tr3, ={FB_FALLBACK_PA:#x}
\tldr\tr1, [r2, #8]
\tcmp\tr1, r3
\tbeq\t9f\t\t\t@ already switched
\tmovs\tr7, r5, lsr #16
\tldreq\tr5, ={FB_DEFAULT_SIZE:#x}
\tstreq\tr5, [r2, #4]
\tcmp\tr6, #0
\tldreq\tr6, ={FB_DEFAULT_STRIDE:#x}
\tstreq\tr6, [r2, #12]
\tmov\tr7, r5, lsr #16
\tmul\tr7, r6, r7\t\t@ bytes to clear
\tldr\tr1, ={FB_RESERVE:#x}
\tcmp\tr7, r1
\tbhi\t9f\t\t\t@ aboot's geometry does not fit the reserve: leave DMA_P alone
\tmov\tr0, r3
\tmov\tr1, #0
\tmov\tr7, r7, lsr #2
2:\tstr\tr1, [r0], #4
\tsubs\tr7, r7, #1
\tbne\t2b
\tdsb
\tstr\tr3, [r2, #8]
\tdsb
9:\tpop\t{{r4-r7, pc}}
\t.ltorg
"""
    return out


def panel_on():
    """The stub powers the panel when it has a buffer of its own to scan out (the fallback)."""
    return PANEL and FB_FALLBACK_PA != 0


def panel_call():
    """Stub: power the S6E8AA0, bring up DSI1 and start MDP4 video scan-out of FB_FALLBACK_PA
    (720x1280 XRGB8888, stride 2880). aboot leaves the panel off and the DSI link down; only
    DMA_P's registers survive. The trampoline then hands XNU this buffer at 32 bpp. MMU and
    caches are still off here, so the DSI command DMA reads the stub's buffer straight from RAM."""
    if not panel_on():
        return ""
    # The catcher first: a fault in the bring-up is recorded (R_EXC) instead of hanging silently.
    return f"{evec_install()}\tldr\tsp, ={STUB_SP:#x}\n\tblx\tpanel_bringup\t\t@ r0 = 0 or < 0; progress in telemetry +{TLM_PANEL:#x}\n" \
           f"\tldr\tsp, ={STUB_SP:#x}\n"


def fbfix(check_ram):
    return f"\tmov\tr0, #{1 if check_ram else 0}\n\tbl\tfbfix\n" if FB_FALLBACK_PA else ""


def trampoline(ba_phys, entry_phys, display, live_fb, stop, klog=0, static_fb=None):
    """MMU off, physical. Fill boot_args Video from DMA_P, then r0 = boot_args, enter XNU."""
    ram_lo, ram_hi = PHYS, PHYS + KMEM
    fill = f"""
{fbfix(True)}\tldr\tr2, ={MDP_DMA_P:#x}
\tldr\tr5, [r2, #8]\t\t@ buffer PA
\tldr\tr6, [r2, #4]\t\t@ h << 16 | w
\tldr\tr7, [r2, #12]\t\t@ stride in bytes
\tmov\tr8, r6, lsl #16
\tmov\tr8, r8, lsr #16\t\t@ width
\tmov\tr9, r6, lsr #16\t\t@ height
\tmov\tr10, r5, lsr #28
\tcmp\tr10, #8\t\t\t@ DRAM is 0x8xxxxxxx: anything else is an IOVA or junk
\tcmpeq\tr8, #0
\tbeq\t8f
\tcmp\tr10, #8
\tbne\t8f
\tcmp\tr9, #0
\tbeq\t8f
\t@ the kernel uses [PHYS, PHYS+KMEM) as RAM: a buffer there would be overwritten
\tmul\tr10, r7, r9
\tadds\tr10, r5, r10\t\t@ end of the buffer
\tbcs\t8f
\tldr\tr11, ={ram_lo:#x}
\tldr\tr12, ={ram_hi:#x}
\tcmp\tr5, r12
\tbhs\t1f
\tcmp\tr10, r11
\tbhi\t8f
1:\t@ depth from the stride: >= 4 bytes/pixel 32 bpp, >= 3 24 bpp (aboot's RGB888), >= 2 16 bpp
\tmov\tr10, #32
\tcmp\tr7, r8, lsl #2
\tbhs\t2f
\tmov\tr10, #24
\tadd\tr11, r8, r8, lsl #1
\tcmp\tr7, r11
\tbhs\t2f
\tmov\tr10, #16
\tcmp\tr7, r8, lsl #1
\tblo\t8f
2:\tstr\tr5, [r4, #0x14]\t@ Video.v_baseAddr
\tmov\tr11, #{display}
\tstr\tr11, [r4, #0x18]\t@ Video.v_display
\tstr\tr7, [r4, #0x1c]\t@ Video.v_rowBytes
\tstr\tr8, [r4, #0x20]\t@ Video.v_width
\tstr\tr9, [r4, #0x24]\t@ Video.v_height
\tstr\tr10, [r4, #0x28]\t@ Video.v_depth
{tlm_store(R_FB_PA, "r5")}\tldr\tr11, ={FB_FALLBACK_PA:#x}
\tcmp\tr5, r11
\tmoveq\tr11, #2
\tmovne\tr11, #1
{tlm_store(R_FB_SRC, "r11")}{band(3, 0xFF00FF00)}\tb\t9f
8:
{band(3, 0xFFFF0000)}""" if live_fb else ""
    if static_fb and tlm_on():
        fill = f"\tldr\tr5, ={static_fb[0]:#x}\n{tlm_store(R_FB_PA, 'r5')}\tmov\tr5, #3\n{tlm_store(R_FB_SRC, 'r5')}"
    consts = ""
    if tlm_on():
        consts = "".join(f"\tldr\tr5, ={v:#x}\n{tlm_store(off, 'r5')}" for off, v in
                         ((R_BOOT_ARGS, ba_phys), (R_ENTRY, entry_phys), (R_KLOG, klog)))
    return f"""
\tcpsid\tif
\tldr\tsp, ={STUB_SP:#x}
{stage(4)}{evec_install()}{consts}{band(2, 0xFF0000FF)}\tldr\tr4, ={ba_phys:#x}
{fill}9:
{stage(5)}{"1:	wfi" + chr(10) + "	b	1b" if stop else ""}
{stage(6)}{cyc_entry()}\tmov\tr0, r4
\tldr\tpc, ={entry_phys:#x}
\t.ltorg
{helpers()}{evec() if tlm_on() else ""}"""


def cyc_entry():
    """Trampoline: PMCCNTR (cycles / 64, started by caches_on) as XNU is entered."""
    if not tlm_on():
        return ""
    return (f"\tmrc\tp15, 0, r3, c9, c13, 0\n\tldr\tr12, ={TLM_PA:#x}\n\tstr\tr3, [r12, #{H_CYC_ENTRY:#x}]\n"
            f"{gpt_stamp(H_GPT_ENTRY)}\tdsb\n")


def gpt_stamp(off, enable=False):
    """Store the KPSS GPT count (32 kHz) in the header at off. Clobbers r3, r12."""
    if not tlm_on():
        return ""
    en = f"\tmov\tr3, #1\n\tstr\tr3, [r12, #{GPT_ENABLE_OFF:#x}]\n" if enable else ""
    return (f"\tldr\tr12, ={KPSS_TMR:#x}\n{en}\tldr\tr3, [r12, #{GPT_COUNT_OFF:#x}]\n"
            f"\tldr\tr12, ={TLM_PA:#x}\n\tstr\tr3, [r12, #{off:#x}]\n")


def evec():
    """Exception catcher, copied by the trampoline to TLM_PA + TLM_SPAN (identity-mapped by locore.s
    until arm_vm_init): records the exception in the current boot record and spins. Position
    independent; ARM; needs no stack. Works with the MMU on (identity) or off."""
    rec = TLM_PA + TLM_REC + R_EXC
    o = {n: 4 + 4 * i for i, n in enumerate(EXC_FIELDS)}
    ents = "".join(f"\tb\tev{i}\n" for i in range(8))
    hands = "".join(f"ev{i}:\tldr\tsp, ev_regs\n\tstmia\tsp, {{r0-r12}}\n\tmov\tr0, #{i}\n\tb\tev_common\n"
                    for i in range(8))
    t0, t1 = R_TEST_TRAMP - R_EXC, R_TEST_KERN - R_EXC
    return f"""
	.align	5
evec_start:
{ents}	.word	{EVEC_MAGIC:#x}
{hands}ev_common:
	ldr	r12, ev_rec
	@ self-test: an undefined instruction with TEST in a test word -> PASS, return after it
	cmp	r0, #1
	bne	4f
	ldr	r2, ev_test
	ldr	r3, ev_pass
	ldr	r1, [r12, #{t0}]
	cmp	r1, r2
	streq	r3, [r12, #{t0}]
	beq	3f
	ldr	r1, [r12, #{t1}]
	cmp	r1, r2
	bne	4f
	str	r3, [r12, #{t1}]
3:	dsb
	ldr	sp, ev_regs
	ldmia	sp, {{r0-r12}}
	movs	pc, lr
4:
	str	r0, [r12, #{o["vector"]}]
	str	lr, [r12, #{o["lr"]}]
	mrs	r1, spsr
	str	r1, [r12, #{o["spsr"]}]
	mrs	r2, cpsr
	str	r2, [r12, #{o["cpsr"]}]
	mrc	p15, 0, r3, c5, c0, 0
	str	r3, [r12, #{o["DFSR"]}]
	mrc	p15, 0, r3, c6, c0, 0
	str	r3, [r12, #{o["DFAR"]}]
	mrc	p15, 0, r3, c5, c0, 1
	str	r3, [r12, #{o["IFSR"]}]
	mrc	p15, 0, r3, c6, c0, 2
	str	r3, [r12, #{o["IFAR"]}]
	mrc	p15, 0, r3, c1, c0, 0
	str	r3, [r12, #{o["SCTLR"]}]
	mrc	p15, 0, r3, c2, c0, 0
	str	r3, [r12, #{o["TTBR0"]}]
	@ sp/lr of the interrupted mode (user -> system), only for the ordinary PL1 modes
	and	r1, r1, #0x1f
	cmp	r1, #0x10
	moveq	r1, #0x1f
	mov	r3, #0
	mov	r4, #0
	cmp	r1, #0x11
	cmpne	r1, #0x12
	cmpne	r1, #0x13
	cmpne	r1, #0x17
	cmpne	r1, #0x1b
	cmpne	r1, #0x1f
	bne	1f
	orr	r1, r1, #0xc0
	msr	cpsr_c, r1
	mov	r3, sp
	mov	r4, lr
	msr	cpsr_c, r2
1:	str	r3, [r12, #{o["sp (interrupted mode)"]}]
	str	r4, [r12, #{o["lr (interrupted mode)"]}]
	ldr	r3, ev_magic
	str	r3, [r12]
	dsb
2:	wfi
	b	2b
ev_rec:	.word	{rec:#x}
ev_regs:	.word	{rec + o["r0"]:#x}
ev_magic:	.word	{EXC_MAGIC:#x}
ev_test:	.word	{TEST_MAGIC:#x}
ev_pass:	.word	{PASS_MAGIC:#x}
evec_end:
"""


def evec_install():
    """Copy the catcher next to the telemetry block and point VBAR at it. Clobbers r0-r3."""
    if not tlm_on():
        return ""
    return f"""	ldr	r0, =evec_start\t\t@ linked at its load address
	ldr	r1, =evec_end
	ldr	r2, ={TLM_PA + TLM_SPAN:#x}
1:	ldr	r3, [r0], #4
	str	r3, [r2], #4
	cmp	r0, r1
	blo	1b
	dsb
	ldr	r0, ={TLM_PA + TLM_SPAN:#x}
	mcr	p15, 0, r0, c12, c0, 0\t@ VBAR (SCTLR.V is 0: low vectors via VBAR)
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0
	isb
	mrc	p15, 0, r1, c1, c0, 0\t@ high vectors would bypass VBAR
	bic	r1, r1, #(1 << 13)
	mcr	p15, 0, r1, c1, c0, 0
	isb
	ldr	r0, ={TLM_PA + TLM_REC + R_TEST_TRAMP:#x}\t@ self-test: the catcher must answer PASS
	ldr	r1, ={TEST_MAGIC:#x}
	str	r1, [r0]
	dsb
	.word	0xe7f000f0\t\t\t@ udf #0
"""


def stub_telemetry(zimg, build_id, wdt):
    """Stub entry: rotate the previous boot's record and log, start a fresh record."""
    if not tlm_on():
        return ""
    t = TLM_PA
    arm_wdt = ""
    if wdt:
        ticks = wdt * WDT_HZ
        arm_wdt = f"""
\t@ --wdt: bite after {wdt} s unless XNU's timer tick pets it (warm reset; telemetry survives)
\tldr\tr2, ={KPSS_TMR:#x}
\tmov\tr3, #0
\tstr\tr3, [r2, #0x40]
\tmov\tr3, #1
\tstr\tr3, [r2, #0x38]
\tldr\tr3, ={ticks:#x}
\tstr\tr3, [r2, #0x4c]
\tstr\tr3, [r2, #0x5c]
\tmov\tr3, #1
\tstr\tr3, [r2, #0x40]
\tmov\tr3, #{wdt}
\tstr\tr3, [r12, #{H_WDT_S:#x}]
"""
    return f"""
\tmov\tr9, r0\t\t\t@ aboot's r0-r2 (r1 machine type, r2 ATAGs)
\tmov\tr10, r1
\tmov\tr11, r2
\tldr\tr12, ={t:#x}
\tldr\tr4, ={TLM_MAGIC:#x}
\tmov\tr6, #0
\tldr\tr3, [r12]
\tcmp\tr3, r4
\tbne\t3f
\tldr\tr3, [r12, #4]
\tcmp\tr3, #{TLM_VERSION}
\tbne\t3f
\tadd\tr0, r12, #{TLM_REC:#x}\t@ keep the previous boot's record and log
\tadd\tr1, r12, #{TLM_PREV:#x}
\tmov\tr2, #0x100
\tbl\ttlm_copy
\tadd\tr0, r12, #{TLM_RING:#x}
\tadd\tr1, r12, #{TLM_PREV_RING:#x}
\tmov\tr2, #{TLM_RING_SIZE:#x}
\tbl\ttlm_copy
\tldr\tr6, [r12, #8]
3:\tadd\tr6, r6, #1
\tstr\tr4, [r12]
\tmov\tr3, #{TLM_VERSION}
\tstr\tr3, [r12, #4]
\tstr\tr6, [r12, #8]\t\t@ boot counter
\tldr\tr3, ={build_id & 0xFFFFFFFF:#x}
\tstr\tr3, [r12, #12]
\tmov\tr1, #0
\tadd\tr0, r12, #0x20\t\t@ header +0x20..+0x3F: this boot's clock
\tmov\tr2, #8
7:\tstr\tr1, [r0], #4
\tsubs\tr2, r2, #1
\tbne\t7b
\tadd\tr0, r12, #{TLM_REC:#x}
\tmov\tr2, #64
4:\tstr\tr1, [r0], #4
\tsubs\tr2, r2, #1
\tbne\t4b
\tldr\tr2, ={MDP_DMA_P:#x}
\tldr\tr3, [r2]
\tstr\tr3, [r12, #{TLM_REC + R_DMAP:#x}]
\tldr\tr3, [r2, #4]
\tstr\tr3, [r12, #{TLM_REC + R_DMAP + 4:#x}]
\tldr\tr3, [r2, #8]
\tstr\tr3, [r12, #{TLM_REC + R_DMAP + 8:#x}]
\tldr\tr3, [r2, #12]
\tstr\tr3, [r12, #{TLM_REC + R_DMAP + 12:#x}]
\tmrc\tp15, 0, r3, c1, c0, 0
\tstr\tr3, [r12, #{TLM_REC + R_SCTLR:#x}]
\tmrs\tr3, cpsr
\tstr\tr3, [r12, #{TLM_REC + R_CPSR:#x}]
\tstr\tr9, [r12, #{TLM_REC + R_R0:#x}]
\tstr\tr10, [r12, #{TLM_REC + R_R1:#x}]
\tstr\tr11, [r12, #{TLM_REC + R_R2:#x}]
\tldr\tr2, ={KPSS_TMR:#x}
\tldr\tr3, [r2, #0x40]
\tstr\tr3, [r12, #{TLM_REC + R_WDT_EN:#x}]
\tldr\tr3, [r2, #0x44]
\tstr\tr3, [r12, #{TLM_REC + R_WDT_STS:#x}]
\tldr\tr2, ={zimg:#x}
\tldr\tr3, [r2]
\tstr\tr3, [r12, #{TLM_REC + R_ZIMG_WORD:#x}]
{arm_wdt}{gpt_stamp(H_GPT_WDT, enable=True)}{stage(1)}"""


def mdp_mode():
    """Command-mode panel (DSI video and LCDC timing engines off)? Sets KICK_FLAG for the beacon."""
    rec = ""
    if tlm_on():
        rec = (f"\tldr\tr12, ={TLM_PA:#x}\n\tstr\tr2, [r12, #{TLM_REC + R_MDP_VIDEO:#x}]\n"
               f"\tstr\tr3, [r12, #{TLM_REC + R_MDP_LCDC:#x}]\n")
    kick = "\torrs\tr0, r2, r3\n\tmoveq\tr0, #1\n\tmovne\tr0, #0\n" if KICK else "\tmov\tr0, #0\n"
    return f"""\tldr\tr0, ={MDP_DSI_VIDEO_EN:#x}
\tldr\tr2, [r0]
\tldr\tr0, ={MDP_LCDC_EN:#x}
\tldr\tr3, [r0]
{rec}{kick}\tldr\tr1, ={KICK_FLAG:#x}
\tstr\tr0, [r1]
"""


# Clean + invalidate the whole data cache by set/way, every level to the LoC (v7).
DCACHE_FLUSH = """
dcache_flush_all:
\tpush\t{r4-r11, lr}
\tdmb
\tmov\tr0, #0
\tmrc\tp15, 1, r0, c0, c0, 1\t@ CLIDR
\tands\tr3, r0, #0x7000000
\tmov\tr3, r3, lsr #23\t\t@ LoC * 2
\tbeq\t5f
\tmov\tr10, #0
1:\tadd\tr2, r10, r10, lsr #1\t@ 3 * level
\tmov\tr1, r0, lsr r2
\tand\tr1, r1, #7
\tcmp\tr1, #2
\tblt\t4f\t\t\t@ no data cache at this level
\tmcr\tp15, 2, r10, c0, c0, 0\t@ CSSELR
\tisb
\tmrc\tp15, 1, r1, c0, c0, 0\t@ CCSIDR
\tand\tr2, r1, #7
\tadd\tr2, r2, #4\t\t@ log2 line bytes
\tldr\tr4, =0x3ff
\tands\tr4, r4, r1, lsr #3\t@ ways - 1
\tclz\tr5, r4
\tldr\tr7, =0x7fff
\tands\tr7, r7, r1, lsr #13\t@ sets - 1
2:\tmov\tr9, r4
3:\torr\tr11, r10, r9, lsl r5
\torr\tr11, r11, r7, lsl r2
\tmcr\tp15, 0, r11, c7, c14, 2\t@ DCCISW
\tsubs\tr9, r9, #1
\tbge\t3b
\tsubs\tr7, r7, #1
\tbge\t2b
4:\tadd\tr10, r10, #2
\tcmp\tr3, r10
\tbgt\t1b
5:\tmov\tr10, #0
\tmcr\tp15, 2, r10, c0, c0, 0
\tdsb
\tisb
\tpop\t{r4-r11, pc}
\t.ltorg
"""


def caches_on(tt):
    """Identity-map 4 GB in 1 MB sections (DRAM 0x8xxxxxxx write-back, the rest strongly ordered
    and never executed), then MMU + D/I-cache on, alignment checking off. aboot hands over with
    them off, and inflate_boot (bit-at-a-time Huffman) is very slow on uncached instruction
    fetch and data. Clobbers r0-r3, r12."""
    t0 = ""
    if tlm_on():
        t0 = f"\tmrc\tp15, 0, r3, c9, c13, 0\n{tlm_store(R_T_INF0, 'r3')}"
    sctlr = tlm_store(R_SCTLR_INF, "r0")
    return f"""\tmov\tr0, #0xd\t\t\t@ PMU: enable, reset, cycle counter / 64
\tmcr\tp15, 0, r0, c9, c12, 0
{gpt_stamp(H_GPT_PMU)}\tmov\tr0, #0x80000000
\tmcr\tp15, 0, r0, c9, c12, 1
\tldr\tr0, ={tt:#x}
\tmov\tr1, #0
\tldr\tr2, =0xc12\t\t@ section, AP=11, strongly ordered, XN
\tldr\tr3, =0x1c0e\t\t@ section, AP=11, TEX=1 C=1 B=1: write-back, write-allocate
1:\tsub\tr12, r1, #0x800
\tcmp\tr12, #0x100
\torrlo\tr12, r3, r1, lsl #20
\torrhs\tr12, r2, r1, lsl #20
\tstr\tr12, [r0, r1, lsl #2]
\tadd\tr1, r1, #1
\tcmp\tr1, #0x1000
\tbne\t1b
\tbl\tdcache_flush_all\t\t@ whatever aboot left in the caches
\tmov\tr0, #0
\tmcr\tp15, 0, r0, c8, c7, 0\t@ TLBIALL
\tmcr\tp15, 0, r0, c7, c5, 0\t@ ICIALLU
\tmcr\tp15, 0, r0, c7, c5, 6\t@ BPIALL
\tmcr\tp15, 0, r0, c2, c0, 2\t@ TTBCR = 0: TTBR0 only
\tldr\tr0, ={tt:#x}
\tmcr\tp15, 0, r0, c2, c0, 0\t@ TTBR0, walks uncached
\tmov\tr0, #3
\tmcr\tp15, 0, r0, c3, c0, 0\t@ DACR: domain 0 manager
\tdsb
\tisb
\tmrc\tp15, 0, r0, c1, c0, 0
\tldr\tr1, ={SCTLR_SAVE:#x}
\tstr\tr0, [r1]
\tbic\tr0, r0, #0x30000000\t@ TRE, AFE off
\tbic\tr0, r0, #0x2\t\t@ A off: unaligned loads are fine in Normal memory
\torr\tr0, r0, #0x1800\t\t@ I, Z
\torr\tr0, r0, #0x5\t\t@ M, C
\tmcr\tp15, 0, r0, c1, c0, 0
\tisb
{sctlr}{t0}"""


def caches_off():
    """Back to aboot's state (MMU and caches off) with everything written back. Clobbers r0-r3."""
    return f"""\tmrc\tp15, 0, r8, c9, c13, 0\t@ end of inflate, recorded once uncached
\tbl\tdcache_flush_all
\tldr\tr1, ={SCTLR_SAVE:#x}
\tldr\tr0, [r1]
\tmcr\tp15, 0, r0, c1, c0, 0
\tisb
\tbl\tdcache_flush_all\t\t@ drop lines allocated since the first pass
\tmov\tr0, #0
\tmcr\tp15, 0, r0, c8, c7, 0
\tmcr\tp15, 0, r0, c7, c5, 0
\tmcr\tp15, 0, r0, c7, c5, 6
\tdsb
\tisb
{tlm_store(R_T_INF1, "r8")}"""


def dmap8_note():
    """Record DMA_P +8 as the stub leaves it (after any fallback switch)."""
    if not tlm_on():
        return ""
    return f"\tldr\tr2, ={MDP_DMA_P:#x}\n\tldr\tr3, [r2, #8]\n{tlm_store(R_DMAP8_STUB, 'r3')}"


TLM_COPY = """
@ tlm_copy: r0 = src, r1 = dst, r2 = bytes (multiple of 32). Keeps r4-r12.
tlm_copy:
\tpush\t{r4-r10, lr}
1:\tldmia\tr0!, {r3-r10}
\tstmia\tr1!, {r3-r10}
\tsubs\tr2, r2, #32
\tbne\t1b
\tpop\t{r4-r10, pc}
"""


def inflate_stub(tramp_phys, start_phys, zimg, build_id=0, wdt=0, tt=0, words=(0, 0, 0)):
    """Boot image "kernel": runs at STUB_PA, inflates zimg to start_phys, jumps to the trampoline."""
    t = tools()
    with tempfile.TemporaryDirectory() as d:
        s, o_s, o_c, lds = (os.path.join(d, n) for n in ("e.S", "e.o", "c.o", "s.ld"))
        open(lds, "w").write(f"SECTIONS {{ . = {STUB_PA:#x}; .text : {{ *(.text.boot) *(.text*) *(.rodata*) }}"
                             " .data : { *(.data*) *(.bss*) *(COMMON) } /DISCARD/ : { *(.ARM.exidx*) } }\n")
        open(s, "w").write(f"""
\t.syntax unified
\t.arm
\t.section .text.boot, "ax"
\t.global _start
_start:
\tcpsid\tif
\tldr\tsp, ={STUB_SP:#x}
{stub_telemetry(zimg, build_id, wdt)}{mdp_mode()}{fbfix(False)}{panel_call()}{dmap8_note()}{band(0, 0xFFFFFFFF)}{PROBE}
{stage(2)}{caches_on(tt) if tt else ""}\tldr\tr0, ={zimg:#x}
\tldr\tr1, ={start_phys:#x}
\tadr\tr2, inflated
\tblx\tinflate_boot\t\t@ ends with bx r2: it does not return
inflated:
\tldr\tsp, ={STUB_SP:#x}\t\t@ inflate_boot left its frame
{caches_off() if tt else ""}\tldr\tr2, ={start_phys:#x}
\tldr\tr3, [r2]
{tlm_store(R_KERN_WORD, "r3")}\tldr\tr2, ={start_phys + max(words[2], 4) - 4:#x}
\tldr\tr3, [r2]
{tlm_store(R_KERN_LAST, "r3")}\tldr\tr3, ={words[0]:#x}
{tlm_store(R_EXP_FIRST, "r3")}\tldr\tr3, ={words[1]:#x}
{tlm_store(R_EXP_LAST, "r3")}{stage(3)}{band(1, 0xFF00FF00)}
\tmov\tr0, #0\t\t\t@ fresh code: drop stale I-cache / BTB before the jump
\tmcr\tp15, 0, r0, c7, c5, 0
\tmcr\tp15, 0, r0, c7, c5, 6
\tdsb
\tisb
\tldr\tr4, ={tramp_phys:#x}
\tbx\tr4
\t.ltorg
{helpers()}{TLM_COPY if tlm_on() else ""}{DCACHE_FLUSH if tt else ""}{evec() if tlm_on() and panel_on() else ""}""")
        subprocess.run([*t["asm"], s, "-o", o_s], check=True)
        # aboot hands over with SCTLR.A = 1 (alignment faults) and the panel code runs before
        # caches_on clears it: GCC otherwise merges byte loads into halfword/word loads.
        cflags = ["-Os", "-ffreestanding", "-fno-builtin", "-nostdlib", "-mno-unaligned-access"]
        subprocess.run([*t["cc"], *cflags, "-c", INFLATE_C, "-o", o_c], check=True)
        objs = [o_s, o_c]
        if panel_on():
            pdefs = [f"-DPANEL_FB={FB_FALLBACK_PA:#x}u", f"-DTLM_PA={TLM_PA:#x}u", f"-DTAGS_PA={TAGS_PA:#x}u"]
            for src in PANEL_SRCS:
                o = os.path.join(d, src + ".o")
                subprocess.run([*t["cc"], *cflags, "-Wall", "-ffunction-sections", "-I", PANEL_DIR, *pdefs,
                                "-c", os.path.join(PANEL_DIR, src), "-o", o], check=True)
                objs.append(o)
        blob = link_binary(objs, lds, d)
    assert STUB_PA + len(blob) + 0x1000 <= PHYS, f"inflate stub too big: {len(blob):#x}"
    assert len(blob) <= STUB_MAX, f"inflate stub too big: {len(blob):#x}"
    return blob


# --- image ----------------------------------------------------------------------------

def boot_args(top, dt_phys, dt_len, cmdline, video):
    """struct boot_args, pexpert/pexpert/arm/boot.h (Revision 1, Version 2)."""
    cmd_b = cmdline.encode()
    if len(cmd_b) >= 256:
        raise ValueError(f"boot-args too long ({len(cmd_b)} >= 256 bytes): {cmdline!r}")
    ba = struct.pack("<HHIIII6IIII256s", 1, 2, VIRT, PHYS, KMEM, top, *video,
                     0, p2v(dt_phys), dt_len, cmd_b)
    assert len(ba) == 0x138
    return ba


def build(kernel, dt_path, cmdline, ramdisk=None, stop=False, live_fb=True, static_fb=None, epoch=None,
          ident=None, extra=()):
    m = open(kernel, "rb").read()
    segs, entry, syms = macho(m)
    assert entry & 1 == 0, f"entry {entry:#x} is Thumb: locore.s _start is ARM"
    assert segs[0][1] >= VIRT and (segs[0][1] - VIRT) % PAGE == 0, f"__TEXT at {segs[0][1]:#x}"
    start = v2p(segs[0][1])
    kend = v2p(max(va + vs for _, va, vs, _, _ in segs))

    if dt_path:
        dt_root = dt_parse(open(dt_path, "rb").read())
    else:
        dt_root = dt_builtin()
    rd = open(ramdisk, "rb").read() if ramdisk else b""
    epoch = int(time.time()) if epoch is None else epoch

    # Layout. The DeviceTree's size depends on the RAMDisk entry, not on its address:
    # emit once with a dummy range to size it.
    dt_phys = align(kend, PAGE)
    dt_len = len(dt_emit(dt_fixup(dt_parse(dt_emit(dt_root)), epoch, (0, 0) if rd else None, ident, extra)))
    ba_phys = align(dt_phys + dt_len, PAGE)
    tr_phys = ba_phys + PAGE
    rd_phys = align(tr_phys + PAGE, PAGE)
    top = align(rd_phys + len(rd), L1_ALIGN)
    assert top + VM_INIT_RESERVE <= PHYS + KMEM, \
        f"image top {top:#x} leaves no room for page tables below {PHYS + KMEM:#x}"

    dt = dt_emit(dt_fixup(dt_root, epoch, (rd_phys, len(rd)) if rd else None, ident, extra))
    assert len(dt) == dt_len

    img = bytearray(top - start)

    def put(phys, data):
        o = phys - start
        assert 0 <= o and o + len(data) <= len(img), f"put({phys:#x}, {len(data):#x}) out of image bounds"
        img[o:o + len(data)] = data

    for _, va, vs, fo, fs in segs:
        put(v2p(va), m[fo:fo + min(fs, vs)])  # tail up to vs stays zero (bss)
    put(dt_phys, dt)
    display = 0 if "-v" in cmdline.split() else 1
    video = (static_fb[0], display, *static_fb[1:]) if static_fb else (0,) * 6
    put(ba_phys, boot_args(top, dt_phys, len(dt), cmdline, video))
    klog = v2p(syms["_msm_log"]) if "_msm_log" in syms else 0
    tramp = assemble(trampoline(ba_phys, v2p(entry), display, live_fb and not static_fb, stop,
                                klog=klog, static_fb=static_fb), tr_phys)
    assert len(tramp) <= PAGE, f"trampoline overflows a page ({len(tramp):#x})"
    put(tr_phys, tramp)
    put(rd_phys, rd)

    info = dict(start=start, entry=v2p(entry), dt=dt_phys, boot_args=ba_phys, tramp=tr_phys, top=top,
                kend=kend, ram_end=PHYS + KMEM)
    if rd:
        info["ramdisk"] = rd_phys
    if "_msm_log" in syms:
        info["log"] = v2p(syms["_msm_log"])
    return bytes(img), info, segs


def boot_image(img, info, out, zimg=None, wdt=0, build_id=None):
    comp = zlib.compress(img, 9)
    # The compressed copy goes as high as it fits: the inflated image grows up from PHYS
    # towards it. Below the top 4 MB (aboot's splash, or our fallback buffer).
    limit = PHYS + KMEM
    if zimg is None:
        zimg = (limit - len(comp)) & ~(PAGE - 1)
    assert zimg % PAGE == 0 and zimg + len(comp) <= limit, \
        f"compressed image {zimg:#x}+{len(comp):#x} runs past {limit:#x}"
    tt = (zimg - 0x4000) & ~0x3FFF          # 16 KB section table for the cached inflate
    assert info["top"] <= tt, (f"image top {info['top']:#x} overlaps the page table / compressed image at "
                               f"{tt:#x}: kernel + DeviceTree + ramdisk must stay below it")
    info["zimg"], info["tt"] = zimg, tt
    build_id = int(time.time()) if build_id is None else build_id
    words = struct.unpack_from("<I", img, 0) + struct.unpack_from("<I", img, len(img) - 4) + (len(img),)
    stub = inflate_stub(info["tramp"], info["start"], zimg, build_id, wdt, tt if CACHED_INFLATE else 0, words)
    hdr = struct.pack("<8s10I16s512s32s1024s", b"ANDROID!",
                      len(stub), STUB_PA, len(comp), zimg, 0, SECOND_PA, TAGS_PA, BOOT_PAGE, 0, 0,
                      b"XNU3248-D2CAN", b"", bytes(32), bytes(1024)).ljust(BOOT_PAGE, b"\0")
    body = hdr + stub.ljust(align(len(stub), BOOT_PAGE), b"\0") + comp.ljust(align(len(comp), BOOT_PAGE), b"\0")
    assert len(body) <= BOOT_PARTITION, f"image {len(body)} bytes exceeds the {BOOT_PARTITION}-byte BOOT partition"
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "wb") as f:
        f.write(body)
    print(f"Wrote {out} ({len(body)} bytes, stub {len(stub)} bytes, image {len(img):#x} -> {len(comp)} compressed)")


def selftest():
    root = dt_builtin()
    b = dt_emit(root)
    assert dt_emit(dt_parse(b)) == b, "DeviceTree parse/emit round trip"
    f = dt_parse(dt_emit(dt_fixup(dt_parse(b), 1234, (0x80900000, 0x1000))))
    ch = f.child("chosen")
    assert len(ch.get("random-seed")) == 64 and ch.get("rtc-epoch") == u32s(1234)
    assert ch.child("memory-map").get("RAMDisk") == u32s(0x80900000, 0x1000)
    assert f.child("cpus").child("cpu0").get("timebase-frequency") == u32s(6_750_000)
    assert f.child("arm-io").get("compatible") == b"msm8960-io\0arm-io\0"
    assert len(ch.get("nvram-proxy-data")) == NVRAM_SIZE and ch.get("board-id") == u32s(8)
    assert f.child("options").get("platform-uuid") == IDENTITY["platform_uuid"]
    assert f.child("product") and f.child("defaults") and f.get("serial-number") == b"D2CANXNU3248\0"
    nv = ch.get("nvram-proxy-data")
    assert nv[:1] == b"\x70" and b"platform-uuid=S3IOS935MSM8960!\0" in nv
    assert len(boot_args(0, PHYS, 0, "-v", (0,) * 6)) == 0x138


def parse_fb(s):
    try:
        pa, w, h, stride, bpp = (int(x, 0) for x in s.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("PA,WIDTH,HEIGHT,STRIDE,BPP")
    if bpp not in (16, 32):
        raise argparse.ArgumentTypeError("the console draws 16 or 32 bpp")
    return (pa, stride, w, h, bpp)  # Boot_Video order after v_display: rowBytes, width, height, depth


def parse_prop(s):
    try:
        path, rest = s.split(":", 1)
        key, val = rest.split("=", 1)
        kind, data = val.split(":", 1)
        if not path.startswith("/") or not key or len(key) >= 32:
            raise ValueError
        if kind == "u32":
            v = u32s(*(int(x, 0) for x in data.split(",")))
        elif kind == "str":
            v = cstr(data)
        elif kind == "hex":
            v = bytes.fromhex(data)
        else:
            raise ValueError
    except ValueError:
        raise argparse.ArgumentTypeError("PATH:KEY=u32:N[,N..] | PATH:KEY=str:TEXT | PATH:KEY=hex:BYTES")
    return (path, key, v)


FSR_STATUS = {0x01: "alignment fault", 0x02: "debug event", 0x03: "access flag fault (section)",
              0x04: "instruction cache maintenance fault", 0x05: "translation fault (section)",
              0x06: "access flag fault (page)", 0x07: "translation fault (page)",
              0x08: "synchronous external abort", 0x09: "domain fault (section)", 0x0B: "domain fault (page)",
              0x0C: "external abort on first-level table walk", 0x0D: "permission fault (section)",
              0x0E: "external abort on second-level table walk", 0x0F: "permission fault (page)",
              0x16: "asynchronous external abort", 0x18: "asynchronous parity error",
              0x19: "synchronous parity error", 0x1C: "parity error on first-level walk",
              0x1E: "parity error on second-level walk"}
MODES = {0x10: "usr", 0x11: "fiq", 0x12: "irq", 0x13: "svc", 0x16: "mon", 0x17: "abt", 0x1A: "hyp",
         0x1B: "und", 0x1F: "sys"}


def fsr_text(fsr, data=False):
    fs = (fsr & 0xF) | (fsr >> 6 & 0x10)
    t = FSR_STATUS.get(fs, f"status {fs:#x}")
    if data:
        t += ", write" if fsr >> 11 & 1 else ", read"
    return t


def decode_exc(r, pr):
    """The loader's exception catcher record (see evec())."""
    f = {n: r(R_EXC + 4 + 4 * i) for i, n in enumerate(EXC_FIELDS)}
    vec, lr, spsr = f["vector"], f["lr"], f["spsr"]
    thumb = spsr >> 5 & 1
    pc = {1: lr - (2 if thumb else 4), 3: lr - 4, 4: lr - 8}.get(vec, lr)
    mmu = f["SCTLR"] & 1
    where = "" if mmu or not (PHYS <= pc < PHYS + MEMSIZE) else \
        f" = kernel VA {pc - PHYS + VIRT:#010x} (MMU was off: PA - {PHYS:#x} + {VIRT:#x})"
    pr(f"  *** EXCEPTION caught by the loader's vectors: {VECTORS[vec & 7]} (vector {vec})")
    pr(f"    faulting instruction at {pc & 0xFFFFFFFF:#010x}{where} ({'Thumb' if thumb else 'ARM'})")
    pr(f"    interrupted mode {MODES.get(spsr & 0x1F, hex(spsr & 0x1F))}  SPSR {spsr:#010x}"
       f"  (I={spsr >> 7 & 1} F={spsr >> 6 & 1} A={spsr >> 8 & 1})  CPSR {f['cpsr']:#010x}")
    if vec == 4:
        pr(f"    DFSR {f['DFSR']:#010x} ({fsr_text(f['DFSR'], True)})  DFAR {f['DFAR']:#010x}")
    elif vec == 3:
        pr(f"    IFSR {f['IFSR']:#010x} ({fsr_text(f['IFSR'])})  IFAR {f['IFAR']:#010x}")
    else:
        pr(f"    DFSR {f['DFSR']:#010x}  DFAR {f['DFAR']:#010x}  IFSR {f['IFSR']:#010x}  IFAR {f['IFAR']:#010x}")
    sc = f["SCTLR"]
    pr(f"    SCTLR {sc:#010x} (M={sc & 1} A={sc >> 1 & 1} C={sc >> 2 & 1} I={sc >> 12 & 1} V={sc >> 13 & 1}"
       f" TE={sc >> 30 & 1})  TTBR0 {f['TTBR0']:#010x}")
    regs = [f"r{i:<2} {f[f'r{i}']:#010x}" for i in range(13)]
    for i in range(0, 13, 4):
        pr("    " + "  ".join(regs[i:i + 4]))
    pr(f"    sp {f['sp (interrupted mode)']:#010x}  lr {f['lr (interrupted mode)']:#010x}  (interrupted mode)")
    pr("    Look the address up with: atos -arch armv7 -o <kernel> " + f"{(pc - PHYS + VIRT if where else pc) & 0xFFFFFFFF:#x}"
       + "  (or llvm-objdump -d --start-address)")


def decode_panel(w, pr):
    """Header +0x40..+0x7F, written by d2can_boot/panel during this boot's stub."""
    v = {n: w(TLM_PANEL + 4 * i) for i, n in enumerate(PANEL_FIELDS)}
    if v["magic"] != PANEL_MAGIC:
        pr("  panel bring-up: not run this boot (--no-panel, no fallback buffer, or the stub stopped before it)")
        return

    def rc(x):
        return "ok" if x == 0 else f"error -{x & 0xFFFFFF}" if x >> 24 == 0xEE else f"{x:#x}"

    ps, ds = v["power step"], v["DSI step"]
    pr(f"  panel bring-up: power step {ps} ({PWR_STEPS.get(ps, '?')}) {rc(v['power rc'])};"
       f" DSI step {ds} ({DSI_STEPS.get(ds, '?')}) {rc(v['DSI rc'])}")
    for k in ("init cmds", "late cmds"):
        pr(f"    {k}: {v[k] & 0xFFFF} sent, {v[k] >> 16} timed out")
    pid = v["panel ID"]
    pr(f"    panel ID {pid & 0xFF:02x} {pid >> 8 & 0xFF:02x} {pid >> 16 & 0xFF:02x}"
       f"  L8 ctrl {v['L8 ctrl']:#x} (0xcd: on, 3.1 V)  board rev {v['board rev']:#x}")
    pr(f"    DSI PLL {v['DSI PLL']:#x}  DSI_CTRL {v['DSI_CTRL']:#x} (want 0x1f3)  MDP video EN {v['MDP video EN']:#x}"
       f"  ACK_ERR {v['DSI ACK_ERR']:#x}  status {v['DSI status']:#x}")
    pr(f"    took {v['ticks']} ticks ({v['ticks'] / 32.765:.0f} ms)"
       + ("  -> panel on, scanning out the stub's buffer" if ds == 9 and v["DSI rc"] == 0 else ""))


def decode_clock(w, pr):
    """Header +0x20..+0x3C: when this boot got where it did, in seconds since the watchdog started."""
    n, e, k, l = (w(o) for o in (H_NSUB, H_CYC_ENTRY, H_CYC_KERN, H_CYC_LAST))
    g_wdt, g_pmu, g_ent, wdt = (w(o) for o in (H_GPT_WDT, H_GPT_PMU, H_GPT_ENTRY, H_WDT_S))
    if not (g_pmu and g_ent and e):
        pr("  clock: no data (image without it, or XNU was not entered)")
        return
    secs = ((g_ent - g_pmu) & 0xFFFFFFFF) / GPT_HZ
    if secs <= 0:
        pr(f"  clock: GPT did not advance ({g_pmu:#x} -> {g_ent:#x}): the sleep-clock timer is not counting")
        return
    mhz = e * 64 / secs / 1e6
    t_ent = ((g_ent - g_wdt) & 0xFFFFFFFF) / GPT_HZ
    pr(f"  clock: CPU {mhz:.0f} MHz (cycle counter against the 32 kHz timer)"
       + (f"; watchdog {wdt} s" if wdt else "; no watchdog"))
    pr(f"    XNU entered {t_ent:.2f} s after the stub started")
    if not k:
        pr("    XNU never attached to the block")
        return
    t_k = t_ent + ((k - e) & 0xFFFFFFFF) * 64 / (mhz * 1e6)
    pr(f"    attach at {t_k:.3f} s")
    if l:
        t_l = t_ent + ((l - e) & 0xFFFFFFFF) * 64 / (mhz * 1e6)
        left = f", {wdt - t_l:.2f} s before the watchdog bite" if wdt else ""
        pr(f"    last sub-checkpoint ({n} written) at {t_l:.3f} s{left}")
        if wdt and wdt - t_l < 1.0:
            pr("    -> progress stopped at the bite: the watchdog cut off a slow boot, not a hang")
        elif wdt:
            pr("    -> progress stopped well before the bite: a real stop")


def decode_tlm(data, base=TLM_PA, out=sys.stdout):
    """Print a telemetry dump (bytes starting at the block, as dd from /dev/mem gives them)."""
    def w(off):
        return struct.unpack_from("<I", data, off)[0] if off + 4 <= len(data) else None

    def pr(*a):
        print(*a, file=out)

    if len(data) < TLM_PREV + 0x100:
        pr(f"dump too short ({len(data)} bytes): need at least {TLM_PREV + 0x100:#x}")
        return 1
    if w(0) != TLM_MAGIC:
        pr(f"no telemetry at {base:#x} (magic {w(0):#010x}, want {TLM_MAGIC:#010x}):"
           " the stub never ran, or this is not the block")
        return 1
    pr(f"telemetry v{w(4)} at {base:#x}: boot #{w(8)}, image built "
       f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(w(12)))}")
    decode_panel(w, pr)
    for title, rec, ring in (("current boot", TLM_REC, TLM_RING), ("previous boot", TLM_PREV, TLM_PREV_RING)):
        r = lambda o: w(rec + o)
        if title == "previous boot" and w(8) <= 1:
            continue
        pr(f"\n== {title} ==")
        st, mask = r(R_STAGE), r(R_STAGES)
        reached = [f"{n} {STAGES.get(n, '?')}" for n in range(1, 16) if mask & (1 << n)]
        pr(f"  loader stage: {st} ({STAGES.get(st, '?')}); reached: {', '.join(reached) or 'none'}")
        cfg, size, addr, stride = (r(R_DMAP + 4 * i) for i in range(4))
        pr(f"  DMA_P at handoff: config {cfg:#010x} size {size:#010x} ({size & 0xFFFF}x{size >> 16})"
           f" buffer {addr:#010x} stride {stride:#x}")
        if addr >> 28 != 8 or not addr:
            pr("    buffer is not in 0x8xxxxxxx: no bands could be drawn from it")
        elif size & 0xFFFF:
            bpp = stride / (size & 0xFFFF)
            pr(f"    {bpp:g} bytes per pixel" + (" (packed RGB888: XNU's console draws 24 bpp)" if bpp == 3 else ""))
        vid, lcdc = r(R_MDP_VIDEO), r(R_MDP_LCDC)
        if mask & 2 and (vid or lcdc or r(R_STAGE) > 1):
            mode = "video (DSI)" if vid & 1 else "video (LCDC)" if lcdc & 1 else "command: DMA_P kicked after drawing"
            pr(f"  MDP DSI_VIDEO_EN {vid:#x}  LCDC_EN {lcdc:#x}  -> panel mode {mode}")
        pr(f"  DMA_P +8 after the stub: {r(R_DMAP8_STUB):#010x}"
           + ("  (the stub repointed DMA_P at its fallback buffer)" if r(R_DMAP8_STUB) != addr else ""))
        sctlr = r(R_SCTLR)
        pr(f"  SCTLR {sctlr:#010x} (M={sctlr & 1} C={sctlr >> 2 & 1} I={sctlr >> 12 & 1})  CPSR {r(R_CPSR):#010x}"
           f"  r0 {r(R_R0):#x} r1 {r(R_R1):#x} r2 {r(R_R2):#x}")
        pr(f"  WDT0_EN {r(R_WDT_EN):#x}  WDT0_STS {r(R_WDT_STS):#x}"
           + ("  (aboot left the watchdog running)" if r(R_WDT_EN) & 1 else ""))
        zw = r(R_ZIMG_WORD)
        pr(f"  first word of the zlib image: {zw:#010x}" + ("" if zw & 0xFF == 0x78 else
           "  (not a zlib header: aboot did not load the ramdisk at the header's address)"))
        if r(R_SCTLR_INF):
            si = r(R_SCTLR_INF)
            pr(f"  SCTLR while inflating {si:#010x} (M={si & 1} C={si >> 2 & 1} I={si >> 12 & 1} A={si >> 1 & 1})")
        t0, t1 = r(R_T_INF0), r(R_T_INF1)
        if mask & (1 << 3) and (t0 or t1):
            cyc = ((t1 - t0) & 0xFFFFFFFF) * 64
            pr(f"  inflate_boot took {cyc:,} CPU cycles (~{cyc / 1.5e9:.2f} s at 1.5 GHz, ~{cyc / 384e6:.2f} s at 384 MHz)")
        elif mask & (1 << 2) and not mask & (1 << 3) and t0:
            pr("  inflate_boot started (cycle counter running) but never came back")
        if mask & (1 << 3):
            kw, kl, ef, el = r(R_KERN_WORD), r(R_KERN_LAST), r(R_EXP_FIRST), r(R_EXP_LAST)
            if ef or el:
                ok = kw == ef and kl == el
                pr(f"  inflated image: first {kw:#010x} (want {ef:#010x}), last {kl:#010x} (want {el:#010x})"
                   + ("  OK" if ok else "  MISMATCH: inflate_boot wrote wrong or incomplete data"))
            else:
                pr(f"  first word after inflating: {kw:#010x}" + ("" if kw == 0xFEEDFACE else "  (want 0xfeedface)"))
        if mask & (1 << 4):
            src = {0: "none", 1: "live DMA_P", 2: "fallback", 3: "--fb"}.get(r(R_FB_SRC), "?")
            pr(f"  boot_args {r(R_BOOT_ARGS):#x}  entry {r(R_ENTRY):#x}  XNU log {r(R_KLOG):#x}"
               f"  framebuffer {r(R_FB_PA):#x} ({src})")
        tt, tk = r(R_TEST_TRAMP), r(R_TEST_KERN)
        word = {0: "not run", TEST_MAGIC: "FAILED (no answer: VBAR not honoured or the catcher cannot run)",
                PASS_MAGIC: "passed"}
        if mask & (1 << 4) or tt:
            pr(f"  exception catcher self-test, MMU off (trampoline): {word.get(tt, hex(tt))}")
        if r(R_K_MAGIC) == K_MAGIC:
            pr(f"  exception catcher self-test, MMU on (arm_init): {word.get(tk, hex(tk))}")
            sub = r(R_K_SUB)
            pr(f"  XNU sub-checkpoint: {sub:#x} ({K_SUBS.get(sub, 'none' if not sub else '?')})")
        if title == "current boot":
            decode_clock(w, pr)
        if r(R_EXC) == EXC_MAGIC:
            decode_exc(r, pr)
        if r(R_K_MAGIC) == K_MAGIC:
            ks, km = r(R_K_STAGE), r(R_K_MASK)
            order = [1, 2, 3, 4, 5, 6, 7, 16, 8, 9, 10, 11, 12, 13, 14, 15]
            done = [n for n in order if km & (1 << n)]
            pr(f"  XNU checkpoints: last {r(R_K_EARLY)} ({K_MARKS.get(r(R_K_EARLY), '?')}); reached: "
               + (", ".join(f"{n} {K_MARKS[n]}" for n in done) or "none"))
            nxt = next((n for n in order if not km & (1 << n)), None)
            if done and nxt:
                pr(f"    -> stopped after '{K_MARKS[done[-1]]}', before '{K_MARKS[nxt]}'"
                   + ("  (8 and 9 are never recorded: nothing maps the block between the table switch and the board code)"
                      if nxt in (8, 9) else ""))
            pr(f"  XNU board code: stage {ks} ({K_STAGES.get(ks, 'not reached')}), {r(R_K_TICKS)} timer ticks,"
               f" {r(R_K_POS)} log bytes")
            n = r(R_K_POS)
            if ring + TLM_RING_SIZE <= len(data) and n:
                buf = data[ring:ring + TLM_RING_SIZE]
                if n <= TLM_RING_SIZE:
                    text = buf[:n]
                else:
                    k = n % TLM_RING_SIZE
                    text = buf[k:] + buf[:k]
                pr("  --- XNU console log ---")
                pr(text.decode("utf-8", "replace").rstrip())
            elif n:
                pr(f"  (log not in the dump: dump {ring + TLM_RING_SIZE:#x} bytes or more)")
        elif mask & (1 << 6):
            pr("  XNU never attached to the telemetry block (it stopped before its board code ran)")
    return 0


def main():
    global MEMSIZE, KMEM, FB_FALLBACK_PA, TLM_PA, KICK, CACHED_INFLATE, PANEL
    if len(sys.argv) >= 3 and sys.argv[1] == "--decode":
        sys.exit(decode_tlm(open(sys.argv[2], "rb").read()))
    selftest()
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--kernel", default=KERNEL, help="XNU Mach-O (default: this tree's DEVELOPMENT build)")
    ap.add_argument("--dt", default=DTREE if os.path.exists(DTREE) else "builtin",
                    help="IPSW DeviceTree to start from, or 'builtin' (default: fw/DeviceTree.n94ap.bin if present)")
    ap.add_argument("--args", default="-v serial=3",
                    help="boot-args; serial=3 sends console output through kprintf (screen + RAM log, once)")
    ap.add_argument("--ramdisk", help="raw HFS+ image to boot as root (adds rd=md0)")
    ap.add_argument("--normal-boot", action="store_true", help="with --ramdisk: rootdev=md0 instead of rd=md0")
    ap.add_argument("--memsize", type=lambda s: int(s, 0), default=MEMSIZE,
                    help=f"RAM window from {PHYS:#x}, a multiple of 1 MB (default {MEMSIZE:#x}); "
                         "XNU gets it less the 4 MB fallback framebuffer")
    ap.add_argument("--tlm", type=lambda s: int(s, 0), default=TLM_PA,
                    help=f"telemetry block address, outside the RAM window; 0 = off (default {TLM_PA:#x})")
    ap.add_argument("--no-fb-fallback", action="store_true",
                    help="do not repoint DMA_P at a buffer of ours when aboot's is unusable")
    ap.add_argument("--kick", action="store_true",
                    help="write MDP DMA_P_START after drawing on a command-mode panel (adds -mdp-kick)")
    ap.add_argument("--no-kick", action="store_true", help=argparse.SUPPRESS)   # the default now
    ap.add_argument("--no-panel", action="store_true",
                    help="leave the panel as aboot left it (off) instead of powering it and starting DSI video")
    ap.add_argument("--uncached-inflate", action="store_true",
                    help="inflate with the MMU and caches off, as aboot leaves them (slow)")
    ap.add_argument("--wdt", type=int, default=0, metavar="SECONDS",
                    help="arm the KPSS watchdog in the stub (1..31 s): a hang before XNU's timer tick "
                         "pets it ends in a warm reset, so telemetry can be read (default: off)")
    ap.add_argument("--zimg", type=lambda s: int(s, 0), help="load address of the compressed image "
                    "(default: top of the RAM window)")
    ap.add_argument("--decode", metavar="DUMP", help="decode a telemetry dump and exit (first argument)")
    ap.add_argument("--fb", type=parse_fb, metavar="PA,W,H,STRIDE,BPP",
                    help="fixed framebuffer instead of reading the live DMA_P registers")
    ap.add_argument("--no-fb", action="store_true", help="no framebuffer console (RAM log only)")
    ap.add_argument("--model", help="root model (e.g. iPod5,1); default: the DeviceTree's")
    ap.add_argument("--compatible", help="root compatible entries, space separated (e.g. 'N78AP iPod5,1 AppleARM')")
    ap.add_argument("--board-id", type=lambda s: int(s, 0), default=IDENTITY["board_id"])
    ap.add_argument("--chip-id", type=lambda s: int(s, 0), default=IDENTITY["chip_id"])
    ap.add_argument("--prop", action="append", default=[], type=parse_prop, metavar="PATH:KEY=VALUE",
                    help="set a DeviceTree property, e.g. /product:artwork-device-subtype=u32:1136 "
                         "(VALUE: u32:N[,N..] | str:TEXT | hex:BYTES)")
    ap.add_argument("--epoch", type=int, help="calendar seconds at boot for /chosen/rtc-epoch (default: now)")
    ap.add_argument("--stop", action="store_true", help="stop in the trampoline (tests the plumbing)")
    ap.add_argument("-o", default=OUT)
    a = ap.parse_args()
    if a.memsize % 0x100000:
        ap.error("--memsize must be a multiple of 1 MB (locore.s maps 1 MB sections)")
    MEMSIZE = a.memsize
    if not 0 <= a.wdt <= 31:
        ap.error("--wdt: 0..31 seconds (WDT0 bite time is 20 bits of 32768 Hz)")
    live = not a.no_fb and not a.fb
    FB_FALLBACK_PA = PHYS + MEMSIZE - FB_RESERVE if live and not a.no_fb_fallback else 0
    # aboot's splash buffer sits in the top 4 MB (0x88300000 on d2can): keep it out of XNU's RAM
    # and from under the compressed image whenever the live framebuffer is used.
    KMEM = MEMSIZE - (FB_RESERVE if live else 0)
    KICK = a.kick and not a.no_kick
    CACHED_INFLATE = not a.uncached_inflate
    PANEL = not a.no_panel
    TLM_PA = a.tlm
    if TLM_PA and (TLM_PA % PAGE or (TLM_PA + TLM_SPAN) >> 20 != TLM_PA >> 20 or
                   not (TLM_PA >= PHYS + MEMSIZE or TLM_PA + TLM_SPAN + PAGE <= STUB_PA - 0x8000)):
        ap.error(f"--tlm {TLM_PA:#x}: needs a page-aligned {TLM_SPAN + PAGE:#x}-byte block (log + exception "
                 f"catcher) inside one 1 MB section, outside "
                 f"{PHYS:#x}..{PHYS + MEMSIZE:#x} and the boot image")
    if not os.path.exists(a.kernel):
        sys.exit(f"{a.kernel}: not found; build the kernel first")
    args = a.args + ((" rootdev=md0" if a.normal_boot else " rd=md0") if a.ramdisk else "")
    if TLM_PA:
        args += f" tlm={TLM_PA:#x}"
    if KICK:
        args += " -mdp-kick"
    ident = dict(IDENTITY, board_id=a.board_id, chip_id=a.chip_id)
    extra = list(a.prop)
    if a.model:
        extra.insert(0, ("/", "model", cstr(a.model)))
    if a.compatible:
        extra.insert(0, ("/", "compatible", b"".join(cstr(c) for c in a.compatible.split())))
    img, info, segs = build(a.kernel, None if a.dt == "builtin" else a.dt, args, a.ramdisk, a.stop,
                            live_fb=not a.no_fb, static_fb=None if a.no_fb else a.fb, epoch=a.epoch,
                            ident=ident, extra=extra)
    for name, va, vs, _, _ in segs:
        print(f"  {name:<16} VA {va:#010x}..{va + vs:#010x}  PA {v2p(va):#010x}")
    boot_image(img, info, a.o, zimg=a.zimg, wdt=a.wdt)
    print(" ".join(f"{k}={v:#x}" for k, v in info.items()), f"size={len(img):#x}", f"args={args!r}")


if __name__ == "__main__":
    main()
