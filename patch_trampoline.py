from pathlib import Path
import shutil
import sys


def patch_trampoline(path: Path) -> None:
  src = path.read_text(encoding="utf-8")
  original = src

  old_boot_args = """    ldr     r1, =0x80000000
    str     r1, [r0, #4]
    ldr     r1, =0x80200000
    str     r1, [r0, #8]
    ldr     r1, =0x7FE00000
    str     r1, [r0, #12]
    ldr     r1, =0x80888000
    str     r1, [r0, #16]"""

  new_boot_args = """    ldr     r1, =0x80200000
    str     r1, [r0, #4]          /* PhysicalBase */
    str     r1, [r0, #8]          /* memBase */
    ldr     r1, =0x7FE00000
    str     r1, [r0, #12]
    ldr     r1, =0x80A88000       /* topOfKernelData adjusted for +0x200000 shift */
    str     r1, [r0, #16]"""

  if old_boot_args in src:
    src = src.replace(old_boot_args, new_boot_args, 1)

  old_dtb_ptr = """    ldr     r1, =0x80002000
    str     r1, [r0, #48]"""
  new_dtb_ptr = """    ldr     r1, =0x80002000       /* PA 0x80202000 maps to VA 0x80002000 */
    str     r1, [r0, #48]"""
  if old_dtb_ptr in src:
    src = src.replace(old_dtb_ptr, new_dtb_ptr, 1)

  old_mmu_enable = """    ldr     r0, =0x00C51879
    mcr     p15, 0, r0, c1, c0, 0
    dsb
    isb"""

  new_mmu_enable = """    /* Clean 16KB L1 page table at 0x801FC000 and invalidate I-cache + BPI */
    ldr     r0, =0x801FC000
    add     r1, r0, #0x4000
16:
    mcr     p15, 0, r0, c7, c10, 1
    add     r0, r0, #32
    cmp     r0, r1
    blo     16b
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0
    mcr     p15, 0, r0, c7, c5, 6
    dsb
    isb

    ldr     r0, =0x00C51879
    mcr     p15, 0, r0, c1, c0, 0
    dsb
    isb"""

  if old_mmu_enable in src:
    src = src.replace(old_mmu_enable, new_mmu_enable, 1)

  old_jump = """    ldr     r4, =(0x80004000 + KERNEL_ENTRY_OFF)
    bx      r4"""
  new_jump = """    ldr     r4, =(0x80004000 + KERNEL_ENTRY_OFF + 1)
    bx      r4"""
  if old_jump in src:
    src = src.replace(old_jump, new_jump, 1)

  if src == original:
    raise RuntimeError("No matching blocks found; file was not modified.")

  backup = path.with_suffix(path.suffix + ".bak")
  shutil.copy2(path, backup)
  path.write_text(src, encoding="utf-8")
  print(f"Patched {path} (backup saved to {backup})")


if __name__ == "__main__":
  target = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("trampoline.S")
  if not target.exists():
    print(f"File not found: {target}", file=sys.stderr)
    sys.exit(1)
  patch_trampoline(target)
