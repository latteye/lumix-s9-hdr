#!/usr/bin/env python3
"""
Build & package DC-S9 FW 0210 SD-card autostart pack (wlxz-v/latent-venus State 8):
  - sd_root/S9HDR.DAT : Freestanding AArch64 Cortex-A53 resident payload @ 0x11E5B6000
  - sd_root/S9AUTO.BIN: S9C1 <= 2016 B PIC loader with 6 FW 0210 anchors + FNV-1a32 guard
  - sd_root/S9HDR.CFG : Safe default configuration (MODE=MENU; HDR_MODE=OFF)
  - sd_root/build_manifest.json : SHA-256, FNV-1a32, sizes, and memory bounds
"""

import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import zipfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
BUILD_DIR = REPO_ROOT / "build" / "venus"
SD_ROOT = REPO_ROOT / "sd_root"

# Camera-verified DC-S9 FW 0210 constants (from wlxz-v/latent-venus)
FW_VERSION = 0x00000210
S9C1_MAGIC = 0x31433953  # 'S9C1' LE
MAX_S9C1_BODY = 0x7E0    # 2016 bytes (total file <= 0x800)

PLUGIN_RAM_BASE = 0x11E5B6000
PLUGIN_DAT_MAX  = 0x00048000  # 288 KiB max .DAT image
PLUGIN_RAM_END  = 0x11E676000 # 768 KiB verified safe DRAM window

IMU_HOOK_ADDR   = 0x11CAABE30
IMU_ORIG_QWORD  = 0xB0000014A9BB53F3
TICK_ENTRY_ADDR = PLUGIN_RAM_BASE + 4  # b s9_venus_entry_tick

CARD_INIT_ADDR  = 0x11CB2ABE0
FILE_OPEN_ADDR  = 0x11CB23F70
FILE_READ_ADDR  = 0x11CB23BF0
FILE_CLOSE_ADDR = 0x11CB23F30

FW0210_ANCHORS = [
    (0x11C873F00, 0xD10883FF),
    (0x11C873F20, 0x52800A00),
    (0x11C9E6D90, 0x97FCC734),
    (0x11CB246C0, 0x97FFFE2C),
    (0x11CB246D8, 0x97FFFD46),
    (0x11CB246E4, 0x97FFFE13),
]


def fnv1a32(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h ^= b
        h = (h * 0x01000193) & 0xFFFFFFFF
    return h


def encode_aarch64_b(src_addr: int, dst_addr: int) -> int:
    delta = dst_addr - src_addr
    assert (delta & 3) == 0, "unaligned branch target"
    imm26 = (delta >> 2)
    assert -(1 << 25) <= imm26 < (1 << 25), f"branch out of +-128 MiB range: {delta:#x}"
    return 0x14000000 | (imm26 & 0x03FFFFFF)


def find_zig() -> str:
    z = shutil.which("zig")
    if z:
        return z
    winget_root = Path(os.environ.get("LOCALAPPDATA", "")) / "Microsoft" / "WinGet" / "Packages"
    if winget_root.exists():
        for p in winget_root.rglob("zig.exe"):
            return str(p)
    raise FileNotFoundError("zig.exe not found on PATH or WinGet packages")


def mov_imm64(reg: str, val: int) -> str:
    lines = []
    first = True
    for shift in (0, 16, 32, 48):
        chunk = (val >> shift) & 0xFFFF
        if chunk != 0 or (first and val == 0):
            if first:
                lines.append(f"movz {reg}, #0x{chunk:04x}, lsl #{shift}")
                first = False
            else:
                lines.append(f"movk {reg}, #0x{chunk:04x}, lsl #{shift}")
    return "\n    ".join(lines)


def mov_imm32(reg: str, val: int) -> str:
    lo = val & 0xFFFF
    hi = (val >> 16) & 0xFFFF
    if hi == 0:
        return f"movz {reg}, #0x{lo:04x}"
    if lo == 0:
        return f"movz {reg}, #0x{hi:04x}, lsl #16"
    return f"movz {reg}, #0x{lo:04x}\n    movk {reg}, #0x{hi:04x}, lsl #16"


def compile_s9hdr_dat(zig: str) -> tuple[bytes, dict]:
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    SD_ROOT.mkdir(parents=True, exist_ok=True)

    sources = [
        REPO_ROOT / "platform" / "venus" / "s9_venus_entry.S",
        REPO_ROOT / "platform" / "venus" / "s9_freestanding_rt.c",
        REPO_ROOT / "platform" / "venus" / "s9_venus_io.c",
        REPO_ROOT / "platform" / "venus" / "s9_hdr_menu.c",
        REPO_ROOT / "platform" / "venus" / "s9_crazy_lut.c",
        REPO_ROOT / "platform" / "venus" / "s9_venus_main.c",
        REPO_ROOT / "src" / "io_stdio.c",
        REPO_ROOT / "src" / "rw2_parser.c",
        REPO_ROOT / "src" / "rw2_v8.c",
        REPO_ROOT / "src" / "align.c",
        REPO_ROOT / "src" / "hdr_fuse.c",
        REPO_ROOT / "src" / "jpeg_hdr.c",
        REPO_ROOT / "src" / "s9_lut.c",
    ]
    ld_script = REPO_ROOT / "platform" / "venus" / "s9hdr_dat.ld"
    elf_path = BUILD_DIR / "s9hdr.elf"
    map_path = BUILD_DIR / "s9hdr.map"
    dat_path = SD_ROOT / "S9HDR.DAT"

    common_flags = [
        "-target", "aarch64-freestanding-none",
        "-mcpu=cortex_a53",
        "-O2",
        "-ffreestanding",
        "-fno-builtin",
        "-fno-stack-protector",
        "-fno-asynchronous-unwind-tables",
        "-fno-unwind-tables",
        "-ffunction-sections",
        "-fdata-sections",
        "-Wall", "-Wextra", "-Werror",
        "-Wframe-larger-than=1024",
        "-DS9_FREESTANDING",
        "-DS9_TARGET_VENUS_AARCH64",
        f"-I{REPO_ROOT / 'include'}",
        f"-I{REPO_ROOT / 'platform' / 'venus'}",
        f"-I{REPO_ROOT / 'platform' / 'venus' / 'freestanding_inc'}",
    ]

    cold_size_sources = {
        "s9_venus_main.c",
        "s9_hdr_menu.c",
        "s9_crazy_lut.c",
        "s9_venus_io.c",
        "s9_lut.c",
        "rw2_parser.c",
        "io_stdio.c",
    }

    objs = []
    for src in sources:
        obj = BUILD_DIR / (src.stem + ".o")
        opt_flag = "-Os" if src.name in cold_size_sources else "-O2"
        cmd = [zig, "cc", opt_flag] + [f for f in common_flags if f != "-O2"]
        if src.suffix == ".c":
            cmd += ["-std=c11"]
        cmd += ["-c", str(src), "-o", str(obj)]
        subprocess.run(cmd, check=True)
        objs.append(str(obj))

    link_cmd = [
        zig, "ld.lld",
        "--gc-sections",
        "-T", str(ld_script),
        "-Map", str(map_path),
    ] + objs + ["-o", str(elf_path)]
    subprocess.run(link_cmd, check=True)

    objcopy_cmd = [zig, "objcopy", "-O", "binary", str(elf_path), str(dat_path)]
    subprocess.run(objcopy_cmd, check=True)

    dat_bytes = dat_path.read_bytes()
    if len(dat_bytes) % 64 != 0:
        dat_bytes += b"\x00" * (64 - (len(dat_bytes) % 64))
        dat_path.write_bytes(dat_bytes)
    if len(dat_bytes) == 0 or len(dat_bytes) > PLUGIN_DAT_MAX:
        raise RuntimeError(f"S9HDR.DAT size out of range: {len(dat_bytes)} bytes")

    magic = struct.unpack_from("<I", dat_bytes, 12)[0]
    if magic != 0x52444853:
        raise RuntimeError(f"Unexpected entry magic at +0x0C: {magic:#010x}")

    # Parse linker symbols directly from s9hdr.map
    syms = {}
    for line in map_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        parts = line.split()
        if len(parts) >= 5:
            sym = parts[-1]
            if sym in (
                "s9_venus_entry_init",
                "s9_venus_entry_tick",
                "s9_venus_entry_job",
                "s9_venus_entry_key_hook",
                "s9_venus_entry_ui_job",
                "s9_venus_entry_warm",
            ):
                syms[sym] = int(parts[0], 16)
            elif parts[4] in ("__dat_file_end", "__bss_start", "__bss_end"):
                syms[parts[4]] = int(parts[0], 16)
            elif len(parts) >= 6 and parts[5] in ("__dat_file_end", "__bss_start", "__bss_end"):
                syms[parts[5]] = int(parts[0], 16)

    return dat_bytes, syms


def assemble_s9auto_bin(zig: str, dat_len: int, dat_fnv: int) -> bytes:
    patch_insn = encode_aarch64_b(IMU_HOOK_ADDR, TICK_ENTRY_ADDR)
    a2_addr, a2_word = FW0210_ANCHORS[2]
    # Any BL from 0x11C9E6D90 into [0x11E5B6000 .. 0x11E676000) lies in [key_bl_lo .. key_bl_lo + 0x30000)
    key_bl_lo = 0x94000000 | (((PLUGIN_RAM_BASE - a2_addr) >> 2) & 0x03FFFFFF)
    key_bl_span = (0x000C0000 >> 2)  # 0x30000 words = 768 KiB plugin window
    imu_orig_lo = IMU_ORIG_QWORD & 0xFFFFFFFF
    lut_gen_addr, lut_gen_orig = 0x11CB69730, 0x12001C00
    lut_load_addr, lut_load_orig = 0x11CB69770, 0xA9BE53F3
    lut_sync_addr, lut_sync_orig = 0x11C8C4950, 0xB4000240
    lut_reload_addr, lut_reload_orig = 0x11C9B1AD0, 0xF81F0FFE
    lut_gen_b_lo = 0x14000000 | (((PLUGIN_RAM_BASE - lut_gen_addr) >> 2) & 0x03FFFFFF)
    lut_load_b_lo = 0x14000000 | (((PLUGIN_RAM_BASE - lut_load_addr) >> 2) & 0x03FFFFFF)
    lut_sync_b_lo = 0x14000000 | (((PLUGIN_RAM_BASE - lut_sync_addr) >> 2) & 0x03FFFFFF)
    lut_reload_b_lo = 0x14000000 | (((PLUGIN_RAM_BASE - lut_reload_addr) >> 2) & 0x03FFFFFF)

    # Check static FW0210 anchors (0, 1, 3, 4, 5) first; anchor 2 (0x11C9E6D90) is
    # checked on cold boot / hot-upgrade (stock 0x97FCC734 or any BL into our plugin window).
    pre_anchor_checks = []
    for idx, (addr, word) in enumerate(FW0210_ANCHORS):
        if idx == 2:
            continue
        pre_anchor_checks.append(f"""
    /* Anchor {idx}: *({addr:#x}) == {word:#010x} */
    {mov_imm64('x10', addr)}
    ldr w11, [x10]
    {mov_imm32('w12', word)}
    cmp w11, w12
    b.ne bail_zero""")
    pre_anchor_asm = "\n".join(pre_anchor_checks)

    asm = f"""
start:
    /* State 8 calls S9AUTO.BIN with w0 == 2 at boot phase 2 */
    cmp w0, #2
    b.ne quick_ret

    stp x29, x30, [sp, #-0x80]!
    mov x29, sp
    stp x19, x20, [sp, #0x10]
    stp x21, x22, [sp, #0x20]
    stp x23, x24, [sp, #0x30]
    /* [sp + 0x40 .. 0x68] holds 0x28-byte RTOS file_obj */

    /* 1. Verify immutable DC-S9 FW 0210 anchor words */
    {pre_anchor_asm}

    /* 2. Check IMU_HOOK_ADDR (0x11CAABE30): same-FNV warm boot vs cold/upgrade load */
    {mov_imm64('x19', IMU_HOOK_ADDR)}
    ldr x10, [x19]
    {mov_imm32('w11', patch_insn)}
    cmp w10, w11
    b.ne cold_boot_check
    {mov_imm64('x20', PLUGIN_RAM_BASE)}
    ldr w11, [x20, #0x0C]
    {mov_imm32('w12', 0x52444853)}
    cmp w11, w12
    b.ne bail_zero
    ldr w11, [x20, #0x20]
    {mov_imm32('w12', dat_fnv)}
    cmp w11, w12
    b.ne warm_upgrade_unhook
    add x10, x20, #0x18 /* s9_venus_entry_warm: same .DAT in RAM -> 0 SD reads */
    blr x10
    b bail_zero

warm_upgrade_unhook:
    /* New S9HDR.DAT on SD with warm RAM retained: disarm old hooks before hot-reload! */
    {mov_imm32('w11', imu_orig_lo)}
    str w11, [x19]
    dc cvau, x19
    ic ivau, x19
    {mov_imm64('x10', a2_addr)}
    ldr w11, [x10]
    {mov_imm32('w12', key_bl_lo)}
    sub w12, w11, w12
    {mov_imm32('w13', key_bl_span)}
    cmp w12, w13
    b.hs 1f
    {mov_imm32('w11', a2_word)}
    str w11, [x10]
    dc cvau, x10
    ic ivau, x10
1:
    {mov_imm64('x10', lut_gen_addr)}
    ldr w11, [x10]
    {mov_imm32('w12', lut_gen_b_lo)}
    sub w12, w11, w12
    {mov_imm32('w13', key_bl_span)}
    cmp w12, w13
    b.hs 11f
    {mov_imm32('w11', lut_gen_orig)}
    str w11, [x10]
    dc cvau, x10
    ic ivau, x10
11:
    {mov_imm64('x10', lut_load_addr)}
    ldr w11, [x10]
    {mov_imm32('w12', lut_load_b_lo)}
    sub w12, w11, w12
    {mov_imm32('w13', key_bl_span)}
    cmp w12, w13
    b.hs 12f
    {mov_imm32('w11', lut_load_orig)}
    str w11, [x10]
    dc cvau, x10
    ic ivau, x10
12:
    {mov_imm64('x10', lut_sync_addr)}
    ldr w11, [x10]
    {mov_imm32('w12', lut_sync_b_lo)}
    sub w12, w11, w12
    {mov_imm32('w13', key_bl_span)}
    cmp w12, w13
    b.hs 13f
    {mov_imm32('w11', lut_sync_orig)}
    str w11, [x10]
    dc cvau, x10
    ic ivau, x10
13:
    {mov_imm64('x10', lut_reload_addr)}
    ldr w11, [x10]
    {mov_imm32('w12', lut_reload_b_lo)}
    sub w12, w11, w12
    {mov_imm32('w13', key_bl_span)}
    cmp w12, w13
    b.hs 14f
    {mov_imm32('w11', lut_reload_orig)}
    str w11, [x10]
    dc cvau, x10
    ic ivau, x10
14:
    dsb ish
    isb

cold_boot_check:
    /* Anchor 2: *({a2_addr:#x}) is stock {a2_word:#010x} or a BL into [0x11E5B6000..0x11E676000) */
    {mov_imm64('x10', a2_addr)}
    ldr w11, [x10]
    {mov_imm32('w12', a2_word)}
    cmp w11, w12
    b.eq 2f
    {mov_imm32('w12', key_bl_lo)}
    sub w12, w11, w12
    {mov_imm32('w13', key_bl_span)}
    cmp w12, w13
    b.hs bail_zero
2:
    ldr x10, [x19]
    {mov_imm64('x12', IMU_ORIG_QWORD)}
    cmp x10, x12
    b.ne bail_zero /* Unknown firmware/hook -> abort with zero writes */

    /* 3. Ensure SD card is mounted */
    {mov_imm64('x10', CARD_INIT_ADDR)}
    blr x10
    cmp w0, #1
    b.ne bail_zero

    /* 4. Open A:\\S9HDR.DAT via FILE_OPEN(obj, path, flags=2, mode=0) */
    add x0, sp, #0x40
    /* Zero 0x28-byte file object */
    stp xzr, xzr, [x0, #0x00]
    stp xzr, xzr, [x0, #0x10]
    str xzr,      [x0, #0x20]
    adr x1, str_dat_path
    mov w2, #2
    mov w3, #0
    {mov_imm64('x10', FILE_OPEN_ADDR)}
    blr x10
    tbnz w0, #31, bail_zero

    /* 5. Stream-read S9HDR.DAT directly into 0x11E5B6000 (strictly bounded by dat_len) */
    {mov_imm64('x20', PLUGIN_RAM_BASE)}
    {mov_imm32('w21', dat_len)}
    mov w22, #0 /* total_read */
read_loop:
    cmp w22, w21
    b.hs read_done
    sub w2, w21, w22
    cmp w2, #0x2000
    b.ls 1f
    mov w2, #0x2000
1:
    add x0, sp, #0x40
    add x1, x20, w22, uxtw
    {mov_imm64('x10', FILE_READ_ADDR)}
    blr x10
    tbnz w0, #31, read_done
    cbz w0, read_done
    add w22, w22, w0
    b read_loop

read_done:
    add x0, sp, #0x40
    {mov_imm64('x10', FILE_CLOSE_ADDR)}
    blr x10

    /* Require exact byte count match */
    cmp w22, w21
    b.ne wipe_and_bail

    /* 6. Verify FNV-1a32 integrity of loaded S9HDR.DAT before executing */
    {mov_imm32('w10', 0x811C9DC5)}
    {mov_imm32('w11', 0x01000193)}
    mov w12, #0
fnv_loop:
    cmp w12, w21
    b.hs fnv_done
    ldrb w13, [x20, w12, uxtw]
    eor w10, w10, w13
    mul w10, w10, w11
    add w12, w12, #1
    b fnv_loop

fnv_done:
    {mov_imm32('w14', dat_fnv)}
    cmp w10, w14
    b.ne wipe_and_bail
    str w14, [x20, #0x20] /* Record loaded FNV-1a32 so warm-boot detects SD upgrades */

    /* 7. Clean D-cache & invalidate I-cache for S9HDR.DAT image */
    mov x10, x20
    add x11, x20, w21, uxtw
cache_dat:
    cmp x10, x11
    b.hs cache_dat_done
    dc cvau, x10
    ic ivau, x10
    add x10, x10, #64
    b cache_dat
cache_dat_done:
    dsb ish
    isb

    /* 8. Call s9_venus_entry_init at 0x11E5B6000 (zeroes .bss & arms supervisor) */
    blr x20

    /* 9. Install 1 Hz hook at IMU_HOOK_ADDR (0x11CAABE30) -> b 0x11E5B6004 */
    {mov_imm32('w11', patch_insn)}
    str w11, [x19]
    dc cvau, x19
    ic ivau, x19
    dsb ish
    isb
    b bail_zero

wipe_and_bail:
    mov w12, #0
wipe_loop:
    cmp w12, w21
    b.hs bail_zero
    strb wzr, [x20, w12, uxtw]
    add w12, w12, #1
    b wipe_loop

bail_zero:
    ldp x23, x24, [sp, #0x30]
    ldp x21, x22, [sp, #0x20]
    ldp x19, x20, [sp, #0x10]
    ldp x29, x30, [sp], #0x80
quick_ret:
    mov w0, #0
    ret

    .align 2
str_dat_path:
    .asciz "A:\\\\S9HDR.DAT"
    .align 2
"""

    s9auto_s = BUILD_DIR / "s9auto.S"
    s9auto_o = BUILD_DIR / "s9auto.o"
    s9auto_elf = BUILD_DIR / "s9auto.elf"
    s9auto_raw = BUILD_DIR / "s9auto.raw"
    s9auto_s.write_text(".text\n.align 2\n.global _start\n_start:\n" + asm, encoding="utf-8")
    subprocess.run([
        zig, "cc",
        "-target", "aarch64-freestanding-none",
        "-mcpu=cortex_a53",
        "-c", str(s9auto_s), "-o", str(s9auto_o),
    ], check=True)
    subprocess.run([
        zig, "ld.lld",
        "--image-base=0x0",
        "-Ttext=0x0",
        "-e", "_start",
        str(s9auto_o), "-o", str(s9auto_elf),
    ], check=True)
    subprocess.run([
        zig, "objcopy", "-O", "binary", str(s9auto_elf), str(s9auto_raw),
    ], check=True)
    body = s9auto_raw.read_bytes()
    if len(body) > MAX_S9C1_BODY:
        raise RuntimeError(f"S9AUTO.BIN body exceeds 2016 B limit: {len(body)} bytes")

    header = struct.pack("<IIII", S9C1_MAGIC, len(body), fnv1a32(body), FW_VERSION)
    s9auto = header + body
    (SD_ROOT / "S9AUTO.BIN").write_bytes(s9auto)
    return s9auto


def write_default_cfg() -> bytes:
    cfg = (
        "# LUMIX DC-S9 In-Camera HDR Configuration (FW 0210)\r\n"
        "# Default: MODE=MENU (press Delete+Q in Live View to open HDR menu).\r\n"
        "# Conservative safety defaults: HDR_MODE=OFF, SAVE_ORIGINALS=1, AUTO_AEB=0.\r\n"
        "# Optional read-only diagnostics: set MODE=CHECK to run a zero-hook self-test.\r\n"
        "MODE=MENU\r\n"
        "HDR_MODE=OFF\r\n"
        "EV_STEP=AUTO\r\n"
        "AUTO_AEB=0\r\n"
        "RAW14=1\r\n"
        "ALIGN_MODE=BLOCK\r\n"
        "KEEP_RW2=1\r\n"
        "SAVE_ORIGINALS=1\r\n"
        "DEGHOST_LEVEL=1\r\n"
        "WAKE_KEY=DEL_Q\r\n"
        "ROLLOFF=1\r\n"
    ).encode("ascii")
    (SD_ROOT / "S9HDR.CFG").write_bytes(cfg)
    return cfg


def build_release_zip(s9auto_bytes: bytes, dat_bytes: bytes, cfg_bytes: bytes, font_bytes: bytes) -> Path:
    header = REPO_ROOT / "include" / "s9hdr" / "s9hdr.h"
    version, = (line.split('"')[1] for line in header.read_text(encoding="utf-8").splitlines()
                if line.startswith("#define S9HDR_VERSION_STRING "))
    zip_path = SD_ROOT / f"lumix-s9-hdr-v{version}-fw0210.zip"
    entries = [
        ("S9AUTO.BIN", s9auto_bytes),
        ("S9HDR.DAT", dat_bytes),
        ("S9HDR.CFG", cfg_bytes),
    ]
    if font_bytes:
        entries.append(("S9FONT.BIN", font_bytes))
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for arcname, payload in entries:
            zi = zipfile.ZipInfo(arcname, date_time=(2026, 1, 1, 0, 0, 0))
            zi.compress_type = zipfile.ZIP_DEFLATED
            zf.writestr(zi, payload)
    return zip_path


def main() -> int:
    zig = find_zig()
    print(f"[build_sd_pack] Using Zig: {zig}")

    font_path = SD_ROOT / "S9FONT.BIN"
    gen_font = REPO_ROOT / "tools" / "gen_cjk_font.py"
    if gen_font.exists():
        subprocess.run([sys.executable, str(gen_font), str(font_path)], check=True)
    font_bytes = font_path.read_bytes() if font_path.exists() else b""

    dat_bytes, syms = compile_s9hdr_dat(zig)
    dat_fnv = fnv1a32(dat_bytes)
    s9auto_bytes = assemble_s9auto_bin(zig, len(dat_bytes), dat_fnv)
    cfg_bytes = write_default_cfg()
    rel_zip = build_release_zip(s9auto_bytes, dat_bytes, cfg_bytes, font_bytes)

    bss_start = syms.get("__bss_start", 0)
    bss_end = syms.get("__bss_end", 0)
    ram_total = (bss_end - PLUGIN_RAM_BASE) if bss_end else len(dat_bytes)

    manifest = {
        "target": "Panasonic LUMIX DC-S9 (MC8259) FW 0210",
        "ram_window": {
            "base": f"{PLUGIN_RAM_BASE:#x}",
            "end": f"{PLUGIN_RAM_END:#x}",
            "dat_file_end": f"{syms.get('__dat_file_end', 0):#x}",
            "bss_start": f"{bss_start:#x}",
            "bss_end": f"{bss_end:#x}",
            "total_ram_bytes": ram_total,
            "headroom_bytes": PLUGIN_RAM_END - bss_end if bss_end else 0,
        },
        "hook": {
            "imu_hook_addr": f"{IMU_HOOK_ADDR:#x}",
            "orig_qword": f"{IMU_ORIG_QWORD:#018x}",
            "patch_insn": f"{encode_aarch64_b(IMU_HOOK_ADDR, TICK_ENTRY_ADDR):#010x}",
            "tick_entry": f"{TICK_ENTRY_ADDR:#x}",
        },
        "files": {
            "S9AUTO.BIN": {
                "size": len(s9auto_bytes),
                "body_size": len(s9auto_bytes) - 16,
                "max_body_size": MAX_S9C1_BODY,
                "fnv1a32_body": f"{fnv1a32(s9auto_bytes[16:]):#010x}",
                "sha256": hashlib.sha256(s9auto_bytes).hexdigest(),
            },
            "S9HDR.DAT": {
                "size": len(dat_bytes),
                "max_size": PLUGIN_DAT_MAX,
                "fnv1a32": f"{dat_fnv:#010x}",
                "sha256": hashlib.sha256(dat_bytes).hexdigest(),
            },
            "S9HDR.CFG": {
                "size": len(cfg_bytes),
                "sha256": hashlib.sha256(cfg_bytes).hexdigest(),
            },
        },
    }
    (SD_ROOT / "build_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    print(f"[build_sd_pack] S9HDR.DAT  : {len(dat_bytes):6d} B (limit {PLUGIN_DAT_MAX}) FNV1a={dat_fnv:#010x}")
    print(f"[build_sd_pack] S9AUTO.BIN : {len(s9auto_bytes):6d} B (body {len(s9auto_bytes)-16}/{MAX_S9C1_BODY} B)")
    print(f"[build_sd_pack] Release ZIP: {rel_zip.name} ({rel_zip.stat().st_size} B)")
    print(f"[build_sd_pack] RAM window : {PLUGIN_RAM_BASE:#x} .. {bss_end:#x} ({ram_total/1024:.1f} KiB / 768 KiB)")
    print(f"[build_sd_pack] Output dir : {SD_ROOT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
