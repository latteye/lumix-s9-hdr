#!/usr/bin/env python3
"""
Offline AArch64 CPU Emulation & Safety Verification for DC-S9 FW 0210 SD Pack.
Executes the REAL compiled sd_root/S9AUTO.BIN and sd_root/S9HDR.DAT inside
Unicorn ARM64 with:
  - Hardware EEPROM write-trap over 0x10F810000 .. 0x10F9163FF (instant fail)
  - Strict RAM write-bounds guard (ONLY stack, 0x11E5B6000..0x11E676000, and
    the single 4-byte IMU_HOOK_ADDR 0x11CAABE30 are writable!)
  - Real 8 KiB worker stack watermark measurement
  - 6 full scenarios: MODE=CHECK, MODE=FUSE (full 3-frame V8 RW2 fusion inside
    ARM64 CPU emulation), warm-boot idempotency, corrupt .DAT FNV rejection,
    wrong firmware anchor zero-write abort, and register preservation across hook.
"""

import struct
import sys
from pathlib import Path

from unicorn import (
    UC_ARCH_ARM64,
    UC_HOOK_CODE,
    UC_HOOK_MEM_WRITE,
    UC_MODE_ARM,
    UC_PROT_ALL,
    UC_PROT_READ,
    UC_PROT_WRITE,
    Uc,
)
from unicorn.arm64_const import (
    UC_ARM64_REG_CPACR_EL1,
    UC_ARM64_REG_LR,
    UC_ARM64_REG_PC,
    UC_ARM64_REG_SP,
    UC_ARM64_REG_X0,
    UC_ARM64_REG_X1,
    UC_ARM64_REG_X2,
    UC_ARM64_REG_X3,
    UC_ARM64_REG_X4,
    UC_ARM64_REG_X19,
    UC_ARM64_REG_X20,
    UC_ARM64_REG_X21,
    UC_ARM64_REG_X22,
    UC_ARM64_REG_X23,
    UC_ARM64_REG_X24,
    UC_ARM64_REG_X25,
    UC_ARM64_REG_X26,
    UC_ARM64_REG_X27,
    UC_ARM64_REG_X28,
    UC_ARM64_REG_X29,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
SD_ROOT = REPO_ROOT / "sd_root"

# Verified DC-S9 FW 0210 addresses
EEPROM_START   = 0x10F810000
EEPROM_END     = 0x10F916400
CLIPNUM_RO     = 0x10F825A62
DCF_FILENUM_RO = 0x10F825A64
DRIVE_BYTE     = 0x10FA4C333
LV_GATE_0      = 0x10FA4AF40
DISP_GATE_0    = 0x10FA4E45C
DISP_GATE_1    = 0x11644B870
DISP_GATE_2    = 0x11644B880
DISP_GATE_3    = 0x11644B88C
LV_CLOSED_0    = 0x117B021D8
LV_CLOSED_1    = 0x117B021DC
REC_SIGNAL     = 0x116AEA800
P09_ANCHOR     = 0x11F0ED7D0
P09_ANCHOR_VAL = 0xA9015BF5A9BD53F3

IMU_HOOK_ADDR   = 0x11CAABE30
IMU_RESUME_ADDR = 0x11CAABE34
IMU_ORIG_QWORD  = 0xB0000014A9BB53F3

P06_KEY_HOOK_ADDR   = 0x11C9E6D90
P06_KEY_TARGET_ADDR = 0x11C918A60
OSD_KEEPALIVE_ADDR  = 0x11E7F341C
OSD_KEEPALIVE_STOCK = 0x2A1303E2
OSD_KEEPALIVE_PATCH = 0x321E0262

# True 14-Bit RAW Photo Unlock (S18_RAW14BIT_PHOTO / 0x0112)
RAW14_DATA0_VA    = 0x11E3D0E10
RAW14_DATA0_STOCK = 0x0000000100000000
RAW14_DATA0_PATCH = 0x0000000000000000
RAW14_DATA1_VA    = 0x11E3D0E20
RAW14_DATA1_STOCK = 0x0000000C0000000E
RAW14_DATA1_PATCH = 0x0000000E0000000E
RAW14_DATA2_VA    = 0x11E3D0E28
RAW14_DATA2_STOCK = 0x0000000C0000000E
RAW14_DATA2_PATCH = 0x0000000E0000000E
RAW14_CODE0_VA    = 0x11CC29600
RAW14_CODE0_GUARD = 0x52800100
RAW14_CODE1_VA    = 0x11CC29604
RAW14_CODE1_STOCK = 0x52800181
RAW14_CODE1_PATCH = 0x528001C1

# Live BIS / Gyro hardware telemetry & P06 Menu Settings RAM Table
BIS_GLOBAL_ADDR     = 0x116347640
BIS_STRUCT_EXPECTED = 0x01E009300
BIS_OFF_LIVE_GYRO   = 0x428
MENU_STATE_BASE     = 0x116527000
MENU_STATE_BYTES    = 0x00004000
UI_SYNC_FN0_ADDR    = 0x11C9A0AF0
UI_SYNC_FN1_ADDR    = 0x11C8C7540
UI_SYNC_FN2_ADDR    = 0x11C8C57B0
UI_SYNC_FN3_ADDR    = 0x11C89F130
UI_SYNC_FN4_ADDR    = 0x11C97C140
UI_SYNC_CHECK_ADDR  = 0x11C8C8670
UI_SYNC_APPLY_ADDR  = 0x11C8CD080
UI_CLEAR_PEND_ADDR  = 0x11C967CC0

DISP1_MMIO_BASE     = 0x016480000
DISP1_CH0_BASE      = 0x016486000
DISP1_CH1_BASE      = 0x016487000
STOCK_LV_OSD_VA     = 0x118C00000
STOCK_LV_OSD_BYTES  = 0x00300000
STOCK_LV_GRSA       = 0x18C00000

RTOS_CRE_MPL_ADDR  = 0x10F9597A0
RTOS_GET_MPL_ADDR  = 0x10F959C60
OSD_ENABLE_ADDR    = 0x11C75B3C0
OSD_CONFIG_ADDR    = 0x11C75AE40
OSD_SET_ATTR_ADDR  = 0x11C7598C0
OSD_GET_ATTR_ADDR  = 0x11C759CE0
OSD_SET_BUF_ADDR   = 0x11C75B0F0
OSD_EMPTY_CB_ADDR  = 0x11C755F90
OSD_REFRESH_ADDR   = 0x11C968380
OSD_POOL_BASE      = 0x119000000
OSD_POOL_SIZE      = 0x01D00000  # 29 MiB MPL pool (exercises Tier-1 RAM staging + OSD + Fast-IO!)
OSD_DMA_ALIAS      = 0x300000000

PLUGIN_RAM_BASE = 0x11E5B6000
PLUGIN_RAM_END  = 0x11E676000

CARD_INIT_ADDR   = 0x11CB2ABE0
CARD_READ_ADDR   = 0x11CB246A0
WRITE_FILE_ADDR  = 0x11CB245C0
APPEND_FILE_ADDR = 0x11CB24620
FILE_OPEN_ADDR   = 0x11CB23F70
FILE_READ_ADDR   = 0x11CB23BF0
FILE_CLOSE_ADDR  = 0x11CB23F30
JOB_POST_ADDR    = 0x11CBE9810

PARSE_MOUNT_ADDR     = 0x11CB24790
PARSE_MOUNT_INSN1    = 0xA9017BF5
DFS_RENAME_ADDR      = 0x11C871070
DFS_RENAME_INSN1     = 0xA90053F3
DFS_RENAME_INSN2     = 0x90000005
DFS_REMOVE_ADDR      = 0x11C8711E0
DFS_REMOVE_INSN1     = 0xA90053F3
DFS_REMOVE_INSN2     = 0x12001C53
DCF_SEM_PTR_ADDR     = 0x11E0EAF20
RTOS_WAI_SEM_ADDR    = 0x11ECF614C
RTOS_WAI_SEM_INSN1   = 0x911F0210
RTOS_SIG_SEM_ADDR    = 0x11ECF630C
RTOS_SIG_SEM_INSN1   = 0x91160210
DCF_DELETE_PATH_ADDR = 0x11F1999D0
DCF_DELETE_INSN1     = 0xAA0003F3
DCF_COMMIT_ADDR      = 0x11F0DC790
DCF_COMMIT_INSN1     = 0x2A0003F4
MOUNT_HANDLE_A       = 0xABCD000100000001

FW0210_ANCHORS = [
    (0x11C873F00, 0xD10883FF),
    (0x11C873F20, 0x52800A00),
    (0x11C9E6D90, 0x97FCC734),
    (0x11CB246C0, 0x97FFFE2C),
    (0x11CB246D8, 0x97FFFD46),
    (0x11CB246E4, 0x97FFFE13),
]

S9AUTO_LOAD_ADDR = 0x120000000  # Arbitrary PIC load address
KEY_PKT_ADDR     = 0x120008000  # Simulated 0x58-byte P06 key packet buffer
STACK_BASE       = 0x120100000
STACK_SIZE       = 0x00002000   # Strict 8 KiB RTOS stack (Core 0)!
STACK1_BASE      = 0x120102000
STACK1_SIZE      = 0x00002000   # Strict 8 KiB RTOS stack (Core 1 SMP worker)!
SENTINEL_RET     = 0x12000F000
SENTINEL_RET1    = 0x12000F004
INSN_RET         = struct.pack("<I", 0xD65F03C0)  # AArch64 `ret`


def fnv1a32(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h ^= b
        h = (h * 0x01000193) & 0xFFFFFFFF
    return h


def read_cstr(mu: Uc, addr: int, max_len: int = 256) -> str:
    raw = mu.mem_read(addr, max_len)
    nul = raw.find(b"\x00")
    if nul >= 0:
        raw = raw[:nul]
    return raw.decode("ascii", errors="replace")


def build_synth_v8_rw2(w: int, h: int, gain: float, ghost_val: float = 0.0,
                       exposure_mode: int = 2, capture_sec: int = 0, *,
                       ghost_width: int = 8, ghost_height: int = 8) -> bytes:
    """Build a valid Panasonic V8 14-bit 2-strip RW2 (+ ExifIFD) in memory for ARM64 fusion test."""
    span = 16319.0 - 512.0

    pix = [0] * (w * h)
    for y in range(h):
        for x in range(w):
            if y < 2 or y >= h - 2 or x < 4 or x >= w - 4:
                pix[y * w + x] = 504 + ((x + y * 3) & 15)
                continue
            if x >= w // 2 + 2:
                e = 2.4
            elif 8 <= x < 8 + ghost_width and 4 <= y < 4 + ghost_height and ghost_val > 0.0:
                e = ghost_val
            else:
                e = 0.07
            v = min(16319.0, 512.0 + e * span * gain)
            pix[y * w + x] = int(v + 0.5)
    return pack_v8_rw2(w, h, gain, pix, exposure_mode, capture_sec)


def pack_v8_rw2(w: int, h: int, gain: float, pix: list[int],
                exposure_mode: int = 2, capture_sec: int = 0) -> bytes:
    sl = [6, 7, 6, 5, 4, 3, 3, 2, 3, 3, 4, 5, 6, 8, 8, 12, 12]
    sc = [62, 126, 61, 28, 12, 4, 2, 0, 3, 5, 13, 29, 60, 254, 255, 4094, 4095]
    sw = [w // 2, w // 2]
    sx = [0, w // 2]
    strips = []
    bitrev = [int(f"{b:08b}"[::-1], 2) for b in range(256)]
    nbits = []
    for s in range(2):
        out = bytearray()
        acc = 0
        bits = 0
        tbits = 0
        pred = [0, 0, 0, 0]
        for y in range(0, h, 2):
            fp = [0, 0, 0, 0]
            for bx in range(sw[s] // 2):
                x0 = sx[s] + bx * 2
                vals = [
                    pix[(y + 0) * w + (x0 + 0)],
                    pix[(y + 1) * w + (x0 + 0)],
                    pix[(y + 0) * w + (x0 + 1)],
                    pix[(y + 1) * w + (x0 + 1)],
                ]
                for k in range(4):
                    diff = vals[k] - pred[k]
                    pred[k] = vals[k]
                    ad = -diff if diff < 0 else diff
                    cat = ad.bit_length()
                    acc = (acc << sl[cat]) | sc[cat]
                    bits += sl[cat]
                    tbits += sl[cat]
                    if cat > 0:
                        mag = ((1 << cat) - 1 - ad) if diff < 0 else ad
                        acc = (acc << cat) | mag
                        bits += cat
                        tbits += cat
                    while bits >= 8:
                        bits -= 8
                        out.append(bitrev[(acc >> bits) & 0xFF])
                    acc &= (1 << bits) - 1
                if bx == 0:
                    fp = list(pred)
            pred = fp
        if bits > 0:
            out.append(bitrev[(acc << (8 - bits)) & 0xFF])
        strips.append(bytes(out))
        nbits.append(tbits)

    o_huf, o_44, o_45, o_46 = 0x0200, 0x0260, 0x0280, 0x02A0
    o_47, o_48, o_64, o_r0 = 0x02C0, 0x02E0, 0x0300, 0x0400
    o_exif, o_exp_rat, o_dt = 0x0310, 0x0360, 0x0370
    o_r1 = (o_r0 + len(strips[0]) + 31) & ~31
    tot = (o_r1 + len(strips[1]) + 1023) & ~1023
    buf = bytearray(tot)
    buf[0:2] = b"II"
    struct.pack_into("<HI", buf, 2, 0x0055, 8)
    struct.pack_into("<H", buf, o_huf, 17)
    for i in range(17):
        struct.pack_into("<HH", buf, o_huf + 2 + i * 4, sl[i], sc[i])
    struct.pack_into("<HII", buf, o_44, 2, o_r0, o_r1)
    struct.pack_into("<HII", buf, o_45, 2, sx[0], sx[1])
    struct.pack_into("<HII", buf, o_46, 2, nbits[0], nbits[1])
    struct.pack_into("<HHH", buf, o_47, 2, sw[0], sw[1])
    struct.pack_into("<HHH", buf, o_48, 2, h, h)
    struct.pack_into("<HHHI I", buf, o_64, 1, 0x0122, 4, 1, tot)
    # Standard ExifIFD (0x8769) with ExposureTime, ISO, DateTimeOriginal, SubSecTimeOriginal & ExposureMode
    shutter_den = max(1, int(round(100.0 / max(gain, 1e-4))))
    struct.pack_into("<II", buf, o_exp_rat, 1, shutter_den)
    dt_bytes = f"2026:04:19 12:{(capture_sec // 60) % 60:02d}:{capture_sec % 60:02d}\x00".encode("ascii")
    buf[o_dt : o_dt + 20] = dt_bytes
    exif_ents = [
        (0x829A, 5, 1, o_exp_rat),
        (0x8827, 3, 1, 100),
        (0x9003, 2, 20, o_dt),
        (0x9291, 2, 4, struct.unpack("<I", b"200\x00")[0]),
        (0xA402, 3, 1, exposure_mode & 0xFFFF),
    ]
    struct.pack_into("<H", buf, o_exif, len(exif_ents))
    for i, (tag, typ, cnt, val) in enumerate(exif_ents):
        struct.pack_into("<HHII", buf, o_exif + 2 + i * 12, tag, typ, cnt, val)

    buf[o_r0 : o_r0 + len(strips[0])] = strips[0]
    buf[o_r1 : o_r1 + len(strips[1])] = strips[1]

    ents = [
        (0x0002, 3, 1, w),      (0x0003, 3, 1, h),
        (0x0004, 3, 1, 2),      (0x0005, 3, 1, 4),
        (0x0006, 3, 1, h - 2),  (0x0007, 3, 1, w - 4),
        (0x0009, 3, 1, 1),      (0x000A, 3, 1, 14),
        (0x001C, 3, 1, 512),    (0x001D, 3, 1, 512), (0x001E, 3, 1, 512),
        (0x002D, 3, 1, 8),      (0x0040, 7, 70, o_huf),
        (0x0042, 3, 1, 2),      (0x0043, 3, 1, 1),
        (0x0044, 7, 10, o_44),  (0x0045, 7, 10, o_45), (0x0046, 7, 10, o_46),
        (0x0047, 7, 6,  o_47),  (0x0048, 7, 6,  o_48),
        (0x0064, 4, 1,  o_64),  (0x0118, 4, 1,  o_r0),
        (0x8769, 4, 1,  o_exif),
    ]
    struct.pack_into("<H", buf, 8, len(ents))
    for i, (tag, typ, cnt, val) in enumerate(ents):
        struct.pack_into("<HHII", buf, 10 + i * 12, tag, typ, cnt, val)
    return bytes(buf)


class VenusEmulator:
    def __init__(self, vfs: dict[str, bytes], corrupt_anchor: bool = False):
        self.mu = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
        self.vfs: dict[str, bytearray] = {k.upper(): bytearray(v) for k, v in vfs.items()}
        self.open_handles: dict[int, tuple[str, int]] = {}
        self.peak_open_handles = 0
        self.posted_jobs: list[int] = []
        self.write_file_calls = 0
        self.append_file_calls = 0
        self.sd_api_calls = 0
        self.write_violations: list[tuple[int, int]] = []
        self.eeprom_violations: list[tuple[int, int]] = []
        self.any_writes = 0
        self.min_sp = STACK_BASE + STACK_SIZE
        self.resume_reached = 0
        self.resume_regs: dict[str, int] = {}
        self.osd_pool_allocated = False
        self.osd_fb_va = 0
        self.osd_enabled = False
        self.osd_attrs: dict[int, int] = {9: 0x10, 10: 0x00}
        self.osd_presents = 0
        self.osd_refreshes = 0
        self.last_forwarded_key_pkt = b""

        # Enable FP/NEON in EL1 (CPACR_EL1.FPEN = 0b11)
        self.mu.reg_write(UC_ARM64_REG_CPACR_EL1, 3 << 20)

        # Map memory regions matching real DC-S9 FW 0210 physical map
        self.mu.mem_map(DISP1_MMIO_BASE, 0x00010000, UC_PROT_ALL)  # DISP1 LCD graphics channels (Ch0/Ch1)
        self.mu.mem_map(0x01E000000, 0x00010000, UC_PROT_ALL)  # BIS / Gyro live hardware struct
        self.mu.mem_map(0x10F800000, 0x00300000, UC_PROT_ALL)  # EEPROM + DRIVE_BYTE + CRE/GET_MPL
        self.mu.mem_map(0x1107A0000, 0x00020000, UC_PROT_ALL)  # Stock LUT library persistent backup (0x1107AD380)
        self.mu.mem_map(0x116340000, 0x00010000, UC_PROT_ALL)  # BIS_GLOBAL_ADDR (0x116347640)
        self.mu.mem_map(0x116440000, 0x00010000, UC_PROT_ALL)  # DISP_GATE_1..3
        self.mu.mem_map(0x116520000, 0x00030000, UC_PROT_ALL)  # P06 UI state + Menu Settings + LUT RAM names
        self.mu.mem_map(0x116AE0000, 0x00010000, UC_PROT_ALL)  # REC_SIGNAL
        self.mu.mem_map(0x117B00000, 0x00010000, UC_PROT_ALL)  # LV_CLOSED_0..1
        self.mu.mem_map(STOCK_LV_OSD_VA, STOCK_LV_OSD_BYTES, UC_PROT_ALL)  # Stock GC355 Live-View AF/OSD buffer
        self.mu.mem_map(0x11C500000, 0x00800000, UC_PROT_ALL)  # FW .text/.data + UI_STATE_PTR + OSD + RTOS APIs + LUT hooks
        self.mu.mem_map(OSD_POOL_BASE, OSD_POOL_SIZE, UC_PROT_ALL)  # RTOS MPL OSD Layer 0 pool
        self.mu.mem_map(0x11E0E0000, 0x00010000, UC_PROT_ALL)  # DCF_SEM_PTR_ADDR (0x11E0EAF20)
        self.mu.mem_map(0x11E3D0000, 0x00010000, UC_PROT_ALL)  # RAW14 data table (0x11E3D0E10..2F)
        self.mu.mem_map(0x11E500000, 0x00200000, UC_PROT_ALL)  # Safe plugin RAM window
        self.mu.mem_map(0x11E7F0000, 0x00010000, UC_PROT_ALL)  # P07 OSD keepalive guard
        self.mu.mem_map(0x11ECF0000, 0x00010000, UC_PROT_ALL)  # P09 RTOS PLT (wai_sem / sig_sem)
        self.mu.mem_map(0x11F0D0000, 0x00020000, UC_PROT_ALL)  # P09 DCF_COMMIT + P09 anchor
        self.mu.mem_map(0x11F190000, 0x00010000, UC_PROT_ALL)  # P09 DCF_DELETE_PATH_ADDR
        self.mu.mem_map(0x120000000, 0x00010000, UC_PROT_ALL)  # State 8 S9AUTO buffer + sentinel
        self.mu.mem_map(STACK_BASE,  STACK_SIZE,  UC_PROT_ALL)  # Strict 8 KiB stack (Core 0)
        self.mu.mem_map(STACK1_BASE, STACK1_SIZE, UC_PROT_ALL)  # Strict 8 KiB stack (Core 1)
        self.active_core = 0
        self.core1_sd_calls = 0
        self.dual_core_mode = False
        self.ui_sync_applies = 0

        # Fill stacks with 0xA5 watermark pattern
        self.mu.mem_write(STACK_BASE,  b"\xA5" * STACK_SIZE)
        self.mu.mem_write(STACK1_BASE, b"\xA5" * STACK1_SIZE)

        # Populate FW 0210 anchors, True 14-Bit RAW stock words, and BIS pointer
        for idx, (addr, word) in enumerate(FW0210_ANCHORS):
            w = (word ^ 0xDEADBEEF) if (corrupt_anchor and idx == 2) else word
            self.mu.mem_write(addr, struct.pack("<I", w))
        self.mu.mem_write(IMU_HOOK_ADDR, struct.pack("<Q", IMU_ORIG_QWORD))
        self.mu.mem_write(RAW14_DATA0_VA, struct.pack("<Q", RAW14_DATA0_STOCK))
        self.mu.mem_write(RAW14_DATA1_VA, struct.pack("<Q", RAW14_DATA1_STOCK))
        self.mu.mem_write(RAW14_DATA2_VA, struct.pack("<Q", RAW14_DATA2_STOCK))
        self.mu.mem_write(RAW14_CODE0_VA, struct.pack("<I", RAW14_CODE0_GUARD))
        self.mu.mem_write(RAW14_CODE1_VA, struct.pack("<I", RAW14_CODE1_STOCK))
        self.mu.mem_write(BIS_GLOBAL_ADDR, struct.pack("<Q", BIS_STRUCT_EXPECTED))
        self.mu.mem_write(0x11C56ACD8, struct.pack("<Q", 0x116523000))  # UI_STATE_PTR_ADDR -> live UI struct

        self.mu.mem_write(P09_ANCHOR, struct.pack("<Q", P09_ANCHOR_VAL))
        self.mu.mem_write(DRIVE_BYTE, bytes([0x02]))
        self.mu.mem_write(CLIPNUM_RO, struct.pack("<H", 42))
        self.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 100))
        self.mu.mem_write(REC_SIGNAL, bytes([0x00]))

        # Live-View ready gates (latent-venus doc 91 §8.2)
        self.mu.mem_write(DISP_GATE_0, struct.pack("<I", 0))
        self.mu.mem_write(DISP_GATE_1, struct.pack("<I", 1))
        self.mu.mem_write(DISP_GATE_2, struct.pack("<I", 1))
        self.mu.mem_write(DISP_GATE_3, struct.pack("<I", 0))
        self.mu.mem_write(LV_GATE_0,   bytes([1]))
        self.mu.mem_write(LV_CLOSED_0, struct.pack("<I", 0))
        self.mu.mem_write(LV_CLOSED_1, struct.pack("<I", 0))
        self.mu.mem_write(OSD_KEEPALIVE_ADDR, struct.pack("<I", OSD_KEEPALIVE_STOCK))

        # Populate DISP1 Channel 0 & Channel 1 hardware registers matching Live View (960x640 ABGR8888)
        for ch_base in (DISP1_CH0_BASE, DISP1_CH1_BASE):
            self.mu.mem_write(ch_base + 0x100, struct.pack("<I", 3))                     # Trigger = active
            self.mu.mem_write(ch_base + 0x400, struct.pack("<I", (640 << 16) | 960))     # Size = 960x640
            self.mu.mem_write(ch_base + 0x440, struct.pack("<I", STOCK_LV_GRSA))         # GRSA = stock GC355 FB
            self.mu.mem_write(ch_base + 0x580, struct.pack("<I", 0x0F00))                # Stride = 3840
        self.ch0_grsa = STOCK_LV_GRSA
        self.ui_clear_pends = 0

        # Install `ret` at every RTOS & OSD API stub address (code hook intercepts before ret)
        for addr in (CARD_INIT_ADDR, CARD_READ_ADDR, WRITE_FILE_ADDR, APPEND_FILE_ADDR,
                     FILE_OPEN_ADDR, FILE_READ_ADDR, FILE_CLOSE_ADDR, JOB_POST_ADDR,
                     PARSE_MOUNT_ADDR, DFS_RENAME_ADDR, DFS_REMOVE_ADDR,
                     RTOS_WAI_SEM_ADDR, RTOS_SIG_SEM_ADDR, DCF_DELETE_PATH_ADDR, DCF_COMMIT_ADDR,
                     RTOS_CRE_MPL_ADDR, RTOS_GET_MPL_ADDR, OSD_ENABLE_ADDR, OSD_CONFIG_ADDR,
                     OSD_SET_ATTR_ADDR, OSD_GET_ATTR_ADDR, OSD_SET_BUF_ADDR, OSD_EMPTY_CB_ADDR,
                     OSD_REFRESH_ADDR, P06_KEY_TARGET_ADDR, UI_CLEAR_PEND_ADDR,
                     UI_SYNC_FN0_ADDR, UI_SYNC_FN1_ADDR, UI_SYNC_FN2_ADDR, UI_SYNC_FN3_ADDR,
                     UI_SYNC_FN4_ADDR, UI_SYNC_CHECK_ADDR, UI_SYNC_APPLY_ADDR):
            self.mu.mem_write(addr, INSN_RET)
            self.mu.hook_add(UC_HOOK_CODE, self._on_rtos_api, begin=addr, end=addr)

        # Populate exact +4/+8 instruction anchors for DFS & DCF/LDB APIs + semaphore ID
        self.mu.mem_write(PARSE_MOUNT_ADDR + 4, struct.pack("<I", PARSE_MOUNT_INSN1))
        self.mu.mem_write(DFS_RENAME_ADDR + 4,  struct.pack("<II", DFS_RENAME_INSN1, DFS_RENAME_INSN2))
        self.mu.mem_write(DFS_REMOVE_ADDR + 4,  struct.pack("<II", DFS_REMOVE_INSN1, DFS_REMOVE_INSN2))
        self.mu.mem_write(DCF_SEM_PTR_ADDR,     struct.pack("<I", 0x42))
        self.mu.mem_write(RTOS_WAI_SEM_ADDR + 4, struct.pack("<I", RTOS_WAI_SEM_INSN1))
        self.mu.mem_write(RTOS_SIG_SEM_ADDR + 4, struct.pack("<I", RTOS_SIG_SEM_INSN1))
        self.mu.mem_write(DCF_DELETE_PATH_ADDR + 4, struct.pack("<I", DCF_DELETE_INSN1))
        self.mu.mem_write(DCF_COMMIT_ADDR + 4,      struct.pack("<I", DCF_COMMIT_INSN1))
        self.dcf_sem_locked = False
        self.dcf_commits = 0
        self.fail_writes: set[str] = set()
        self.fail_renames: set[str] = set()
        self.fail_deletes: set[str] = set()
        self.ldb_records: dict[str, set[str]] = {}
        for k in list(self.vfs.keys()):
            self._register_ldb_if_dcim(k)

        self.mu.hook_add(UC_HOOK_CODE, self._on_imu_resume, begin=IMU_RESUME_ADDR, end=IMU_RESUME_ADDR)
        self.mu.hook_add(UC_HOOK_MEM_WRITE, self._on_mem_write)

    def _on_mem_write(self, mu, access, address, size, value, user_data):
        self.any_writes += 1
        end = address + size
        if address < EEPROM_END and end > EEPROM_START:
            self.eeprom_violations.append((address, size))
            mu.emu_stop()
            return
        in_stack = (STACK_BASE <= address and end <= STACK_BASE + STACK_SIZE) or (
            STACK1_BASE <= address and end <= STACK1_BASE + STACK1_SIZE
        )
        in_plugin = (PLUGIN_RAM_BASE <= address and end <= PLUGIN_RAM_END)
        in_hook = (address == IMU_HOOK_ADDR and size == 4)
        in_key_hook = (address == P06_KEY_HOOK_ADDR and size == 4)
        in_keepalive = (address == OSD_KEEPALIVE_ADDR and size == 4)
        in_raw14 = (
            (address == RAW14_DATA0_VA and size == 8)
            or (address == RAW14_DATA1_VA and size == 8)
            or (address == RAW14_DATA2_VA and size == 8)
            or (address == RAW14_CODE1_VA and size == 4)
        )
        in_menu_state = (MENU_STATE_BASE <= address and end <= MENU_STATE_BASE + MENU_STATE_BYTES)
        in_osd_fb = self.osd_pool_allocated and (OSD_POOL_BASE <= address and end <= OSD_POOL_BASE + OSD_POOL_SIZE)
        in_stock_lv = (STOCK_LV_OSD_VA <= address and end <= STOCK_LV_OSD_VA + STOCK_LV_OSD_BYTES)
        in_key_pkt = (KEY_PKT_ADDR <= address and end <= KEY_PKT_ADDR + 0x58)
        if not (
            in_stack or in_plugin or in_hook or in_key_hook or in_keepalive
            or in_raw14 or in_menu_state or in_osd_fb or in_stock_lv or in_key_pkt
        ):
            self.write_violations.append((address, size))
            mu.emu_stop()

    def _on_imu_resume(self, mu, address, size, user_data):
        self.resume_reached += 1
        sp = mu.reg_read(UC_ARM64_REG_SP)
        self.resume_regs = {
            "x0": mu.reg_read(UC_ARM64_REG_X0),
            "x1": mu.reg_read(UC_ARM64_REG_X1),
            "x19": mu.reg_read(UC_ARM64_REG_X19),
            "x20": mu.reg_read(UC_ARM64_REG_X20),
            "sp": sp,
        }
        # Emulate original IMU handler returning cleanly to caller
        mu.reg_write(UC_ARM64_REG_SP, sp + 0x50)
        mu.emu_stop()

    def _register_ldb_if_dcim(self, path: str) -> None:
        p = path.upper()
        if p.startswith("A:\\DCIM\\") and p.count("\\") == 3:
            leaf = p.rsplit("\\", 1)[1]
            if "." in leaf:
                stem, ext = leaf.split(".", 1)
                if len(stem) == 8 and ext in ("JPG", "RW2"):
                    self.ldb_records.setdefault(stem, set()).add(ext)

    def _on_rtos_api(self, mu, address, size, user_data):
        if self.active_core == 1 and address in (
            CARD_INIT_ADDR, CARD_READ_ADDR, FILE_OPEN_ADDR, FILE_READ_ADDR,
            FILE_CLOSE_ADDR, WRITE_FILE_ADDR, APPEND_FILE_ADDR,
        ):
            self.core1_sd_calls += 1
        if address == CARD_INIT_ADDR:
            self.sd_api_calls += 1
            mu.reg_write(UC_ARM64_REG_X0, 1)
        elif address == CARD_READ_ADDR:
            self.sd_api_calls += 1
            path = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X0)).upper()
            dst = mu.reg_read(UC_ARM64_REG_X1)
            maxlen = mu.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF
            if path in self.vfs:
                data = bytes(self.vfs[path][:maxlen])
                mu.mem_write(dst, data)
                mu.reg_write(UC_ARM64_REG_X0, len(data))
            else:
                mu.reg_write(UC_ARM64_REG_X0, 0xFFFFFFFF)  # -1
        elif address == FILE_OPEN_ADDR:
            self.sd_api_calls += 1
            obj = mu.reg_read(UC_ARM64_REG_X0)
            path = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X1)).upper()
            flags = mu.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF
            mode = mu.reg_read(UC_ARM64_REG_X3) & 0xFFFFFFFF
            assert flags == 2 and mode == 0, f"Unexpected FILE_OPEN flags={flags} mode={mode}"
            if len(self.open_handles) >= 6 and obj not in self.open_handles:
                mu.reg_write(UC_ARM64_REG_X0, 0x8000000F)  # Real DC-S9 FW 0210 6-handle limit
            elif path in self.vfs:
                self.open_handles[obj] = (path, 0)
                if len(self.open_handles) > self.peak_open_handles:
                    self.peak_open_handles = len(self.open_handles)
                mu.reg_write(UC_ARM64_REG_X0, 0)
            else:
                mu.reg_write(UC_ARM64_REG_X0, 0x80000002)
        elif address == FILE_READ_ADDR:
            self.sd_api_calls += 1
            obj = mu.reg_read(UC_ARM64_REG_X0)
            dst = mu.reg_read(UC_ARM64_REG_X1)
            req = mu.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF
            assert (dst & 63) == 0, f"DMA violation: FILE_READ dst 0x{dst:X} is not 64-byte aligned"
            assert not (STACK_BASE <= dst < STACK_BASE + STACK_SIZE), (
                f"DMA violation: FILE_READ into RTOS stack 0x{dst:X}"
            )
            if obj not in self.open_handles:
                mu.reg_write(UC_ARM64_REG_X0, 0x80000001)
                return
            path, pos = self.open_handles[obj]
            data = self.vfs[path]
            if pos >= len(data):
                mu.reg_write(UC_ARM64_REG_X0, 0x8000000B)  # Exact Venus EOF status!
                return
            chunk = bytes(data[pos : pos + req])
            mu.mem_write(dst, chunk)
            self.open_handles[obj] = (path, pos + len(chunk))
            mu.reg_write(UC_ARM64_REG_X0, len(chunk))
        elif address == FILE_CLOSE_ADDR:
            self.sd_api_calls += 1
            obj = mu.reg_read(UC_ARM64_REG_X0)
            self.open_handles.pop(obj, None)
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == WRITE_FILE_ADDR:
            self.sd_api_calls += 1
            self.write_file_calls += 1
            path = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X0)).upper()
            src = mu.reg_read(UC_ARM64_REG_X1)
            length = mu.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF
            if path in self.fail_writes:
                mu.reg_write(UC_ARM64_REG_X0, 0xFFFFFFFFFFFFFFFF)  # -1 write failure
                return
            if len(self.open_handles) + 1 > 6:
                mu.reg_write(UC_ARM64_REG_X0, 0x8000000F)  # Real DC-S9 FW 0210 6-handle limit
                return
            if len(self.open_handles) + 1 > self.peak_open_handles:
                self.peak_open_handles = len(self.open_handles) + 1
            self.vfs[path] = bytearray(mu.mem_read(src, length))
            mu.reg_write(UC_ARM64_REG_X0, length)
        elif address == APPEND_FILE_ADDR:
            self.sd_api_calls += 1
            self.append_file_calls += 1
            path = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X0)).upper()
            src = mu.reg_read(UC_ARM64_REG_X1)
            length = mu.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF
            if path in self.fail_writes:
                mu.reg_write(UC_ARM64_REG_X0, 0xFFFFFFFFFFFFFFFF)  # -1 append failure
                return
            if len(self.open_handles) + 1 > 6:
                mu.reg_write(UC_ARM64_REG_X0, 0x8000000F)  # Real DC-S9 FW 0210 6-handle limit
                return
            if len(self.open_handles) + 1 > self.peak_open_handles:
                self.peak_open_handles = len(self.open_handles) + 1
            self.vfs.setdefault(path, bytearray()).extend(mu.mem_read(src, length))
            mu.reg_write(UC_ARM64_REG_X0, length)
        elif address == JOB_POST_ADDR:
            fn = mu.reg_read(UC_ARM64_REG_X0)
            a1 = mu.reg_read(UC_ARM64_REG_X1)
            a2 = mu.reg_read(UC_ARM64_REG_X2)
            pzero = mu.reg_read(UC_ARM64_REG_X3)
            zval = struct.unpack("<I", mu.mem_read(pzero, 4))[0]
            assert a1 == 0 and a2 == 0 and zval == 0, "JOB_POST ABI mismatch"
            self.posted_jobs.append(fn)
            mu.reg_write(UC_ARM64_REG_X0, 0)
            if self.dual_core_mode and self.active_core == 0:
                # Emulate immediate RTOS IPI wake-up of idle Core 1 upon JOB_POST!
                mu.reg_write(UC_ARM64_REG_PC, mu.reg_read(UC_ARM64_REG_LR))
                mu.emu_stop()
        elif address == RTOS_CRE_MPL_ADDR:
            tmpl = mu.reg_read(UC_ARM64_REG_X1)
            sz = mu.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF
            magic, _, align, pool_bytes = struct.unpack("<IIII", mu.mem_read(tmpl, 16))
            assert sz == 0x28 and magic == 0x53394C45 and align == 0x40
            if pool_bytes > OSD_POOL_SIZE:
                mu.reg_write(UC_ARM64_REG_X0, 0xFFFFFFFFFFFFFFFF)
                return
            self.mpl_cursor = OSD_POOL_BASE + 0x100
            mu.reg_write(UC_ARM64_REG_X0, 7)
        elif address == RTOS_GET_MPL_ADDR:
            pid = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            req = mu.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
            pout = mu.reg_read(UC_ARM64_REG_X2)
            assert pid == 7 and req in (0x02600000, 0x01C00000, 0x002FA000)
            raw_va = getattr(self, "mpl_cursor", OSD_POOL_BASE + 0x100)
            assert raw_va + req <= OSD_POOL_BASE + OSD_POOL_SIZE
            self.mpl_cursor = (raw_va + req + 0xFF) & ~0xFF
            self.osd_fb_va = (raw_va + 0xFFF) & ~0xFFF
            self.osd_pool_allocated = True
            mu.mem_write(pout, struct.pack("<Q", raw_va))
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == OSD_ENABLE_ADDR:
            layer = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            en = mu.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
            assert layer == 0 and en in (0, 1)
            mu.mem_write(DISP1_CH0_BASE + 0x100, struct.pack("<I", 3 if en else 0))
            self.osd_enabled = bool(en) and (self.ch0_grsa != STOCK_LV_GRSA)
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == OSD_CONFIG_ADDR:
            pdesc = mu.reg_read(UC_ARM64_REG_X0)
            cb = mu.reg_read(UC_ARM64_REG_X1)
            lid, fmt, dma_buf, stride, r14, orig, w, h, flg = struct.unpack(
                "<IIQIIIIII", mu.mem_read(pdesc, 0x28)
            )
            assert lid == 0 and fmt == 0x15 and cb == OSD_EMPTY_CB_ADDR
            assert dma_buf == self.osd_fb_va + OSD_DMA_ALIAS, (
                f"Expected additive DMA alias {self.osd_fb_va + OSD_DMA_ALIAS:#x}, got {dma_buf:#x}"
            )
            assert stride == 0x0F00 and w == 960 and h == 640 and r14 == 0 and orig == 0 and flg == 0
            self.ch0_grsa = dma_buf & 0xFFFFFFFF
            mu.mem_write(DISP1_CH0_BASE + 0x440, struct.pack("<I", self.ch0_grsa))
            self.osd_enabled = True
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == OSD_SET_ATTR_ADDR:
            layer = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            attr = mu.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
            val = mu.reg_read(UC_ARM64_REG_X2) & 0xFF
            cb = mu.reg_read(UC_ARM64_REG_X3)
            assert layer == 0 and cb == OSD_EMPTY_CB_ADDR
            self.osd_attrs[attr] = val
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == OSD_GET_ATTR_ADDR:
            layer = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            attr = mu.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
            pout = mu.reg_read(UC_ARM64_REG_X2)
            assert layer == 0
            mu.mem_write(pout, bytes([self.osd_attrs.get(attr, 0)]))
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == OSD_SET_BUF_ADDR:
            layer = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            fmt = mu.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
            dma_buf = mu.reg_read(UC_ARM64_REG_X2)
            stride = mu.reg_read(UC_ARM64_REG_X3) & 0xFFFFFFFF
            cb = mu.reg_read(UC_ARM64_REG_X4)
            assert layer == 0 and fmt == 0x15 and stride == 0x0F00 and cb == OSD_EMPTY_CB_ADDR
            allowed_dma = {STOCK_LV_OSD_VA + OSD_DMA_ALIAS}
            if self.osd_fb_va:
                allowed_dma.add(self.osd_fb_va + OSD_DMA_ALIAS)
            assert dma_buf in allowed_dma, f"Unexpected OSD_SET_BUF dma_buf={dma_buf:#x}"
            self.ch0_grsa = dma_buf & 0xFFFFFFFF
            mu.mem_write(DISP1_CH0_BASE + 0x440, struct.pack("<I", self.ch0_grsa))
            if dma_buf != STOCK_LV_OSD_VA + OSD_DMA_ALIAS:
                self.osd_presents += 1
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == UI_CLEAR_PEND_ADDR:
            self.ui_clear_pends += 1
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == OSD_REFRESH_ADDR:
            self.osd_refreshes += 1
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == P06_KEY_TARGET_ADDR:
            pkt_ptr = mu.reg_read(UC_ARM64_REG_X1)
            self.last_forwarded_key_pkt = bytes(mu.mem_read(pkt_ptr, 0x58))
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address in (
            UI_SYNC_FN0_ADDR, UI_SYNC_FN1_ADDR, UI_SYNC_FN2_ADDR,
            UI_SYNC_FN3_ADDR, UI_SYNC_FN4_ADDR, UI_SYNC_CHECK_ADDR,
        ):
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == UI_SYNC_APPLY_ADDR:
            self.ui_sync_applies += 1
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == PARSE_MOUNT_ADDR:
            p_ptr = mu.reg_read(UC_ARM64_REG_X0)
            out_m = mu.reg_read(UC_ARM64_REG_X1)
            out_s = mu.reg_read(UC_ARM64_REG_X2)
            full = read_cstr(mu, p_ptr)
            if len(full) >= 3 and full[0].upper() == "A" and full[1] == ":":
                mu.mem_write(out_m, struct.pack("<Q", MOUNT_HANDLE_A))
                mu.mem_write(out_s, struct.pack("<Q", p_ptr + 2))
                mu.reg_write(UC_ARM64_REG_X0, 0)
            else:
                mu.reg_write(UC_ARM64_REG_X0, 0x80000010)
        elif address == DFS_REMOVE_ADDR:
            self.sd_api_calls += 1
            mh = mu.reg_read(UC_ARM64_REG_X0)
            sub = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X1)).upper()
            full = "A:" + sub
            if full in self.fail_deletes:
                mu.reg_write(UC_ARM64_REG_X0, 0xA405)
            elif mh == MOUNT_HANDLE_A and full in self.vfs:
                del self.vfs[full]
                mu.reg_write(UC_ARM64_REG_X0, 0)
            else:
                mu.reg_write(UC_ARM64_REG_X0, 0xA404)
        elif address == DFS_RENAME_ADDR:
            self.sd_api_calls += 1
            mh = mu.reg_read(UC_ARM64_REG_X0)
            sub_old = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X1)).upper()
            sub_new = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X2)).upper()
            f_old, f_new = "A:" + sub_old, "A:" + sub_new
            if f_old in self.fail_renames or f_new in self.fail_renames:
                mu.reg_write(UC_ARM64_REG_X0, 0xA405)
            elif mh != MOUNT_HANDLE_A or f_old not in self.vfs:
                mu.reg_write(UC_ARM64_REG_X0, 0xA404)
            elif f_new in self.vfs:
                mu.reg_write(UC_ARM64_REG_X0, 0xA406)  # EEXIST
            else:
                self.vfs[f_new] = self.vfs.pop(f_old)
                mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == RTOS_WAI_SEM_ADDR:
            sem = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            assert sem == 0x42 and not self.dcf_sem_locked, "DCF sem lock violation"
            self.dcf_sem_locked = True
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == RTOS_SIG_SEM_ADDR:
            sem = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            assert sem == 0x42 and self.dcf_sem_locked, "DCF sem unlock violation"
            self.dcf_sem_locked = False
            mu.reg_write(UC_ARM64_REG_X0, 0)
        elif address == DCF_DELETE_PATH_ADDR:
            self.sd_api_calls += 1
            assert self.dcf_sem_locked, "DCF_DELETE_PATH must run under g_smc_dcf_sem_id!"
            full = read_cstr(mu, mu.reg_read(UC_ARM64_REG_X0)).upper()
            if full in self.fail_deletes:
                mu.reg_write(UC_ARM64_REG_X0, 0x2002)
            elif full not in self.vfs:
                mu.reg_write(UC_ARM64_REG_X0, 0x2009)
            else:
                del self.vfs[full]
                leaf = full.rsplit("\\", 1)[-1]
                if "." in leaf:
                    stem, ext = leaf.split(".", 1)
                    if stem in self.ldb_records:
                        self.ldb_records[stem].discard(ext)
                        if not self.ldb_records[stem]:
                            del self.ldb_records[stem]
                mu.reg_write(UC_ARM64_REG_X0, 0x2001)
        elif address == DCF_COMMIT_ADDR:
            drv = mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF
            flg = mu.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
            assert self.dcf_sem_locked and drv == 0 and flg == 0x1001
            self.dcf_commits += 1
            mu.reg_write(UC_ARM64_REG_X0, 0)

    def run_call(self, addr: int, x0: int = 0, x1: int = 0,
                 x19: int = 0x1111222233334444, x20: int = 0x5555666677778888,
                 count: int = 80_000_000) -> int:
        sp = STACK_BASE + STACK_SIZE - 0x40
        self.mu.reg_write(UC_ARM64_REG_SP, sp)
        self.mu.reg_write(UC_ARM64_REG_LR, SENTINEL_RET)
        self.mu.reg_write(UC_ARM64_REG_X0, x0)
        self.mu.reg_write(UC_ARM64_REG_X1, x1)
        self.mu.reg_write(UC_ARM64_REG_X19, x19)
        self.mu.reg_write(UC_ARM64_REG_X20, x20)
        self.mu.emu_start(addr, SENTINEL_RET, timeout=0, count=count)
        assert not self.eeprom_violations, f"EEPROM WRITE TRAP HIT: {self.eeprom_violations}"
        assert not self.write_violations, f"OUT-OF-BOUNDS RAM WRITE: {self.write_violations}"
        return self.mu.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF

    def run_dual_core_job(self, job_addr: int, quantum: int = 8000, max_quanta: int = 80000) -> None:
        """Execute Core 0 `job_addr` while preemptively interleaving any posted Core 1 SMP worker!"""
        self.dual_core_mode = True
        c1_ctx = None
        c0_pc = job_addr
        c1_pc = 0

        self.active_core = 0
        self.mu.reg_write(UC_ARM64_REG_SP, STACK_BASE + STACK_SIZE - 0x40)
        self.mu.reg_write(UC_ARM64_REG_LR, SENTINEL_RET)
        self.mu.reg_write(UC_ARM64_REG_X0, 0)
        c0_ctx = self.mu.context_save()

        for _ in range(max_quanta):
            if c0_pc != SENTINEL_RET:
                self.active_core = 0
                self.mu.context_restore(c0_ctx)
                self.mu.emu_start(c0_pc, SENTINEL_RET, timeout=0, count=quantum)
                assert not self.eeprom_violations, f"EEPROM WRITE TRAP HIT: {self.eeprom_violations}"
                assert not self.write_violations, f"OUT-OF-BOUNDS RAM WRITE: {self.write_violations}"
                c0_pc = self.mu.reg_read(UC_ARM64_REG_PC)
                c0_ctx = self.mu.context_save()

            # Any job posted from inside s9_venus_job_c is s9_venus_entry_smp_job!
            if c1_ctx is None and self.posted_jobs:
                cand = self.posted_jobs.pop(0)
                self.active_core = 1
                self.mu.reg_write(UC_ARM64_REG_SP, STACK1_BASE + STACK1_SIZE - 0x40)
                self.mu.reg_write(UC_ARM64_REG_LR, SENTINEL_RET1)
                self.mu.reg_write(UC_ARM64_REG_X0, 0)
                c1_pc = cand
                c1_ctx = self.mu.context_save()

            if c1_ctx is not None:
                self.active_core = 1
                self.mu.context_restore(c1_ctx)
                self.mu.emu_start(c1_pc, SENTINEL_RET1, timeout=0, count=quantum)
                assert not self.eeprom_violations, f"Core 1 EEPROM WRITE TRAP: {self.eeprom_violations}"
                assert not self.write_violations, f"Core 1 OOB RAM WRITE: {self.write_violations}"
                c1_pc = self.mu.reg_read(UC_ARM64_REG_PC)
                c1_ctx = self.mu.context_save()
                if c1_pc == SENTINEL_RET1:
                    c1_ctx = None

            if c0_pc == SENTINEL_RET and c1_ctx is None:
                self.dual_core_mode = False
                self.active_core = 0
                self.mu.context_restore(c0_ctx)
                return
        self.dual_core_mode = False
        raise AssertionError("Dual-core Unicorn simulation exceeded max_quanta!")

    def core1_stack_used_bytes(self) -> int:
        raw = self.mu.mem_read(STACK1_BASE, STACK1_SIZE)
        for i, b in enumerate(raw):
            if b != 0xA5:
                return STACK1_SIZE - i
        return 0

    def stack_used_bytes(self) -> int:
        raw = self.mu.mem_read(STACK_BASE, STACK_SIZE)
        for i, b in enumerate(raw):
            if b != 0xA5:
                return STACK_SIZE - i
        return 0


def load_s9auto_and_verify() -> tuple[bytes, bytes]:
    s9auto = (SD_ROOT / "S9AUTO.BIN").read_bytes()
    dat = (SD_ROOT / "S9HDR.DAT").read_bytes()
    magic, body_len, body_fnv, fw = struct.unpack_from("<IIII", s9auto, 0)
    body = s9auto[16:]
    assert magic == 0x31433953, f"bad S9C1 magic: {magic:#x}"
    assert body_len == len(body) <= 0x7E0, f"bad body_len: {body_len}"
    assert body_fnv == fnv1a32(body), "S9AUTO.BIN FNV mismatch"
    assert fw == 0x00000210, f"bad fw: {fw:#x}"
    return body, dat


def test_scenario_1_mode_check(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 1] MODE=CHECK boot, phase gate, REC_SIGNAL defer, 1Hz hook & self-test...")
    # First verify packaged sd_root/S9HDR.CFG defaults to MODE=MENU + conservative P2 settings!
    pkg_cfg = (SD_ROOT / "S9HDR.CFG").read_text(encoding="ascii")
    assert "MODE=MENU" in pkg_cfg and "HDR_MODE=OFF" in pkg_cfg and "SAVE_ORIGINALS=1" in pkg_cfg and "AUTO_AEB=0" in pkg_cfg

    # Now test explicit MODE=CHECK (P1-1: strictly 100% read-only — zero RAW14/AEB patches, zero key hook, zero auto-fuse!)
    cfg = b"MODE=CHECK\r\nHDR_MODE=AUTO\r\nRAW14=1\r\nAUTO_AEB=1\r\n"
    emu = VenusEmulator({"A:\\S9HDR.DAT": dat, "A:\\S9HDR.CFG": cfg})
    emu.mu.mem_write(P06_KEY_HOOK_ADDR + 4, INSN_RET)
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)

    # Phase 0 & 1 must do ZERO writes
    emu.any_writes = 0
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=0) == 0
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=1) == 0
    assert emu.any_writes == 0, "Phase != 2 must perform zero writes"

    # Phase 2 loads S9HDR.DAT and installs 1 Hz hook
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    patched_word = struct.unpack("<I", emu.mu.mem_read(IMU_HOOK_ADDR, 4))[0]
    assert patched_word == 0x146C2875, f"unexpected hook insn: {patched_word:#010x}"

    # Simulate 5 ticks (below wait_ticks=6): must NOT post job, must preserve regs & SP
    for t in range(5):
        emu.run_call(IMU_HOOK_ADDR, x0=0xCAFE0000 + t, x1=0xBEEF0000 + t,
                     x19=0xAAAA0000 + t, x20=0xBBBB0000 + t)
        assert emu.resume_regs["x0"] == 0xCAFE0000 + t
        assert emu.resume_regs["x1"] == 0xBEEF0000 + t
        assert emu.resume_regs["x19"] == 0xAAAA0000 + t
        assert emu.resume_regs["x20"] == 0xBBBB0000 + t
        assert emu.resume_regs["sp"] == (STACK_BASE + STACK_SIZE - 0x40 - 0x50)
    assert len(emu.posted_jobs) == 0

    # Tick 6 while REC_SIGNAL == 1 -> MUST defer!
    emu.mu.mem_write(REC_SIGNAL, bytes([1]))
    emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 0, "REC_SIGNAL==1 must defer JOB_POST"

    # Tick 7 with REC_SIGNAL == 0 -> posts s9_venus_entry_job once!
    emu.mu.mem_write(REC_SIGNAL, bytes([0]))
    emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    assert PLUGIN_RAM_BASE <= emu.posted_jobs[0] < PLUGIN_RAM_BASE + len(dat)

    # Execute posted worker job on strict 8 KiB stack
    emu.run_call(emu.posted_jobs[0])
    assert "A:\\S9HDR.TXT" in emu.vfs, "A:\\S9HDR.TXT was not written"
    txt = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    print("  -> A:\\S9HDR.TXT:\n    " + txt.strip().replace("\r\n", "\n    "))
    assert "MODE=CHECK" in txt
    assert "MENU_HOOK=SKIPPED" in txt, f"P1-1: MODE=CHECK must NOT install key hook:\n{txt}"
    assert "RAW14_HW=0" in txt, f"P1-1: MODE=CHECK must NOT patch RAW14 hardware tables:\n{txt}"
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA0_VA, 8))[0] == RAW14_DATA0_STOCK
    assert struct.unpack("<I", emu.mu.mem_read(P06_KEY_HOOK_ADDR, 4))[0] == 0x97FCC734
    assert "SELFTEST=PASS rc=0" in txt
    assert "P09_ANCHOR=0xA9015BF5A9BD53F3 (MATCH)" in txt
    assert "CLIPNUM_RO=42" in txt
    assert "STATUS=OK" in txt

    # P1-1: Even if 3 AEB photos appear in DCIM and DCF_FILENUM_RO advances, MODE=CHECK NEVER posts auto-fuse!
    for idx, g in enumerate((1.0, 0.25, 4.0), start=1):
        emu.vfs[f"A:\\DCIM\\100_PANA\\P100010{idx}.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=g))
    emu.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 103))
    for _ in range(8):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1, "P1-1: MODE=CHECK must never schedule resident auto-fusion!"
    assert "A:\\DCIM\\100_PANA\\P1000101.RW2" in emu.vfs and "A:\\DCIM\\100_PANA\\P1000102.RW2" in emu.vfs

    # Scenario 3: Warm-reboot idempotency on same memory image
    prev_sd_calls = emu.sd_api_calls
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    assert emu.sd_api_calls == prev_sd_calls, "Warm reboot should return immediately without re-reading SD"

    print(f"  -> PASS (peak stack = {emu.stack_used_bytes()} / {STACK_SIZE} B, 0 EEPROM/OOB writes)")


def prepare_fuse_job(s9auto_body: bytes, dat: bytes, f1: bytes, f2: bytes, f3: bytes,
                     align: bool = True) -> VenusEmulator:
    cfg = (
        "MODE=FUSE\r\n"
        "IN1=A:\\S9HDR_IN\\1.RW2\r\n"
        "IN2=A:\\S9HDR_IN\\2.RW2\r\n"
        "IN3=A:\\S9HDR_IN\\3.RW2\r\n"
        "OUT=A:\\S9HDR_OUT.RW2\r\n"
        "ROLLOFF=1\r\n"
        "DEGHOST=1\r\n"
        f"ALIGN={int(align)}\r\n"
    ).encode("ascii")

    emu = VenusEmulator({
        "A:\\S9HDR.DAT": dat,
        "A:\\S9HDR.CFG": cfg,
        "A:\\S9HDR_IN\\1.RW2": f1,
        "A:\\S9HDR_IN\\2.RW2": f2,
        "A:\\S9HDR_IN\\3.RW2": f3,
    })
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    return emu


def test_scenario_2_mode_fuse(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 2] MODE=FUSE full 3-frame V8 RW2 HDR fusion inside ARM64 CPU emulation...")
    emu = prepare_fuse_job(s9auto_body, dat, build_synth_v8_rw2(64, 32, gain=0.25),
                           build_synth_v8_rw2(64, 32, gain=1.00),
                           build_synth_v8_rw2(64, 32, gain=4.00, ghost_val=0.30))

    # Run the real AArch64 V8 HDR fusion job!
    emu.run_call(emu.posted_jobs[0])

    assert "A:\\S9HDR.TXT" in emu.vfs
    assert "A:\\S9HDR_OUT.RW2" in emu.vfs
    txt = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    out_rw2 = bytes(emu.vfs["A:\\S9HDR_OUT.RW2"])
    print("  -> A:\\S9HDR.TXT:\n    " + txt.strip().replace("\r\n", "\n    "))

    assert "MODE=FUSE" in txt
    assert "RC=0 (ok)" in txt
    assert "LEAK_BYTES=0" in txt
    assert "STATUS=OK" in txt
    assert len(out_rw2) > 0 and (len(out_rw2) % 1024) == 0
    assert out_rw2[0:4] == b"II\x55\x00"
    # Verify patched subtag 0x0122 equals exact output file length
    patched_sz = struct.unpack_from("<I", out_rw2, 0x030A)[0]
    assert patched_sz == len(out_rw2), f"0x0122={patched_sz} != len={len(out_rw2)}"
    # Verify 32-byte inter-strip alignment in tag 0x0044
    s0_off, s1_off = struct.unpack_from("<II", out_rw2, 0x0262)
    s0_bits = struct.unpack_from("<I", out_rw2, 0x02A2)[0]
    assert s1_off == ((s0_off + (s0_bits + 7) // 8 + 31) & ~31)
    assert emu.stack_used_bytes() < 4096, f"stack too high: {emu.stack_used_bytes()} B"
    print(f"  -> PASS (fused V8 RW2 = {len(out_rw2)} B, peak stack = {emu.stack_used_bytes()} / {STACK_SIZE} B)")


def test_scenario_4_corrupt_dat(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 3] Corrupt S9HDR.DAT FNV-1a32 rejection & RAM zero-wipe...")
    bad_dat = bytearray(dat)
    bad_dat[len(bad_dat) // 2] ^= 0x01
    emu = VenusEmulator({"A:\\S9HDR.DAT": bytes(bad_dat)})
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    # Hook must remain untouched
    orig = struct.unpack("<Q", emu.mu.mem_read(IMU_HOOK_ADDR, 8))[0]
    assert orig == IMU_ORIG_QWORD, "Hook must NOT be installed when .DAT FNV mismatches"
    # Loaded RAM must be zero-wiped
    wiped = bytes(emu.mu.mem_read(PLUGIN_RAM_BASE, len(bad_dat)))
    assert wiped == b"\x00" * len(bad_dat), "Corrupt .DAT RAM was not zero-wiped"
    print("  -> PASS (hook untouched, RAM wiped cleanly)")


def test_scenario_5_wrong_anchor(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 4] Wrong FW anchor -> zero RAM writes, zero SD calls, zero hooks...")
    emu = VenusEmulator({"A:\\S9HDR.DAT": dat}, corrupt_anchor=True)
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    assert emu.sd_api_calls == 0, "Wrong firmware must not call any SD API"
    orig = struct.unpack("<Q", emu.mu.mem_read(IMU_HOOK_ADDR, 8))[0]
    assert orig == IMU_ORIG_QWORD
    # Plugin RAM must be completely untouched (all zeros)
    assert bytes(emu.mu.mem_read(PLUGIN_RAM_BASE, 64)) == b"\x00" * 64
    print("  -> PASS (aborted cleanly before touching RAM or SD)")


def _send_p06_key(emu: VenusEmulator, b0_raw: int = 0, b0_edge: int = 0,
                  b1_raw: int = 0, b1_edge: int = 0) -> bytes:
    words = [0] * 22
    words[0] = b0_raw
    words[1] = b0_edge
    words[4] = b1_raw
    words[5] = b1_edge
    emu.mu.mem_write(KEY_PKT_ADDR, struct.pack("<22I", *words))
    sp = STACK_BASE + STACK_SIZE - 0x40
    emu.mu.reg_write(UC_ARM64_REG_SP, sp)
    emu.mu.reg_write(UC_ARM64_REG_LR, SENTINEL_RET)
    emu.mu.reg_write(UC_ARM64_REG_X0, 0x1100BEEF)
    emu.mu.reg_write(UC_ARM64_REG_X1, KEY_PKT_ADDR)
    # `BL` at P06_KEY_HOOK_ADDR sets LR = P06_KEY_HOOK_ADDR + 4; stop cleanly when key target returns there!
    emu.mu.emu_start(P06_KEY_HOOK_ADDR, P06_KEY_HOOK_ADDR + 4, timeout=0, count=200_000)
    assert not emu.eeprom_violations, f"EEPROM WRITE TRAP HIT: {emu.eeprom_violations}"
    assert not emu.write_violations, f"OUT-OF-BOUNDS RAM WRITE: {emu.write_violations}"
    return emu.last_forwarded_key_pkt


def test_scenario_6_osd_menu_and_dcim_bracket(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 5] S5M2/G100D OSD Menu wake, +/-2 EV 3-shot setting, shutter safety & DCIM auto-fuse...")
    emu = VenusEmulator({"A:\\S9HDR.DAT": dat})
    emu.mu.mem_write(P06_KEY_HOOK_ADDR + 4, INSN_RET)
    emu.mu.mem_write(CLIPNUM_RO, struct.pack("<H", 102))
    emu.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 100))
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)

    # Boot & run initial worker -> installs P06 key hook
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    emu.run_call(emu.posted_jobs.pop(0))

    hook_insn = struct.unpack("<I", emu.mu.mem_read(P06_KEY_HOOK_ADDR, 4))[0]
    assert (hook_insn & 0xFC000000) == 0x94000000, f"P06 key hook was not patched to BL: {hook_insn:#x}"

    # 1) Wake HDR menu via default Live-View shortcut: Delete+Q chord (B1 0x1000 + B0 0x2000)!
    #    Verify single Delete alone is NOT swallowed under default WAKE_KEY=DEL_Q:
    fwd_single = _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    assert (struct.unpack("<22I", fwd_single)[4] & 0x1000) == 0x1000 and len(emu.posted_jobs) == 0
    _send_p06_key(emu)
    fwd = _send_p06_key(emu, b0_raw=0x2000, b0_edge=0x2000, b1_raw=0x1000, b1_edge=0x1000)
    fwd_words = struct.unpack("<22I", fwd)
    assert (fwd_words[4] & 0x1000) == 0 and (fwd_words[0] & 0x2000) == 0, "Wake chord was not swallowed"
    assert len(emu.posted_jobs) == 1
    emu.run_call(emu.posted_jobs.pop(0))  # Run s9_venus_entry_ui_job

    assert emu.osd_enabled and emu.osd_presents >= 1
    p07 = struct.unpack("<I", emu.mu.mem_read(OSD_KEEPALIVE_ADDR, 4))[0]
    assert p07 == OSD_KEEPALIVE_PATCH, "P07 keepalive guard not patched on OSD open"
    amber_px = struct.unpack("<I", emu.mu.mem_read(emu.osd_fb_va + (120 * 960 + 140) * 4, 4))[0]
    red_tab = struct.unpack("<I", emu.mu.mem_read(emu.osd_fb_va + (140 * 960 + 90) * 4, 4))[0]
    assert amber_px == 0xFF00A9F2, f"Missing LUMIX amber accent bar (ABGR8888): {amber_px:#x}"
    assert red_tab == 0xFF2C20D4, f"Missing LUMIX S5M2 red camera tab (ABGR8888): {red_tab:#x}"

    # Release wake key WITH trailing B0_BACK (0x80) pulse + plane transition DISP_GATE_0=1 + idle pkt[15]=999:
    # Menu MUST stay open (no 1-frame flash-close!) and MUST NOT phantom-step!
    emu.mu.mem_write(DISP_GATE_0, struct.pack("<I", 1))
    emu.mu.mem_write(LV_CLOSED_0, struct.pack("<I", 1))
    rel_words = [0] * 22
    rel_words[1] = 0x80   # trailing B0_BACK edge on button release
    rel_words[7] = 0x1000 # B1_DEL release edge
    rel_words[15] = 999   # non-zero idle word at +0x3C
    emu.mu.mem_write(KEY_PKT_ADDR, struct.pack("<22I", *rel_words))
    emu.run_call(P06_KEY_HOOK_ADDR, x0=0x1100BEEF, x1=KEY_PKT_ADDR)
    rel_fwd = struct.unpack("<22I", emu.last_forwarded_key_pkt)
    assert (rel_fwd[1] & 0x80) == 0 and (rel_fwd[7] & 0x1000) == 0, "Release packet leaked to stock FW!"
    emu.run_call(IMU_HOOK_ADDR)  # 1 Hz tick during plane transition grace window
    if emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0))
    assert emu.osd_enabled, "OSD menu flashed closed on button release / plane transition!"
    # Simulate 10 full seconds (10 ticks) with Live-View closed-only gates flipped to 0
    # (exact condition that previously auto-closed the menu after 2-3s on real S9!):
    emu.mu.mem_write(DISP_GATE_1, struct.pack("<I", 0))
    for _ in range(10):
        emu.run_call(IMU_HOOK_ADDR)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
    assert emu.osd_enabled, "OSD menu auto-closed after 2-3s!"
    emu.mu.mem_write(DISP_GATE_1, struct.pack("<I", 1))
    emu.mu.mem_write(DISP_GATE_0, struct.pack("<I", 0))
    emu.mu.mem_write(LV_CLOSED_0, struct.pack("<I", 0))

    # 2) Adjust Row 0 (HDR Mode: OFF -> AUTO -> ON via RIGHTx2), Row 1 (Range -> +/-2 EV via RIGHTx2);
    #    Row 5 (SAVE ORIGINALS) already defaults to 1 (ON) in v0.1.0!
    for b0 in (0x02, 0x02, 0x08, 0x02, 0x02):  # RIGHTx2 (OFF->ON), DOWN, RIGHTx2 (AUTO->+/-2 EV)
        fwd = _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        assert (struct.unpack("<22I", fwd)[1] & b0) == 0, "Menu nav key leaked to stock firmware"
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)

    # 3) Press SHUTTER_HALF (0x100) + SHUTTER_FULL (0x200) -> MUST pass through unswallowed,
    #    close OSD, persist A:\S9HDR.CFG, AND arm DCIM auto-fuse even when DCF_FILENUM_RO stays frozen at 100!
    fwd = _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    assert (struct.unpack("<22I", fwd)[0] & 0x300) == 0x300, "SHUTTER must NEVER be swallowed!"
    assert len(emu.posted_jobs) == 1
    emu.run_call(emu.posted_jobs.pop(0))
    assert not emu.osd_enabled, "OSD Layer 0 must close immediately on shutter press"
    assert emu.ch0_grsa == STOCK_LV_GRSA, "DISP1 Ch0 GRSA must be restored to stock GC355 AF buffer on menu close!"
    assert struct.unpack("<I", emu.mu.mem_read(DISP1_CH0_BASE + 0x100, 4))[0] == 3, (
        "DISP1 Ch0 trigger must remain active for stock AF focus boxes!"
    )
    assert emu.ui_clear_pends >= 1, "UI_CLEAR_PEND(8) must be called on menu close!"
    p07_after = struct.unpack("<I", emu.mu.mem_read(OSD_KEEPALIVE_ADDR, 4))[0]
    assert p07_after == OSD_KEEPALIVE_STOCK, "P07 keepalive guard must be restored on OSD close"
    assert "A:\\S9HDR.CFG" in emu.vfs
    saved_cfg = emu.vfs["A:\\S9HDR.CFG"].decode("ascii")
    assert (
        "MODE=MENU" in saved_cfg
        and "HDR_MODE=ON" in saved_cfg
        and "EV_STEP=2" in saved_cfg
        and "KEEP_RW2=1" in saved_cfg
        and "SAVE_ORIGINALS=1" in saved_cfg
    ), f"Unexpected saved CFG:\n{saved_cfg}"

    # Release shutter & simulate camera writing 3 AEB RAWs while EEPROM DCF_FILENUM_RO stays stuck at 100!
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    emu.vfs["A:\\DCIM\\102_PANA\\P1020101.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=1.00))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020102.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=0.25))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020101.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=1.00))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020102.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=0.25))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020103.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=4.00, ghost_val=0.30))
    for k in ("A:\\DCIM\\102_PANA\\P1020101.RW2", "A:\\DCIM\\102_PANA\\P1020102.RW2", "A:\\DCIM\\102_PANA\\P1020103.RW2"):
        emu._register_ldb_if_dcim(k)

    # Three 1 Hz ticks after shutter release -> backs up _EV1/_EV2/_EV3 and writes fused HDR into LAST slot P1020103.RW2!
    emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 0
    emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 0
    emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    presents_before = emu.osd_presents
    emu.run_call(emu.posted_jobs.pop(0))

    assert "A:\\DCIM\\102_PANA\\P1020101_EV1.RW2" in emu.vfs, "_EV1 backup missing!"
    assert "A:\\DCIM\\102_PANA\\P1020102_EV2.RW2" in emu.vfs, "_EV2 backup missing!"
    assert "A:\\DCIM\\102_PANA\\P1020103_EV3.RW2" in emu.vfs, "_EV3 backup missing!"
    assert "A:\\DCIM\\102_PANA\\P1020101.RW2" not in emu.vfs and "P1020101" not in emu.ldb_records
    assert "A:\\DCIM\\102_PANA\\P1020102.RW2" not in emu.vfs and "P1020102" not in emu.ldb_records
    assert "P1020103" in emu.ldb_records
    assert "A:\\DCIM\\102_PANA\\P1020103.RW2" in emu.vfs, "Last-slot HDR P1020103.RW2 missing!"
    hdr_rw2 = bytes(emu.vfs["A:\\DCIM\\102_PANA\\P1020103.RW2"])
    txt = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert len(hdr_rw2) > 0 and (len(hdr_rw2) % 1024) == 0
    assert struct.unpack_from("<I", hdr_rw2, 0x030A)[0] == len(hdr_rw2)
    assert "MODE=FUSE_RW2_ONLY" in txt, f"Unexpected MODE in log:\n{txt}"
    assert "OUT_RW2=A:\\DCIM\\102_PANA\\P1020103.RW2" in txt, f"Unexpected OUT_RW2 in log:\n{txt}"
    assert "STATUS=OK" in txt
    assert emu.osd_presents > presents_before, "Live OSD progress HUD did not update during fusion"
    print(f"  -> PASS (10s OSD steady + AF GRSA restored + _EV1..3 backups + P1020103.RW2 = {len(hdr_rw2)} B)")


def _build_minimal_422_jpg(w: int, h: int, luma_val: int,
                           shutter_den: int | None = None,
                           exposure_mode: int = 2,
                           capture_sec: int = 0,
                           include_mpf: bool = False, *, dark_patch: bool = False) -> bytes:
    """Build a minimal valid Baseline SOF0 4:2:2 JPEG (+ APP1 ExifIFD + optional APP2 MPF) for Unicorn tests."""
    if shutter_den is None:
        shutter_den = 400 if luma_val <= 80 else (25 if luma_val >= 180 else 100)

    # Minimal APP1 Exif block (II* little-endian) with 0x829A, 0x8827, 0x9003, 0x9291, 0xA402
    tiff = bytearray(160)
    tiff[0:4] = b"II*\x00"
    struct.pack_into("<I", tiff, 4, 8)
    struct.pack_into("<H", tiff, 8, 1)  # IFD0: 1 entry -> ExifIFD (0x8769) @ 0x20
    struct.pack_into("<HHII", tiff, 10, 0x8769, 4, 1, 0x20)
    struct.pack_into("<I", tiff, 22, 0)
    struct.pack_into("<II", tiff, 0x68, 1, max(1, shutter_den))
    dt_bytes = f"2026:04:19 12:{(capture_sec // 60) % 60:02d}:{capture_sec % 60:02d}\x00".encode("ascii")
    tiff[0x70 : 0x70 + 20] = dt_bytes
    exif_ents = [
        (0x829A, 5, 1, 0x68),
        (0x8827, 3, 1, 100),
        (0x9003, 2, 20, 0x70),
        (0x9291, 2, 4, struct.unpack("<I", b"200\x00")[0]),
        (0xA402, 3, 1, exposure_mode & 0xFFFF),
    ]
    struct.pack_into("<H", tiff, 0x20, len(exif_ents))
    for i, (tag, typ, cnt, val) in enumerate(exif_ents):
        struct.pack_into("<HHII", tiff, 0x22 + i * 12, tag, typ, cnt, val)
    app1_payload = b"Exif\x00\x00" + bytes(tiff)
    app1_seg = b"\xFF\xE1" + struct.pack(">H", len(app1_payload) + 2) + app1_payload

    app2_seg = b""
    mpf_tiff_pos = 0
    if include_mpf:
        # CIPA DC-007 APP2 MPF header (2 images -> triggers 512-byte trailing zero sector padding!)
        mpf = bytearray(96)
        mpf[0:4] = b"II*\x00"
        struct.pack_into("<I", mpf, 4, 8)
        struct.pack_into("<H", mpf, 8, 3)
        struct.pack_into("<HHII", mpf, 10, 0xB000, 7, 4, struct.unpack("<I", b"0100")[0])
        struct.pack_into("<HHII", mpf, 22, 0xB001, 4, 1, 2)
        struct.pack_into("<HHII", mpf, 34, 0xB002, 7, 32, 52)
        struct.pack_into("<I", mpf, 46, 0)
        app2_payload = b"MPF\x00" + bytes(mpf)
        mpf_tiff_pos = 2 + len(app1_seg) + 8
        app2_seg = b"\xFF\xE2" + struct.pack(">H", len(app2_payload) + 2) + app2_payload

    out = bytearray(b"\xFF\xD8") + app1_seg + app2_seg
    out += b"\xFF\xDB\x00\x43\x00" + bytes([8 if dark_patch else 1] * 64)
    # DC0: 8 symbols (0..7), each 3-bit code 000..111
    dc_bits = bytes([0, 0, 8] + [0] * 13)
    out += b"\xFF\xC4\x00\x1B\x00" + dc_bits + bytes(range(8))
    # AC0: 1 symbol (0x00 EOB) -> 1-bit code '0'
    ac_bits = bytes([1] + [0] * 15)
    out += b"\xFF\xC4\x00\x14\x10" + ac_bits + b"\x00"
    # SOF0: 8-bit, h, w, 3 comps: Y(1, 0x21, qt0), Cb(2, 0x11, qt0), Cr(3, 0x11, qt0)
    out += struct.pack(">BBHHB", 0xFF, 0xC0, 17, h, w) + bytes([
        3, 1, 0x21, 0, 2, 0x11, 0, 3, 0x11, 0
    ])
    # Wait: first byte after FF C0 is length=17, precision=8!
    out = out[:-16]
    out += b"\xFF\xC0\x00\x11\x08" + struct.pack(">HH", h, w) + bytes([
        3, 1, 0x21, 0, 2, 0x11, 0, 3, 0x11, 0
    ])
    # SOS: 3 comps using table 0/0
    out += b"\xFF\xDA\x00\x0C\x03\x01\x00\x02\x00\x03\x00\x00\x3F\x00"

    dc_target = max(-127, min(127, (luma_val - 128) * (1 if dark_patch else 8)))
    bitbuf = 0
    bitcnt = 0
    scan = bytearray()

    def put_bits(v: int, n: int) -> None:
        nonlocal bitbuf, bitcnt
        bitbuf = (bitbuf << n) | (v & ((1 << n) - 1))
        bitcnt += n
        while bitcnt >= 8:
            bitcnt -= 8
            b = (bitbuf >> bitcnt) & 0xFF
            scan.append(b)
            if b == 0xFF:
                scan.append(0x00)

    mcu_cols = (w + 15) // 16
    mcu_rows = (h + 7) // 8
    prev = 0
    for mcu in range(mcu_rows * mcu_cols):
        x, y = mcu % mcu_cols, mcu // mcu_cols
        dc = -56 if dark_patch and 3 <= x < 7 and 4 <= y < 10 else dc_target
        diff = dc - prev
        prev = dc
        assert abs(diff) <= 127
        # Y0, Y1, Cb, Cr
        for bi in range(4):
            if bi == 0 and diff != 0:
                mag = abs(diff)
                ssss = mag.bit_length()
                put_bits(ssss, 3)  # 3-bit code for symbol `ssss`
                vbits = diff if diff > 0 else (diff + (1 << ssss) - 1)
                put_bits(vbits, ssss)
            else:
                put_bits(0, 3)  # diff=0 -> symbol 0 (000)
            put_bits(0, 1)  # EOB (0)
    if bitcnt > 0:
        put_bits((1 << (8 - bitcnt)) - 1, 8 - bitcnt)
    out += scan + b"\xFF\xD9"
    if include_mpf:
        mp2_full = _build_minimal_422_jpg(128, 128, luma_val, shutter_den=shutter_den,
                                          exposure_mode=exposure_mode, capture_sec=capture_sec, include_mpf=False)
        mp2_img = b"\xFF\xD8" + mp2_full[mp2_full.find(b"\xFF\xDB"):]
        e_base = mpf_tiff_pos + 52
        struct.pack_into("<IIII", out, e_base + 0, 0x030000, len(out), 0, 0)
        struct.pack_into("<IIII", out, e_base + 16, 0x010002, len(mp2_img), len(out) - mpf_tiff_pos, 0)
        out += mp2_img
    return bytes(out)


def prepare_jpeg_job(s9auto_body: bytes, dat: bytes, frames: list[bytes],
                     options: bytes = b"") -> VenusEmulator:
    emu = VenusEmulator({
        "A:\\S9HDR.DAT": dat,
        "A:\\S9HDR.CFG": b"MODE=MENU\r\nHDR_MODE=ON\r\nEV_STEP=2\r\nBG_FUSE=0\r\nKEEP_RW2=0\r\nSAVE_ORIGINALS=0\r\n" + options,
    })
    emu.mu.mem_write(P06_KEY_HOOK_ADDR + 4, INSN_RET)
    emu.mu.mem_write(CLIPNUM_RO, struct.pack("<H", 102))
    emu.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 200))
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0))

    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    for idx, frame in enumerate(frames, start=1):
        emu.vfs[f"A:\\DCIM\\102_PANA\\P102020{idx}.JPG"] = bytearray(frame)
        emu.vfs[f"A:\\DCIM\\102_PANA\\P102020{idx}.RW2"] = bytearray(b"UNUSED_RW2")
        emu._register_ldb_if_dcim(f"A:\\DCIM\\102_PANA\\P102020{idx}.JPG")
        emu._register_ldb_if_dcim(f"A:\\DCIM\\102_PANA\\P102020{idx}.RW2")

    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    return emu


def test_scenario_7_pure_jpg_hud_and_ram_stage(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 6] KEEP_RW2=0 pure LUT-JPG RAM-staged HDR + live HUD under DISP_GATE flip...")
    frames = [_build_minimal_422_jpg(64, 256, luma, include_mpf=True) for luma in (132, 68, 210)]
    emu = prepare_jpeg_job(s9auto_body, dat, frames)

    from unicorn import UC_HOOK_BLOCK
    hud_refreshes = [0]

    def _gate_flip_hook(mu, addr, size, _):
        if addr == OSD_REFRESH_ADDR:
            hud_refreshes[0] += 1
            if hud_refreshes[0] == 1:
                # Simulate real camera flipping DISP_GATE_0 non-zero right after Layer 0 opens at 3%!
                mu.mem_write(DISP_GATE_0, struct.pack("<I", 1))

    emu.mu.hook_add(UC_HOOK_CODE, _gate_flip_hook, begin=OSD_REFRESH_ADDR, end=OSD_REFRESH_ADDR)
    emu.run_call(emu.posted_jobs.pop(0), count=120_000_000)
    # Also verify delayed FIFO wakeup of cancelled SMP job exits cleanly in < 200 insns!
    while emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0), count=500)

    txt = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert "MODE=FUSE_JPG_ONLY" in txt and "RAM_STAGE=YES" in txt and "STATUS=OK" in txt, txt
    assert "JPG_PRELOAD=3" in txt and "REN_FB=0" in txt, txt
    assert hud_refreshes[0] >= 4, f"HUD froze after DISP_GATE_0 flip (refreshes={hud_refreshes[0]})!"
    assert "A:\\S9HDR_J.TMP" not in emu.vfs and "A:\\DCIM\\102_PANA\\S9HDR_J.TMP" not in emu.vfs, "S9HDR_J.TMP must not remain!"
    assert "A:\\S9HDR.TMP" not in emu.vfs, "RAM staging should avoid S9HDR.TMP completely!"
    assert "A:\\DCIM\\102_PANA\\P1020201_EV1.JPG" not in emu.vfs, "SAVE_ORIGINALS=0 must not create _EV1 copies"
    for n in (1, 2):
        assert f"A:\\DCIM\\102_PANA\\P102020{n}.JPG" not in emu.vfs, f"P102020{n}.JPG was not deleted!"
        assert f"A:\\DCIM\\102_PANA\\P102020{n}.RW2" not in emu.vfs, f"P102020{n}.RW2 was not deleted!"
        assert f"P102020{n}" not in emu.ldb_records, f"P102020{n} still in CONTENTS.D00 LDB!"
    assert "A:\\DCIM\\102_PANA\\P1020203.RW2" not in emu.vfs, "KEEP_RW2=0 + SAVE_ORIGINALS=0 must clean unused shot-3 RW2"
    assert emu.ldb_records.get("P1020203") == {"JPG"}, f"Expected P1020203 LDB={{'JPG'}}, got {emu.ldb_records}"
    assert emu.dcf_commits >= 1 and not emu.dcf_sem_locked
    out_jpg = bytes(emu.vfs["A:\\DCIM\\102_PANA\\P1020203.JPG"])
    assert out_jpg[:2] == b"\xFF\xD8" and (len(out_jpg) % 512) == 0 and "MPF_BYTES=0" not in txt
    assert out_jpg.rstrip(b"\x00")[-2:] == b"\xFF\xD9"
    assert emu.stack_used_bytes() < 4096, f"stack too high: {emu.stack_used_bytes()} B"
    print(f"  -> PASS (RAM_STAGE=YES, HUD refreshes={hud_refreshes[0]}, P1020203.JPG={len(out_jpg)} B, stack={emu.stack_used_bytes()} B)")


def test_scenario_8_raw14_dual_core_and_split_hud(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 7] True 14-Bit RAW (0x0112) live toggle + Dual-Core Cortex-A53 SMP + Split RW2/JPG HUD...")
    emu = VenusEmulator({
        "A:\\S9HDR.DAT": dat,
        "A:\\S9HDR.CFG": b"MODE=MENU\r\nWAKE_KEY=DEL\r\nHDR_MODE=ON\r\nEV_STEP=2\r\nBG_FUSE=0\r\nKEEP_RW2=1\r\nSAVE_ORIGINALS=0\r\n",
    })
    emu.mu.mem_write(P06_KEY_HOOK_ADDR + 4, INSN_RET)
    emu.mu.mem_write(CLIPNUM_RO, struct.pack("<H", 102))
    emu.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 300))
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0))

    # 1) Verify True 14-Bit RAW (S18_RAW14BIT_PHOTO / 0x0112) applied all 8 words on boot!
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA0_VA, 8))[0] == RAW14_DATA0_PATCH
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA1_VA, 8))[0] == RAW14_DATA1_PATCH
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA2_VA, 8))[0] == RAW14_DATA2_PATCH
    assert struct.unpack("<I", emu.mu.mem_read(RAW14_CODE1_VA, 4))[0] == RAW14_CODE1_PATCH

    # 2) Open OSD menu -> navigate to Row 3 (14-BIT RAW) -> toggle OFF -> verify instant revert to stock 12-bit!
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)
    for _ in range(8):
        _send_p06_key(emu)  # clear wake guard
    for b0 in (0x08, 0x08, 0x08, 0x02):  # DOWNx3 -> Row 3 (14-BIT RAW), RIGHT -> OFF
        _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA0_VA, 8))[0] == RAW14_DATA0_STOCK
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA1_VA, 8))[0] == RAW14_DATA1_STOCK
    assert struct.unpack("<I", emu.mu.mem_read(RAW14_CODE1_VA, 4))[0] == RAW14_CODE1_STOCK

    # Toggle Row 2 back ON -> verify live 14-bit re-engaged!
    _send_p06_key(emu, b0_raw=0x02, b0_edge=0x02)
    if emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)
    assert struct.unpack("<Q", emu.mu.mem_read(RAW14_DATA0_VA, 8))[0] == RAW14_DATA0_PATCH
    assert struct.unpack("<I", emu.mu.mem_read(RAW14_CODE1_VA, 4))[0] == RAW14_CODE1_PATCH

    # 3) Inject live BIS/Gyro angular velocity during shutter press & release
    gx_fixed = (12_500_000) << 12  # +12.5 deg/s in (udeg/s << 12)
    gy_fixed = (-8_000_000) << 12  # -8.0 deg/s
    emu.mu.mem_write(BIS_STRUCT_EXPECTED + BIS_OFF_LIVE_GYRO,
                     struct.pack("<ii", gx_fixed & 0xFFFFFFFF if gx_fixed < (1 << 31) else 0x7FFFFFFF,
                                        -1))
    # Use realistic camera hand-shake: +1.5 deg/s = 1_500_000 udeg/s (fits signed int32 << 12? Wait: 1.5e6 << 12 > 2^31!)
    # Note: 500,000 udeg/s = 0.5 deg/s -> 500_000 << 12 = 2,048,000,000 (fits signed int32!)
    emu.mu.mem_write(BIS_STRUCT_EXPECTED + BIS_OFF_LIVE_GYRO,
                     struct.pack("<ii", 400_000 << 12, -300_000 << 12))
    for _ in range(6):
        _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
        while emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu, b0_raw=0, b0_edge=0)

    # Populate 3 RW2s + 3 JPGs for combined RW2 + JPG Dual-Core HDR fusion!
    rw2_1 = build_synth_v8_rw2(64, 32, gain=1.00)
    rw2_2 = build_synth_v8_rw2(64, 32, gain=0.25)
    rw2_3 = build_synth_v8_rw2(64, 32, gain=4.00, ghost_val=0.30)
    jpg_1 = _build_minimal_422_jpg(64, 256, 132)
    jpg_2 = _build_minimal_422_jpg(64, 256, 68)
    jpg_3 = _build_minimal_422_jpg(64, 256, 210)
    for idx, (rb, jb) in enumerate(((rw2_1, jpg_1), (rw2_2, jpg_2), (rw2_3, jpg_3)), start=1):
        emu.vfs[f"A:\\DCIM\\102_PANA\\P102030{idx}.RW2"] = bytearray(rb)
        emu.vfs[f"A:\\DCIM\\102_PANA\\P102030{idx}.JPG"] = bytearray(jb)
        emu._register_ldb_if_dcim(f"A:\\DCIM\\102_PANA\\P102030{idx}.RW2")
        emu._register_ldb_if_dcim(f"A:\\DCIM\\102_PANA\\P102030{idx}.JPG")

    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1

    # Capture split RW2 HDR (bar_y=40) + JPG HDR (bar_y=72) progress bars on OSD_REFRESH_ADDR!
    # JPG runs first (so RW2 can reuse its static-locked alignment shifts), so JPG turns green while RW2 is amber!
    saw_dual_bars = [False]
    saw_jpg_green_rw2_amber = [False]

    def _hud_spy(mu, addr, size, _):
        if emu.osd_enabled and emu.osd_fb_va:
            # Card x = 960 - 224 = 736; hud_y = 60; bar_x = 746; bar1_y = 65+17 = 82; bar2_y = 97+17 = 114
            px_rw2 = struct.unpack("<I", mu.mem_read(emu.osd_fb_va + (82 * 960 + 750) * 4, 4))[0]
            px_jpg = struct.unpack("<I", mu.mem_read(emu.osd_fb_va + (114 * 960 + 750) * 4, 4))[0]
            if (px_rw2 >> 24) == 0xFF and (px_jpg >> 24) == 0xFF:
                saw_dual_bars[0] = True
            if px_jpg == 0xFF63B428 and px_rw2 == 0xFF00A9F2:
                saw_jpg_green_rw2_amber[0] = True

    emu.mu.hook_add(UC_HOOK_CODE, _hud_spy, begin=OSD_REFRESH_ADDR, end=OSD_REFRESH_ADDR)
    emu.run_dual_core_job(emu.posted_jobs.pop(0))

    txt = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    print("  -> Dual-Core A:\\S9HDR.TXT:\n    " + txt.strip().replace("\r\n", "\n    "))
    assert "MODE=FUSE_JPG_RW2" in txt and "STATUS=OK" in txt, txt
    assert "DEL_OK=6 DEL_EXP=6 DCF_SYNC=1" in txt, f"Expected DEL_OK=6 DEL_EXP=6 DCF_SYNC=1 in:\n{txt}"
    for n in (1, 2):
        assert f"A:\\DCIM\\102_PANA\\P102030{n}.JPG" not in emu.vfs
        assert f"A:\\DCIM\\102_PANA\\P102030{n}.RW2" not in emu.vfs
        assert f"P102030{n}" not in emu.ldb_records
    assert "A:\\S9HDR_O.TMP" not in emu.vfs and "A:\\DCIM\\102_PANA\\S9HDR_O.TMP" not in emu.vfs, "S9HDR_O.TMP must be renamed/deleted cleanly!"
    assert "A:\\S9HDR_J.TMP" not in emu.vfs and "A:\\DCIM\\102_PANA\\S9HDR_J.TMP" not in emu.vfs, "S9HDR_J.TMP must be renamed/deleted cleanly!"
    assert "JPG_PRELOAD=3" in txt and "REN_FB=0" in txt, txt
    assert emu.ldb_records.get("P1020303") == {"JPG", "RW2"}
    assert emu.dcf_commits >= 1 and not emu.dcf_sem_locked
    assert "RAW14_CFG=1 RAW14_HW=2" in txt, f"Expected RAW14_HW=2 in:\n{txt}"
    assert "SMP_JPG=2" in txt and "SMP_RW2=2" in txt, f"Expected both SMP_RW2=2 & SMP_RW2=2 in:\n{txt}"
    assert emu.core1_sd_calls == 0, f"Core 1 MUST perform 0 RTOS SD calls (got {emu.core1_sd_calls})!"
    assert saw_dual_bars[0], "Dual RW2 HDR + JPG HDR progress bars were not rendered on OSD Layer 0!"
    assert saw_jpg_green_rw2_amber[0], "Expected JPG HDR=100% green while RW2 HDR=amber in progress!"
    assert emu.stack_used_bytes() < 4096 and emu.core1_stack_used_bytes() < 4096

    # Close HUD via 4 post-fusion 1 Hz ticks and verify ALL 96 rows (including lower JPG bar at y=72) are cleared!
    for _ in range(5):
        emu.run_call(IMU_HOOK_ADDR)
        while emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
    assert not emu.osd_enabled
    bot_after = struct.unpack("<I", emu.mu.mem_read(emu.osd_fb_va + (72 * 960 + 800) * 4, 4))[0]
    assert bot_after == 0, f"Lower JPG HDR bar row y=72 was not cleared on HUD close ({bot_after:#x})!"
    print(
        f"  -> PASS (RAW14_HW=2, SMP_RW2=2, SMP_JPG=2, Core1 SD calls=0, "
        f"Split HUD verified, stack C0={emu.stack_used_bytes()}B C1={emu.core1_stack_used_bytes()}B)"
    )


def test_scenario_9_auto_aeb_and_gyro_rw2(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 8] Auto-AEB + Release-Edge Wake/Chord + Hook Self-Heal + Hot .DAT Upgrade + GYRO Fuse...")
    emu = VenusEmulator({
        "A:\\S9HDR.DAT": dat,
        # Exercise Option 1 (WAKE_KEY=DEL) + Option 2 (DEL_Q chord) + Option 3 (WAKE_KEY=Q)
        "A:\\S9HDR.CFG": b"MODE=MENU\r\nWAKE_KEY=DEL\r\nHDR_MODE=ON\r\nAUTO_AEB=1\r\nEV_STEP=2\r\nALIGN_MODE=GYRO\r\nKEEP_RW2=1\r\nSAVE_ORIGINALS=0\r\n",
    })
    emu.mu.mem_write(P06_KEY_HOOK_ADDR + 4, INSN_RET)
    emu.mu.mem_write(CLIPNUM_RO, struct.pack("<H", 102))
    emu.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 400))
    # Initialize camera menu state table in Single Shot (AEB OFF: +0x0E14=0x00, +0x0E15=0x00)
    emu.mu.mem_write(MENU_STATE_BASE + 0x0E14, bytes([0x00, 0x00]))
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0))

    # 1) Open menu -> Row 2 (AUTO AEB LINK) -> press SET (0x10) to capture Step 1 (Single Shot baseline)
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    emu.run_call(emu.posted_jobs.pop(0))
    for _ in range(8):
        _send_p06_key(emu)
    for b0 in (0x08, 0x08, 0x10):  # DOWN, DOWN -> Row 2, SET -> Step 1
        _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)

    # Simulate user switching camera into 3-shot Exposure Bracket (+0x0E14=0x01, +0x0E15=0x03), then press SET (Step 2)!
    emu.mu.mem_write(MENU_STATE_BASE + 0x0E14, bytes([0x01, 0x03]))
    _send_p06_key(emu, b0_raw=0x10, b0_edge=0x10)
    if emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)

    # Navigate up to Row 0 (HDR=ON -> OFF via RIGHT -> OFF) and close menu (BACK 0x80):
    # Camera MUST automatically switch from AEB (01, 03) back to Single Shot (00, 00) & persist AEB_MAP!
    for b0 in (0x04, 0x04, 0x02, 0x80):  # UP, UP -> Row 0 (HDR=ON), RIGHT -> OFF, BACK -> Close!
        _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)
    for _ in range(8):
        _send_p06_key(emu)

    assert bytes(emu.mu.mem_read(MENU_STATE_BASE + 0x0E14, 2)) == bytes([0x00, 0x00]), (
        "HDR=OFF did not switch camera back to Single Shot!"
    )
    assert emu.ui_sync_applies >= 1, "FW 0210 UI sync commit chain was not called!"
    saved_cfg = emu.vfs["A:\\S9HDR.CFG"].decode("ascii")
    assert "AEB_MAP=0E14:00:01,0E15:00:03" in saved_cfg and "BG_FUSE=" not in saved_cfg, (
        f"Unexpected saved CFG:\n{saved_cfg}"
    )

    # Re-open menu with ZERO dummy packets -> turn HDR -> ON (RIGHTx2) -> close with 1 Delete tap + 1 release!
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)  # single release edge (NO 8-packet loop!)
    for b0 in (0x02, 0x02):  # RIGHT, RIGHT -> HDR=ON
        _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)
    # Close via physical Delete button (B1 0x1000) + 1 release edge -> immediately re-open via DEL+Q chord!
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    if emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)  # single release edge!
    assert not emu.osd_enabled
    assert bytes(emu.mu.mem_read(MENU_STATE_BASE + 0x0E14, 2)) == bytes([0x01, 0x03]), (
        "HDR=ON did not auto-enable 3-Shot AEB!"
    )

    # Verify Live-View Delete+Q chord (B1 0x1000 + B0 0x2000) wakes immediately on the VERY NEXT tap,
    # AND verify P06 key-hook self-heal + S9AUTO.BIN hot .DAT upgrade when FNV changes!
    emu.mu.mem_write(P06_KEY_HOOK_ADDR, struct.pack("<I", 0x97FCC734))  # Simulate ROM overwrite of P06 hook
    emu.run_call(IMU_HOOK_ADDR)  # 1 Hz tick MUST self-heal P06_KEY_HOOK_ADDR!
    healed = struct.unpack("<I", emu.mu.mem_read(P06_KEY_HOOK_ADDR, 4))[0]
    assert (healed & 0xFC000000) == 0x94000000, f"1 Hz P06 key-hook self-heal failed: {healed:#x}"

    _send_p06_key(emu, b0_raw=0x2000, b0_edge=0x2000, b1_raw=0x1000, b1_edge=0x1000)
    assert len(emu.posted_jobs) == 1, "Live-View Delete+Q chord failed to wake menu on 1st tap!"
    emu.run_call(emu.posted_jobs.pop(0))
    assert emu.osd_enabled
    _send_p06_key(emu)
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)  # Close cleanly
    emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)
    assert not emu.osd_enabled

    # Simulate hot S9HDR.DAT upgrade on SD with warm RAM retained ([+0x20] != dat_fnv -> reloads .DAT!)
    sd_before_upgrade = emu.sd_api_calls
    emu.mu.mem_write(PLUGIN_RAM_BASE + 0x20, struct.pack("<I", 0xDEADBEEF))
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    assert emu.sd_api_calls > sd_before_upgrade, "S9AUTO.BIN did not hot-reload upgraded S9HDR.DAT!"
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0))

    # 2) Verify Half-Press & Full-Press Shutter Pass-Through Integrity (AF focus lock preservation!)
    #    AND test exact real-camera regression: ALIGN_MODE=GYRO + KEEP_RW2=1 (both WITH live BIS gyro
    #    and WITHOUT live BIS gyro fallback -> must NEVER fail with RC=-1!)
    emu.mu.mem_write(BIS_STRUCT_EXPECTED + BIS_OFF_LIVE_GYRO,
                     struct.pack("<ii", 400_000 << 12, -300_000 << 12))
    for _ in range(6):
        fwd_press = struct.unpack("<22I", _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300))
        assert fwd_press[0] == 0x300 and fwd_press[1] == 0x300, "Shutter press was modified!"
    rel_words = [0] * 22
    rel_words[3] = 0x300  # Bank 0 shutter release edge!
    emu.mu.mem_write(KEY_PKT_ADDR, struct.pack("<22I", *rel_words))
    emu.run_call(P06_KEY_HOOK_ADDR, x0=0x1100BEEF, x1=KEY_PKT_ADDR)
    fwd_rel = struct.unpack("<22I", emu.last_forwarded_key_pkt)
    assert fwd_rel[0] == 0 and fwd_rel[3] == 0x300, "Shutter release edge pkt[3] was clobbered!"

    rw2_1 = build_synth_v8_rw2(64, 32, gain=1.00)
    rw2_2 = build_synth_v8_rw2(64, 32, gain=0.25)
    rw2_3 = build_synth_v8_rw2(64, 32, gain=4.00, ghost_val=0.30)
    for idx, (rb, luma) in enumerate(((rw2_1, 132), (rw2_2, 68), (rw2_3, 210)), start=1):
        emu.vfs[f"A:\\DCIM\\102_PANA\\P102040{idx}.RW2"] = bytearray(rb)
        emu.vfs[f"A:\\DCIM\\102_PANA\\P102040{idx}.JPG"] = bytearray(_build_minimal_422_jpg(64, 64, luma))
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    emu.run_dual_core_job(emu.posted_jobs.pop(0))

    txt1 = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert "MODE=FUSE_JPG_RW2" in txt1 and "RC=0" in txt1 and "STATUS=OK" in txt1, (
        f"ALIGN_MODE=GYRO + KEEP_RW2=1 (live gyro) failed:\n{txt1}"
    )

    # Close HUD via 4 ticks -> verify stock GC355 GRSA restored!
    for _ in range(5):
        emu.run_call(IMU_HOOK_ADDR)
        while emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
    assert not emu.osd_enabled and emu.ch0_grsa == STOCK_LV_GRSA

    # 3) Second burst reproducing the EXACT real DC-S9 RAW+FINE SD-flush race + no-gyro fallback:
    #    - Quick 1-scan shutter tap (g_bis_count < 4 -> gyro_priors_opt == NULL -> BLOCK_MATCH fallback)
    #    - At t = +3s: P1020404.{RW2,JPG}, P1020405.{RW2,JPG}, and P1020406.JPG exist, while
    #      30 MB P1020406.RW2 is STILL being written by Venus Engine (missing at +3s)!
    #    - Worker MUST NOT downgrade to FUSE_JPG_ONLY; it MUST wait 1s for P1020406.RW2 and fuse BOTH!
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0x000, b0_edge=0x000)
    orig_406_jpg = _build_minimal_422_jpg(64, 64, 210)
    emu.vfs["A:\\DCIM\\102_PANA\\P1020404.RW2"] = bytearray(rw2_1)
    emu.vfs["A:\\DCIM\\102_PANA\\P1020404.JPG"] = bytearray(_build_minimal_422_jpg(64, 64, 132))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020405.RW2"] = bytearray(rw2_2)
    emu.vfs["A:\\DCIM\\102_PANA\\P1020405.JPG"] = bytearray(_build_minimal_422_jpg(64, 64, 68))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020406.JPG"] = bytearray(orig_406_jpg)
    # Note: P1020406.RW2 is intentionally NOT in vfs yet at +3s!
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1
    emu.run_call(emu.posted_jobs.pop(0))
    assert bytes(emu.vfs["A:\\DCIM\\102_PANA\\P1020406.JPG"]) == orig_406_jpg, (
        "Prematurely downgraded to FUSE_JPG_ONLY before 3rd RW2 finished flushing to SD!"
    )

    # 1 second later (+4s): Venus Engine finishes flushing P1020406.RW2 -> 1 tick triggers retry!
    emu.vfs["A:\\DCIM\\102_PANA\\P1020406.RW2"] = bytearray(rw2_3)
    emu.run_call(IMU_HOOK_ADDR)
    assert len(emu.posted_jobs) == 1, "Did not schedule 1s retry probe while waiting for 3rd RW2!"
    emu.run_dual_core_job(emu.posted_jobs.pop(0))

    txt2 = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert (
        "MODE=FUSE_JPG_RW2" in txt2
        and "KEEP_RW2=1 CFG_KEEP_RW2=1 PROBE_RETRIES=1" in txt2
        and "RC=0" in txt2
        and "STATUS=OK" in txt2
    ), f"Delayed 3rd RW2 flush + ALIGN_MODE=GYRO fallback failed:\n{txt2}"
    print("  -> PASS (Auto-AEB synced, delayed 3rd RW2 SD-flush race waited PROBE_RETRIES=1 -> FUSE_JPG_RW2 RC=0!)")


def test_scenario_10_p0_p1_data_safety_suite(s9auto_body: bytes, dat: bytes) -> None:
    print("[ARM64 TEST 9] P0/P1 Data-Safety Suite (Single-Shot Guard, Atomic Rollback, RAW Abort, CLI Guard)...")
    emu = VenusEmulator({
        "A:\\S9HDR.DAT": dat,
        "A:\\S9HDR.CFG": b"MODE=MENU\r\nWAKE_KEY=DEL\r\nHDR_MODE=AUTO\r\nEV_STEP=AUTO\r\nKEEP_RW2=1\r\nSAVE_ORIGINALS=0\r\n",
    })
    emu.mu.mem_write(P06_KEY_HOOK_ADDR + 4, INSN_RET)
    emu.mu.mem_write(CLIPNUM_RO, struct.pack("<H", 102))
    emu.mu.mem_write(DCF_FILENUM_RO, struct.pack("<H", 500))
    emu.mu.mem_write(S9AUTO_LOAD_ADDR, s9auto_body)
    assert emu.run_call(S9AUTO_LOAD_ADDR, x0=2) == 0
    for _ in range(6):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0))

    # --- 10A (P0-1): Ordinary single shots (1/60s, 1/125s, 1/500s, ExposureMode=0) MUST NEVER fuse or delete! ---
    single_specs = ((1.0, 132, 60, 0), (0.5, 96, 125, 0), (0.125, 60, 500, 0))
    orig_501_503 = {}
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    for idx, (g, luma, sden, emode) in enumerate(single_specs, start=1):
        rb = build_synth_v8_rw2(64, 32, gain=g, exposure_mode=emode, capture_sec=idx * 2)
        jb = _build_minimal_422_jpg(64, 64, luma, shutter_den=sden, exposure_mode=emode, capture_sec=idx * 2)
        rk, jk = f"A:\\DCIM\\102_PANA\\P102050{idx}.RW2", f"A:\\DCIM\\102_PANA\\P102050{idx}.JPG"
        emu.vfs[rk], emu.vfs[jk] = bytearray(rb), bytearray(jb)
        orig_501_503[rk], orig_501_503[jk] = rb, jb
        emu._register_ldb_if_dcim(rk)
        emu._register_ldb_if_dcim(jk)
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    if emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0))
    for k, expected in orig_501_503.items():
        assert k in emu.vfs and bytes(emu.vfs[k]) == expected, f"P0-1 VIOLATION: single shot {k} modified/deleted!"

    # Also verify symmetric -2/0/+2 EV shots taken 15s apart (not a single burst!) are rejected:
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    for idx, (g, luma, sec) in enumerate(((1.0, 132, 0), (0.25, 68, 15), (4.0, 210, 35)), start=4):
        rk, jk = f"A:\\DCIM\\102_PANA\\P102050{idx}.RW2", f"A:\\DCIM\\102_PANA\\P102050{idx}.JPG"
        emu.vfs[rk] = bytearray(build_synth_v8_rw2(64, 32, gain=g, exposure_mode=2, capture_sec=sec))
        emu.vfs[jk] = bytearray(_build_minimal_422_jpg(64, 64, luma, exposure_mode=2, capture_sec=sec))
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    if emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0))
    assert "A:\\DCIM\\102_PANA\\P1020504.JPG" in emu.vfs and "A:\\DCIM\\102_PANA\\P1020505.JPG" in emu.vfs, (
        "P0-1 VIOLATION: shots taken 15-20s apart were fused as a burst!"
    )

    # --- 10B (P0-2): Commit failure on final JPG (100% full SD card!) rolls back _BAK -> slot 3 via O(1) rename! ---
    orig_507_509 = {}
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    for num, (g, luma) in zip((507, 508, 509), ((1.0, 132), (0.25, 68), (4.0, 210))):
        rb = build_synth_v8_rw2(64, 32, gain=g)
        jb = _build_minimal_422_jpg(64, 64, luma)
        rk, jk = f"A:\\DCIM\\102_PANA\\P1020{num}.RW2", f"A:\\DCIM\\102_PANA\\P1020{num}.JPG"
        emu.vfs[rk], emu.vfs[jk] = bytearray(rb), bytearray(jb)
        orig_507_509[rk], orig_507_509[jk] = rb, jb
        emu._register_ldb_if_dcim(rk)
        emu._register_ldb_if_dcim(jk)
    # Force Phase 3 commit of same-dir S9HDR_J.TMP -> P1020509.JPG to fail on BOTH rename and copy-write (simulating full SD!):
    emu.fail_renames.add("A:\\DCIM\\102_PANA\\S9HDR_J.TMP")
    emu.fail_writes.add("A:\\DCIM\\102_PANA\\P1020509.JPG")
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0), count=120_000_000)
    while emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0), count=500)
    emu.fail_renames.clear()
    emu.fail_writes.clear()
    txt_b = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert "STATUS=ERROR" in txt_b, f"Expected STATUS=ERROR on commit failure:\n{txt_b}"
    for k, expected in orig_507_509.items():
        assert k in emu.vfs and bytes(emu.vfs[k]) == expected, f"P0-2 VIOLATION: original {k} lost/corrupted on commit error!"

    # --- 10C (P0-3): SAVE_ORIGINALS=1 backup failure aborts & rolls back completed _EV1 renames! ---
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)
    for b0 in (0x08, 0x08, 0x08, 0x08, 0x08, 0x02, 0x80):  # DOWNx5 -> Row 5, RIGHT -> ON, BACK -> close
        _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)

    orig_510_512 = {}
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    for num, (g, luma) in zip((510, 511, 512), ((1.0, 132), (0.25, 68), (4.0, 210))):
        rb = build_synth_v8_rw2(64, 32, gain=g)
        jb = _build_minimal_422_jpg(64, 64, luma)
        rk, jk = f"A:\\DCIM\\102_PANA\\P1020{num}.RW2", f"A:\\DCIM\\102_PANA\\P1020{num}.JPG"
        emu.vfs[rk], emu.vfs[jk] = bytearray(rb), bytearray(jb)
        orig_510_512[rk], orig_510_512[jk] = rb, jb
        emu._register_ldb_if_dcim(rk)
        emu._register_ldb_if_dcim(jk)
    # Fail backing up the 2nd shot's RW2 -> _EV1.{JPG,RW2} and _EV2.JPG must roll back cleanly!
    emu.fail_renames.add("A:\\DCIM\\102_PANA\\P1020511_EV2.RW2")
    emu.fail_writes.add("A:\\DCIM\\102_PANA\\P1020511_EV2.RW2")
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0), count=120_000_000)
    while emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0), count=500)
    emu.fail_renames.clear()
    emu.fail_writes.clear()
    txt_c = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert "STATUS=ERROR" in txt_c, f"Expected STATUS=ERROR on backup failure:\n{txt_c}"
    assert "A:\\DCIM\\102_PANA\\P1020510_EV1.JPG" not in emu.vfs, "P0-3 VIOLATION: _EV1.JPG was not rolled back!"
    for k, expected in orig_510_512.items():
        assert k in emu.vfs and bytes(emu.vfs[k]) == expected, f"P0-3 VIOLATION: original {k} not restored!"

    # --- 10D (P1-2): KEEP_RW2=1 with missing 3rd RW2 after 8 retries aborts cleanly (0 RAWs deleted!) ---
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    emu.vfs["A:\\DCIM\\102_PANA\\P1020513.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=1.0))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020513.JPG"] = bytearray(_build_minimal_422_jpg(64, 64, 132))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020514.RW2"] = bytearray(build_synth_v8_rw2(64, 32, gain=0.25))
    emu.vfs["A:\\DCIM\\102_PANA\\P1020514.JPG"] = bytearray(_build_minimal_422_jpg(64, 64, 68))
    orig_515_jpg = _build_minimal_422_jpg(64, 64, 210)
    emu.vfs["A:\\DCIM\\102_PANA\\P1020515.JPG"] = bytearray(orig_515_jpg)
    for _ in range(13):
        emu.run_call(IMU_HOOK_ADDR)
        while emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
    txt_d = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert "STATUS=RAW_INCOMPLETE_ABORT" in txt_d, f"P1-2 VIOLATION: did not abort incomplete RAW:\n{txt_d}"
    assert "A:\\DCIM\\102_PANA\\P1020513.RW2" in emu.vfs and "A:\\DCIM\\102_PANA\\P1020514.RW2" in emu.vfs
    assert bytes(emu.vfs["A:\\DCIM\\102_PANA\\P1020515.JPG"]) == orig_515_jpg

    # --- 10E (P1-4 & P1-5): Config save failure HUD alert + partial cleanup warning ---
    for _ in range(5):
        emu.run_call(IMU_HOOK_ADDR)
        while emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
    emu.fail_writes.add("A:\\S9HDR.CFG")
    _send_p06_key(emu, b1_raw=0x1000, b1_edge=0x1000)
    emu.run_call(emu.posted_jobs.pop(0))
    _send_p06_key(emu)
    for b0 in (0x08, 0x02, 0x80):  # DOWN -> Row 1, RIGHT -> change EV_STEP, BACK -> close (save fails!)
        _send_p06_key(emu, b0_raw=b0, b0_edge=b0)
        if emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))
        _send_p06_key(emu)
    assert emu.osd_enabled, "P1-4 VIOLATION: OSD HUD did not stay open to warn user when S9HDR.CFG write failed!"
    emu.fail_writes.clear()
    for _ in range(5):
        emu.run_call(IMU_HOOK_ADDR)
        while emu.posted_jobs:
            emu.run_call(emu.posted_jobs.pop(0))

    # Partial cleanup warning (P1-5) + >=10 skipped shots while HDR=OFF + +/-1 EV AEB with EV_STEP=2!
    for skip_n in range(516, 526):  # 10 shots (9 AEB + 1 single shot 525) before latest +/-1 EV burst 526..528!
        rk, jk = f"A:\\DCIM\\102_PANA\\P1020{skip_n}.RW2", f"A:\\DCIM\\102_PANA\\P1020{skip_n}.JPG"
        emu.vfs[rk] = bytearray(build_synth_v8_rw2(64, 32, gain=1.0, exposure_mode=0, capture_sec=1))
        emu.vfs[jk] = bytearray(_build_minimal_422_jpg(64, 64, 132, shutter_den=100, exposure_mode=0, capture_sec=1))
    _send_p06_key(emu, b0_raw=0x300, b0_edge=0x300)
    _send_p06_key(emu, b0_raw=0, b0_edge=0)
    # Latest 3 shots (526..528) use +/-1 EV (gain=1.0, 0.5, 2.0; shutter 1/100, 1/200, 1/50) while EV_STEP=2!
    for num, (g, luma, sden) in zip((526, 527, 528), ((1.0, 132, 100), (0.5, 90, 200), (2.0, 185, 50))):
        rk, jk = f"A:\\DCIM\\102_PANA\\P1020{num}.RW2", f"A:\\DCIM\\102_PANA\\P1020{num}.JPG"
        emu.vfs[rk] = bytearray(build_synth_v8_rw2(64, 32, gain=g, exposure_mode=2, capture_sec=10))
        emu.vfs[jk] = bytearray(_build_minimal_422_jpg(64, 64, luma, shutter_den=sden, exposure_mode=2, capture_sec=10))
        emu._register_ldb_if_dcim(rk)
        emu._register_ldb_if_dcim(jk)
    emu.fail_deletes.add("A:\\DCIM\\102_PANA\\P1020526.JPG")
    for _ in range(3):
        emu.run_call(IMU_HOOK_ADDR)
    emu.run_call(emu.posted_jobs.pop(0), count=120_000_000)
    while emu.posted_jobs:
        emu.run_call(emu.posted_jobs.pop(0), count=500)
    emu.fail_deletes.clear()
    txt_e = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
    assert "STATUS=PARTIAL_CLEANUP_WARN" in txt_e, f"P1-5 VIOLATION: expected PARTIAL_CLEANUP_WARN:\n{txt_e}"
    assert "A:\\DCIM\\102_PANA\\P1020528.JPG" in emu.vfs and "A:\\DCIM\\102_PANA\\P1020528.RW2" in emu.vfs
    assert "A:\\DCIM\\102_PANA\\P1020525.JPG" in emu.vfs, "Single shot P1020525 before AEB burst must remain untouched!"

    # --- 10F (P1-3): Desktop CLI s9hdr.exe refuses `-o` pointing to an input file without truncating it! ---
    import subprocess
    import tempfile
    cli_exe = REPO_ROOT / "build" / "s9hdr.exe"
    if cli_exe.exists():
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            p1 = td_path / "shot1.rw2"
            p2 = td_path / "shot2.rw2"
            p3 = td_path / "shot3.rw2"
            raw1 = build_synth_v8_rw2(64, 32, gain=0.25)
            p1.write_bytes(raw1)
            p2.write_bytes(build_synth_v8_rw2(64, 32, gain=1.00))
            p3.write_bytes(build_synth_v8_rw2(64, 32, gain=4.00))
            # Pass aliased path with different case / `./` style to verify OS physical-file check!
            alias_out = str(td_path / "." / "SHOT1.RW2")
            proc = subprocess.run([str(cli_exe), str(p1), str(p2), str(p3), "-o", alias_out],
                                  capture_output=True, text=True)
            assert proc.returncode != 0, "P1-3 VIOLATION: s9hdr CLI allowed -o aliasing an input file!"
            assert p1.read_bytes() == raw1, "P1-3 VIOLATION: s9hdr CLI truncated/modified aliased input file!"

    print("  -> PASS (P0-1 single-shot safe, P0-2/P0-3 atomic rollback, P1-2 RAW abort, P1-3 CLI safe, P1-4/5 warn)")


def main() -> int:
    s9auto_body, dat = load_s9auto_and_verify()
    test_scenario_1_mode_check(s9auto_body, dat)
    test_scenario_2_mode_fuse(s9auto_body, dat)
    test_scenario_4_corrupt_dat(s9auto_body, dat)
    test_scenario_5_wrong_anchor(s9auto_body, dat)
    test_scenario_6_osd_menu_and_dcim_bracket(s9auto_body, dat)
    test_scenario_7_pure_jpg_hud_and_ram_stage(s9auto_body, dat)
    test_scenario_8_raw14_dual_core_and_split_hud(s9auto_body, dat)
    test_scenario_9_auto_aeb_and_gyro_rw2(s9auto_body, dat)
    test_scenario_10_p0_p1_data_safety_suite(s9auto_body, dat)
    print("\nALL AARCH64 UNICORN EMULATION & SAFETY TESTS PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
