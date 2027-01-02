#!/usr/bin/env python3
"""Generate sd_root/S9FONT.BIN: 24x24 1bpp full CJK Unified Ideographs (U+4E00..U+9FFF, 20,992 glyphs)."""

import ctypes
from ctypes import wintypes
import struct
import sys
from pathlib import Path

FIRST_CP = 0x4E00
LAST_CP  = 0x9FFF
COUNT    = LAST_CP - FIRST_CP + 1  # 20,992 glyphs
GLYPH_W  = 24
GLYPH_H  = 24
ROW_BYTES = 3                      # 24 bits per row (LE)
GLYPH_BYTES = GLYPH_H * ROW_BYTES  # 72 bytes per glyph -> ~1.44 MiB total
MAGIC    = b"S9FT"
VERSION  = 2


class BITMAPINFOHEADER(ctypes.Structure):
    _fields_ = [
        ("biSize", wintypes.DWORD),
        ("biWidth", wintypes.LONG),
        ("biHeight", wintypes.LONG),
        ("biPlanes", wintypes.WORD),
        ("biBitCount", wintypes.WORD),
        ("biCompression", wintypes.DWORD),
        ("biSizeImage", wintypes.DWORD),
        ("biXPelsPerMeter", wintypes.LONG),
        ("biYPelsPerMeter", wintypes.LONG),
        ("biClrUsed", wintypes.DWORD),
        ("biClrImportant", wintypes.DWORD),
    ]


def generate_s9font(out_path: Path, force: bool = False) -> Path:
    expected_size = 16 + COUNT * GLYPH_BYTES
    if not force and out_path.exists() and out_path.stat().st_size == expected_size:
        hdr = out_path.read_bytes()[:16]
        if hdr == struct.pack("<4sHHHHI", MAGIC, VERSION, GLYPH_W, GLYPH_H, FIRST_CP, COUNT):
            return out_path

    out_path.parent.mkdir(parents=True, exist_ok=True)
    gdi32 = ctypes.windll.gdi32
    sz = GLYPH_W
    pad_sz = 36  # Oversized scratch canvas so GDI never clips top/bottom/right strokes
    hdc = gdi32.CreateCompatibleDC(0)
    bmi = BITMAPINFOHEADER(ctypes.sizeof(BITMAPINFOHEADER), pad_sz, -pad_sz, 1, 32, 0, 0, 0, 0, 0, 0)
    bits = ctypes.c_void_p()
    hbmp = gdi32.CreateDIBSection(hdc, ctypes.byref(bmi), 0, ctypes.byref(bits), None, 0)
    gdi32.SelectObject(hdc, hbmp)
    hfont = gdi32.CreateFontW(-22, 0, 0, 0, 600, 0, 0, 0, 1, 0, 0, 4, 0, "Microsoft YaHei UI")
    gdi32.SelectObject(hdc, hfont)
    gdi32.SetBkColor(hdc, 0x000000)
    gdi32.SetTextColor(hdc, 0xFFFFFF)

    raw_buf = (ctypes.c_uint32 * (pad_sz * pad_sz)).from_address(bits.value)
    text_out = gdi32.TextOutW

    # Measure consistent GDI vertical ink origin from a full-height reference glyph ('国')
    # so all 20,992 glyphs share the exact same baseline aligned with scale=3 ASCII (21px tall)!
    ctypes.memset(bits, 0, pad_sz * pad_sz * 4)
    text_out(hdc, 4, 4, "国", 1)
    ref_top, ref_bot = pad_sz, -1
    for y in range(pad_sz):
        base = y * pad_sz
        for x in range(pad_sz):
            if (raw_buf[base + x] & 0xFF) >= 96:
                if y < ref_top: ref_top = y
                if y > ref_bot: ref_bot = y
    # Align '国' vertically centered in [1..22] of the 24x24 cell
    ref_mid = (ref_top + ref_bot) // 2 if ref_bot >= ref_top else 16
    base_y0 = ref_mid - (sz // 2)

    out = bytearray(expected_size)
    struct.pack_into("<4sHHHHI", out, 0, MAGIC, VERSION, GLYPH_W, GLYPH_H, FIRST_CP, COUNT)
    pos = 16

    for cp in range(FIRST_CP, LAST_CP + 1):
        ctypes.memset(bits, 0, pad_sz * pad_sz * 4)
        text_out(hdc, 4, 4, chr(cp), 1)
        # Find actual ink bounding box on scratch canvas
        min_x, max_x = pad_sz, -1
        min_y, max_y = pad_sz, -1
        for y in range(pad_sz):
            base = y * pad_sz
            for x in range(pad_sz):
                if (raw_buf[base + x] & 0xFF) >= 96:
                    if x < min_x: min_x = x
                    if x > max_x: max_x = x
                    if y < min_y: min_y = y
                    if y > max_y: max_y = y

        if max_y < min_y:
            pos += GLYPH_BYTES
            continue

        # Start from shared baseline, then nudge only if an extra-tall/wide glyph would clip!
        src_y0 = base_y0
        if max_y >= src_y0 + sz:
            src_y0 = max_y - sz + 1
        if min_y < src_y0:
            src_y0 = min_y
        if src_y0 < 0:
            src_y0 = 0
        if src_y0 + sz > pad_sz:
            src_y0 = pad_sz - sz

        ink_w = max_x - min_x + 1
        src_x0 = 4
        if ink_w < sz:
            # Keep natural horizontal position unless strokes would clip right edge
            if max_x >= src_x0 + sz:
                src_x0 = max_x - sz + 1
            if min_x < src_x0:
                src_x0 = min_x
        else:
            src_x0 = min_x + (ink_w - sz) // 2
        if src_x0 < 0:
            src_x0 = 0
        if src_x0 + sz > pad_sz:
            src_x0 = pad_sz - sz

        for dy in range(sz):
            mask = 0
            base = (src_y0 + dy) * pad_sz + src_x0
            for dx in range(sz):
                if (raw_buf[base + dx] & 0xFF) >= 96:
                    mask |= (1 << dx)
            out[pos]     = mask & 0xFF
            out[pos + 1] = (mask >> 8) & 0xFF
            out[pos + 2] = (mask >> 16) & 0xFF
            pos += 3

    gdi32.DeleteObject(hfont)
    gdi32.DeleteObject(hbmp)
    gdi32.DeleteDC(hdc)

    out_path.write_bytes(bytes(out))
    return out_path


def main() -> None:
    repo = Path(__file__).resolve().parent.parent
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out_path = Path(args[0]) if args else (repo / "sd_root" / "S9FONT.BIN")
    force = "--force" in sys.argv
    p = generate_s9font(out_path, force=force)
    print(f"Generated {p} ({p.stat().st_size:,} B, {COUNT} CJK glyphs U+{FIRST_CP:04X}..U+{LAST_CP:04X})")


if __name__ == "__main__":
    main()
