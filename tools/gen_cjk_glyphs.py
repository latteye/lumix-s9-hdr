#!/usr/bin/env python3
"""Generate platform/venus/s9_cjk_glyphs.h (18x18 1bpp Chinese UI glyphs)."""

import ctypes
from ctypes import wintypes
from pathlib import Path

ALL_STRINGS = [
    "拍照", "视频", "设置", "我的",
    "拍摄菜单 > 机内HDR合成  [1/2]",
    "拍摄菜单 > 机内HDR合成  [2/2]",
    "HDR 开关",
    "包围曝光跨度 (3张)",
    "一键联动机内AEB",
    "真 14-Bit RAW",
    "保留 HDR RW2",
    "保留包围原图",
    "手持防抖对齐",
    "运动去鬼影",
    "菜单唤醒按键",
    "极速合成",
    "立即合成最近3张 [测试]",
    "关闭", "自动", "开启",
    "自动识别", "+/-1 EV", "+/-2 EV", "+/-3 EV",
    "未校准(点SET)", "第2步:开AEB点SET", "已联动机内AEB", "重试(点SET)",
    "开启 (真14位)", "关闭 (原厂12位)",
    "开启 (JPG+RW2)", "关闭 (仅JPG极速)",
    "保留 (_EV1..3)", "不保留 (仅留成片)",
    "陀螺仪", "像素精配准",
    "标准", "强力",
    "删除", "删除+Q", "Q",
    "[按 SET 立即合成]", "正在合成中...",
    "正在合成 RW2: ", "JPG 合成中: ", "RW2 合成中: ",
    "关闭HDR: 自动恢复相机单拍模式",
    "开启HDR: 3张包围自动合成至最后一张文件名",
    "支持任意3张包围曝光跨度 (推荐3张*2EV)",
    "单拍下按SET第1步, 开相机3张AEB后再按SET联动",
    "已联动! 开HDR自动切3张AEB, 关HDR自动切回单拍",
    "校准失败: 请先切回单拍后按SET重新开始第1步",
    "解锁连拍/AEB与电子快门下的真14位ADC无损RAW",
    "原厂固件: 连拍与AEB模式下RAW会自动降至12位",
    "同时输出套LUT的HDR JPG与14位无损HDR RW2",
    "极速模式: 仅合成套LUT的HDR JPG, 跳过RW2",
    "原图改名为 _EV1..3 保留, 成片占用末槽正式名",
    "自动清理原图, 仅保留合成图占用最后一张正式名",
    "取景下按删除键或删除+Q呼出菜单",
    "取景下按Q键或删除+Q呼出菜单",
    "取景下同时按删除+Q呼出菜单",
    "标准核心: 完整局部融合与精配准, 无画质妥协",
    "极速合成: 跳过重扫与局部微对比融合, 速度更快",
    "Ultra HDR: 写入ISO增益图, 支持HDR屏高亮显示",
    "关闭: 输出标准SDR JPG, 兼容所有设备",
    "上次输出槽位: ", "按 SET 立即合成卡上最近拍摄的 3 张照片",
    "双核NEON加速 + 陀螺仪/边缘精配准手持防抖",
    "上下:选择  左右/拨轮:调节  SET:确认  返回:退出",
    "合成完成", "合成失败", "清理异常", "保存失败",
    "配置保存失败: 请检查SD卡写保护",
    "成片已保存, 但部分原图清理失败",
]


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


def main() -> None:
    menu_src = Path(__file__).resolve().parent.parent / "platform" / "venus" / "s9_hdr_menu.c"
    extra_text = menu_src.read_text(encoding="utf-8") if menu_src.exists() else ""
    cjk_cps = sorted({ord(c) for s in ALL_STRINGS for c in s if ord(c) > 127} |
                     {ord(c) for c in extra_text if 0x3400 <= ord(c) <= 0x9FFF})
    gdi32 = ctypes.windll.gdi32
    sz = 18
    pad_sz = 32
    hdc = gdi32.CreateCompatibleDC(0)
    bmi = BITMAPINFOHEADER(ctypes.sizeof(BITMAPINFOHEADER), pad_sz, -pad_sz, 1, 32, 0, 0, 0, 0, 0, 0)
    bits = ctypes.c_void_p()
    hbmp = gdi32.CreateDIBSection(hdc, ctypes.byref(bmi), 0, ctypes.byref(bits), None, 0)
    gdi32.SelectObject(hdc, hbmp)
    hfont = gdi32.CreateFontW(-16, 0, 0, 0, 600, 0, 0, 0, 1, 0, 0, 4, 0, "Microsoft YaHei UI")
    gdi32.SelectObject(hdc, hfont)
    gdi32.SetBkColor(hdc, 0x000000)
    gdi32.SetTextColor(hdc, 0xFFFFFF)

    arr = (ctypes.c_uint32 * (pad_sz * pad_sz)).from_address(bits.value)
    ctypes.memset(bits, 0, pad_sz * pad_sz * 4)
    gdi32.TextOutW(hdc, 4, 4, "国", 1)
    ref_top, ref_bot = pad_sz, -1
    for y in range(pad_sz):
        base = y * pad_sz
        for x in range(pad_sz):
            if (arr[base + x] & 0xFF) >= 100:
                if y < ref_top: ref_top = y
                if y > ref_bot: ref_bot = y
    base_y0 = ((ref_top + ref_bot) // 2 - (sz // 2)) if ref_bot >= ref_top else 4

    lines = [
        "#ifndef S9_CJK_GLYPHS_H",
        "#define S9_CJK_GLYPHS_H",
        "",
        "#include <stdint.h>",
        "",
        "/* Crisp 18x18 1bpp Chinese UI glyphs sorted by Unicode codepoint */",
        "typedef struct s9_cjk18_glyph {",
        "    uint16_t cp;",
        "    uint8_t  rows[18 * 3]; /* 18 rows, 24-bit LE mask (bits 0..17) */",
        "} s9_cjk18_glyph_t;",
        "",
        f"#define S9_CJK18_COUNT {len(cjk_cps)}U",
        "",
        "static const s9_cjk18_glyph_t k_s9_cjk18[S9_CJK18_COUNT] = {",
    ]

    for cp in cjk_cps:
        ctypes.memset(bits, 0, pad_sz * pad_sz * 4)
        ch = chr(cp)
        gdi32.TextOutW(hdc, 4, 4, ch, 1)
        min_x, max_x = pad_sz, -1
        min_y, max_y = pad_sz, -1
        for y in range(pad_sz):
            base = y * pad_sz
            for x in range(pad_sz):
                if (arr[base + x] & 0xFF) >= 100:
                    if x < min_x: min_x = x
                    if x > max_x: max_x = x
                    if y < min_y: min_y = y
                    if y > max_y: max_y = y
        src_y0 = base_y0
        if max_y >= min_y:
            if max_y >= src_y0 + sz: src_y0 = max_y - sz + 1
            if min_y < src_y0: src_y0 = min_y
        src_y0 = max(0, min(pad_sz - sz, src_y0))
        src_x0 = 4
        if max_x >= min_x:
            if max_x >= src_x0 + sz: src_x0 = max_x - sz + 1
            if min_x < src_x0: src_x0 = min_x
        src_x0 = max(0, min(pad_sz - sz, src_x0))

        b_arr = []
        for dy in range(sz):
            m = 0
            base = (src_y0 + dy) * pad_sz + src_x0
            for dx in range(sz):
                if (arr[base + dx] & 0xFF) >= 100:
                    m |= (1 << dx)
            b_arr.extend([m & 0xFF, (m >> 8) & 0xFF, (m >> 16) & 0xFF])
        hex_bytes = ",".join(f"0x{b:02X}U" for b in b_arr)
        lines.append(f"    {{ 0x{cp:04X}U, {{ {hex_bytes} }} }},")

    lines += [
        "};",
        "",
        "#endif /* S9_CJK_GLYPHS_H */",
        "",
    ]

    out_path = Path(__file__).resolve().parent.parent / "platform" / "venus" / "s9_cjk_glyphs.h"
    out_path.write_text("\n".join(lines), encoding="ascii")
    print(f"Generated {out_path} ({len(cjk_cps)} glyphs, {len(cjk_cps) * 56} B .rodata)")


if __name__ == "__main__":
    main()
