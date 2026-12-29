"""Count AArch64 basic-block instructions, not CPU cycles, in the built SD pack."""
from unicorn import UC_HOOK_BLOCK, UC_HOOK_CODE
from unicorn.arm64_const import UC_ARM64_REG_X1
from test_unicorn_aarch64 import (
    REPO_ROOT, _build_minimal_422_jpg, build_synth_v8_rw2, load_s9auto_and_verify,
    prepare_fuse_job, prepare_jpeg_job,
)


def main():
    body, dat = load_s9auto_and_verify()
    lines = (REPO_ROOT / "build" / "venus" / "s9hdr.map").read_text(encoding="utf-8")
    symbol, = (line.split() for line in lines.splitlines()
               if line.endswith(" fuse_active_span_neon_3f"))
    start = int(symbol[0], 16)
    end = start + int(symbol[2], 16)
    writer, = (int(line.split()[0], 16) for line in lines.splitlines()
               if line.endswith(" s9_v8_rw2_writer_write_pair"))
    w, h = 512, 64
    short = build_synth_v8_rw2(w, h, 0.25)
    ref = build_synth_v8_rw2(w, h, 1.0)
    for scene, width in [("static", 0), ("motion", 64), ("dense", 248)]:
        long_frame = build_synth_v8_rw2(w, h, 4.0, 0.22, ghost_width=width, ghost_height=h - 8)
        emu = prepare_fuse_job(body, dat, short, ref, long_frame, align=False)
        total = kernel = 0
        samples = []

        def sample(mu, address, size, data):
            row = mu.reg_read(UC_ARM64_REG_X1)
            samples.append(int.from_bytes(mu.mem_read(row + 16 * 2, 2), "little"))

        def count(mu, address, size, data):
            nonlocal total, kernel
            total += size // 4
            if start <= address < end:
                kernel += size // 4

        emu.mu.hook_add(UC_HOOK_BLOCK, count)
        emu.mu.hook_add(UC_HOOK_CODE, sample, begin=writer, end=writer)
        emu.run_call(emu.posted_jobs[0], count=100_000_000)
        log = emu.vfs["A:\\S9HDR.TXT"].decode("ascii")
        assert "STATUS=OK" in log and kernel > 0, log
        assert "SHIFTS=0,0;0,0;0,0" in log and "EV=-2.00,0.00,2.00" in log, log
        assert f"DEGHOSTED={width * (h - 8)}\r\n" in log, log
        # The job also encodes a self-test before the two full-height strips.
        assert len(samples) >= h and 14000 < samples[-h // 2 + 5] < 16319
        residual = abs(samples[-h + 5] - (512 + round(0.07 * (16319 - 512))))
        print(f"{scene:8} kernel={kernel} job={total} residual={residual} ADU")
        assert residual <= 2

    # Equal chroma makes this invisible to the old RGB-difference gate.
    encoder, = (int(line.split()[0], 16) for line in lines.splitlines()
                if line.endswith(" enc_block_8x8"))
    frames = [_build_minimal_422_jpg(160, 112, 128, shutter_den=den, dark_patch=(i != 0))
              for i, den in enumerate((100, 400, 25))]
    for level in (0, 1, 2):
        emu = prepare_jpeg_job(body, dat, frames, f"ALIGN_MODE=OFF\r\nDEGHOST_LEVEL={level}\r\n".encode())
        blocks = []

        def capture(mu, address, size, data):
            blocks.append(mu.mem_read(mu.reg_read(UC_ARM64_REG_X1), 1)[0])

        emu.mu.hook_add(UC_HOOK_CODE, capture, begin=encoder, end=encoder)
        emu.run_call(emu.posted_jobs.pop(0), count=100_000_000)
        assert b"STATUS=OK" in emu.vfs["A:\\S9HDR.TXT"]
        # Four encoder calls per MCU: Y0, Y1, Cb, Cr.
        luma = blocks[-10 * 14 * 4::4]
        assert len(luma) == 140 and abs(luma[0] - 128) <= 1
        error = abs(luma[6 * 10 + 5] - 128)
        print(f"neutral JPEG level={level} motion error={error}")
        assert error <= 1 if level else error > 10
        if level == 1:
            single = bytes(emu.vfs[r"A:\DCIM\102_PANA\P1020203.JPG"])

    emu = prepare_jpeg_job(body, dat, frames, b"ALIGN_MODE=OFF\r\nDEGHOST_LEVEL=1\r\n")
    events = []
    for name in ("decode_aligned_strip_row", "enc_block_8x8", "skip_block_8x8"):
        addr, = (int(line.split()[0], 16) for line in lines.splitlines()
                 if line.endswith(" " + name))
        emu.mu.hook_add(UC_HOOK_CODE, lambda mu, a, s, tag: events.append(tag),
                        user_data=name, begin=addr, end=addr)
    emu.run_dual_core_job(emu.posted_jobs.pop(0), quantum=4000)
    log = emu.vfs[r"A:\S9HDR.TXT"]
    assert b"SMP_JPG=2" in log and b"STATUS=OK" in log and not emu.core1_sd_calls
    assert single == emu.vfs[r"A:\DCIM\102_PANA\P1020203.JPG"]
    # Slot 1 must be writable while the first row's 40 blocks are still encoding.
    second = events.index("decode_aligned_strip_row", events.index("decode_aligned_strip_row") + 1)
    assert events[:second].count("enc_block_8x8") < 40
    skipped = events.count("skip_block_8x8")
    assert skipped > 0
    print(f"dual JPEG: overlapping rows, {skipped} skipped blocks, identical bytes")

    # Compare Default Core vs Fast Fuse (FAST_FUSE=1) instruction counts on 160x112 3-frame JPEG!
    for label, ff in [("default", 0), ("fast_fuse", 1)]:
        emu = prepare_jpeg_job(body, dat, frames,
                               f"ALIGN_MODE=OFF\r\nDEGHOST_LEVEL=1\r\nFAST_FUSE={ff}\r\n".encode())
        total_insns = fuse_insns = 0
        f_sym_name = " fuse_mcu_16x8_neon_fast" if ff else " fuse_mcu_16x8_neon_interior"
        fsym, = (line.split() for line in lines.splitlines() if line.endswith(f_sym_name))
        f_start = int(fsym[0], 16)
        f_end = f_start + int(fsym[2], 16)

        def count_jpg(mu, address, size, data):
            nonlocal total_insns, fuse_insns
            total_insns += size // 4
            if f_start <= address < f_end:
                fuse_insns += size // 4

        emu.mu.hook_add(UC_HOOK_BLOCK, count_jpg)
        emu.run_call(emu.posted_jobs.pop(0), count=100_000_000)
        log = emu.vfs[r"A:\S9HDR.TXT"].decode("ascii")
        assert "STATUS=OK" in log and f"FAST_FUSE={ff}" in log and fuse_insns > 0, log
        out_jpg = emu.vfs[r"A:\DCIM\102_PANA\P1020203.JPG"]
        assert out_jpg[:2] == b"\xff\xd8" and out_jpg[-2:] == b"\xff\xd9"
        print(f"jpeg {label:9} fuse_kernel={fuse_insns:7} job={total_insns:8} bytes={len(out_jpg)}")


if __name__ == "__main__":
    main()
