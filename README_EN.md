# lumix-s9-hdr

**[简体中文文档 (`README.md`)](./README.md)** | **English** | **[🔬 `v0.2.0` Optimization & Algorithm Deep-Dive (CN)](./docs/v0.2.0-optimization-deep-dive.md)** | **[📝 Changelog](./CHANGELOG.md)** | **[📦 Download Release Archive](https://github.com/latteye/lumix-s9-hdr/releases)**

In-camera multi-frame HDR synthesis (native 14-bit Panasonic V8 `.RW2` + Real-Time LUT `.JPG` + cross-platform Ultra HDR), **Crazy LUTs 1024 (SD-card 1024-slot Live-View 3D LUT hot-injection)**, and True 14-Bit RAW enhancement plugin for **Panasonic LUMIX DC-S9 (Model `MC8259`, Firmware `Ver. 2.1` / `FW 0210`)** — Current Release: **`v0.3.2`**.

> **📦 Quick Download (No Compilation Required)**: Go to the **[GitHub Releases page](https://github.com/latteye/lumix-s9-hdr/releases)**, download the latest archive **`lumix-s9-hdr-v0.3.2-fw0210.zip`**, and extract its files directly to the root of your SD card (please read the disclaimer and setup guide below first).

---

> [!CAUTION]
> ### ⚠️ IMPORTANT RISK NOTICE & LIABILITY DISCLAIMER (READ BEFORE USE)
>
> 1. **Early Development Stage (Experimental `v0.3.2`)**: This project is in **early active development**. While core functionality has been verified across multiple rounds of real hardware testing and ARM64 emulation, unexpected bugs, edge-case incompatibilities, or UI glitches may still occur.
> 2. **Strict Camera Model & Firmware Requirement**: This SD-card payload is **exclusively for the Panasonic LUMIX DC-S9 (`MC8259`) running Firmware `Ver. 2.1` (`FW 0210`) ONLY**. **NEVER** attempt to run it on any other LUMIX camera model or any other firmware version (e.g., `1.x`, `2.0`, or future firmware updates). Although the bootloader verifies 6 firmware instruction anchors before executing, cross-version use is strictly unsupported.
> 3. **Unofficial Community Project**: This repository is an independent open-source research project and is **not** affiliated with, authorized, sponsored, or endorsed by Panasonic Corporation.
> 4. **No Warranty & Assumption of Risk**: Executing custom freestanding AArch64 code inside the camera's Venus Engine RTOS carries inherent risks, including but not limited to camera freezes, SD card data loss/corruption, voided warranty, or potential hardware/software malfunction. THE SOFTWARE IS PROVIDED **"AS IS", WITHOUT WARRANTY OF ANY KIND**. **By downloading, building, copying, or using this software, you acknowledge and assume 100% of all associated risks. In no event shall the authors or contributors be liable for any direct, indirect, or consequential damages.**
> 5. **Instant Recovery**: This plugin runs purely from the SD card and volatile DRAM — **it NEVER writes to camera EEPROM or internal flash ROM**. If the camera ever freezes or behaves abnormally, simply **power off (re-seat the battery if needed) and remove `S9AUTO.BIN` from the SD card root** to restore the camera 100% to stock behavior. Always back up important photos and videos before testing.

---

## 🙏 Credits & Relationship to `wlxz-v/latent-venus`

- **`lumix-s9-hdr` is built on top of the State 8 SD-card autostart mechanism (`S9AUTO.BIN`) pioneered by [`wlxz-v/latent-venus`](https://github.com/wlxz-v/latent-venus)** for LUMIX DC-S9 (`FW 0210`), with offline hardware emulation informed by [`hesperus-project/hesperus-emulator`](https://github.com/hesperus-project/hesperus-emulator). Huge thanks to `wlxz-v` and the Venus reverse-engineering community!
- **Standalone Implementation Notice**:
  - At present, `lumix-s9-hdr` is developed and distributed as a **standalone implementation** with its own `S9AUTO.BIN` bootloader and `S9HDR.DAT` resident payload.
  - Because an SD card can only hold one `S9AUTO.BIN` at its root, placing `lumix-s9-hdr` on an SD card replaces `latent-venus`'s own `S9AUTO.BIN` on that card (no camera re-flashing is involved — swapping the files on the SD card switches back immediately).
  - For single-card convenience, `lumix-s9-hdr` already includes a `1:1` port of `latent-venus`'s **True 14-Bit Photo RAW (`S18 / 0x0112`)** toggle. **In the future, when time permits, we may explore integrating `lumix-s9-hdr` directly into `latent-venus`.**

---

## ✨ Key Features & `v0.3.2` Major Upgrades

> 🔬 **Engineering Deep-Dive**: Since `v0.2.0`, real-camera HDR synthesis time is cut nearly in half. Read **[`docs/v0.2.0-optimization-deep-dive.md`](./docs/v0.2.0-optimization-deep-dive.md)** for the full architecture breakdown (dual-core lock-free SMP, AArch64 NEON Q15 Loeffler DCT, single-cycle V8 `RBIT`, inverse-variance MLE, one-pass dual-scale alignment, de-ghosting, and academic paper / standard citations).

- **🎨 Crazy LUTs 1024 — 60fps Live-View Left Sidebar + Subdirectories + Favorites + 24×24 CJK Font (`v0.3.2`)**:
  - **60fps Real-Time Viewfinder Preview**: Long-press `LUT` to open a large-font translucent left sidebar leaving the right half of the screen live at 60fps; scrolling triggers 120ms debounced instant LUT previews, `Back` cancels and restores the pre-open LUT, and **short-pressing `LUT` inside the sidebar** commits the highlighted LUT and jumps straight into Panasonic's native LUT adjustment screen (opacity `%`, grain, contrast) without even pressing `SET`.
  - **Up to 4-Level Subdirectories & Virtual `[★ 收藏]` Favorites**: Organize `.cube` / `.cub` / `.vlt` files into folders under `A:\LUTS\` (`►`/`SET` enters, `◄` goes up), with a persistent virtual top `[★ 收藏]` folder backed by `A:\LUTS\FAVORITE.TXT` (long-press `SET` ≥450ms or press `Q` to favorite/unfavorite).
  - **24×24 Full CJK External Font (`A:\S9FONT.BIN`) & UTF-8 `TITLE` Probing**: Renders all 20,992 `U+4E00..U+9FFF` characters cleanly with baseline alignment and automatically reads UTF-8 `TITLE` headers from `.cube` files (use ASCII folder/file names on SD due to Panasonic's Shift-JIS `DFS` driver, and put Chinese/custom titles in `.cube` `TITLE "..."`).
  - **100% RAM-Only (Zero NAND / Zero EEPROM Writes)**: Supports up to 1,024 LUTs (`17³ / 33³ / 65³` tetrahedral-resampled to native `33³`) with zero-race backup-sync guard hooks (`0x11C8C4950`).
- **Decoupled HDR & LUT Menus**: `Delete + Q` exclusively opens the 12-item LUMIX-styled **In-Camera HDR Menu**; long-press `LUT` opens the **Crazy LUTs Left Sidebar**; short-press `LUT` opens Panasonic's native LUT menu on a single tap.
- **Dual-Format Streaming HDR Synthesis + Cross-Platform Ultra HDR (`v0.3.2` — iOS + Android + Xiaohongshu + LUMIX Lab)**:
  - **Native 14-Bit V8 `.RW2` HDR**: Clones the `0 EV` reference frame's EXIF, MakerNote, white balance, color matrices, and embedded previews; performs reference-anchored de-ghosting, inverse-variance MLE exposure fusion, and chroma-preserving `2×2` Bayer $C^1$ highlight rolloff into a genuine lossless Panasonic V8 `.RW2` — **natively recognized by in-camera Playback, in-camera `RAW Processing -> Real-Time LUT`, and LUMIX Lab**.
  - **Real-Time LUT `.JPG` Multi-Scale Pyramid HDR**: Improved Mertens exposure-fusion Laplacian pyramid operating directly on 3 camera-rendered LUT JPEGs (fusing the `160×120` EXIF thumbnail and full-res primary image). Can also run in **JPG-only HDR mode** when `Keep HDR RW2` is turned off.
  - **Cross-Platform Ultra HDR (`OFF / Standard / Strong`, `v0.3.2` Breakthrough)**: Menu row 11 offers `Standard (2.2–2.4 EV)` and `Strong (2.65 EV)` modes with smooth lit-surface lift, real `-EV` highlight recovery, and a $C^1$ filmic highlight shoulder to prevent flat `GM=255` overexposure. Uses a hardware-verified **2-entry `APP2 MPF` (`Primary + GainMap`) + dual `ISO/IEC 21496-1 APP2` + `GContainer` / `hdrgm:OplusScale`** layout (omitting the redundant 1440×1080 MPF2 preview so `NumberOfImages` stays `2`) — **100% LUMIX Lab deadlock-free AND natively excites HDR highlights on Apple iPhone/Mac (iOS 18+), Android, Chrome, and Xiaohongshu**!
- **Fast Fuse Mode (`v0.2.0`)**: Optional toggle on menu row 10 (`极速合成`, default `OFF`). Uses fixed-point Mertens fusion, skips auxiliary chroma AC coefficients, and copies the anchor's MPF2 preview verbatim to shave off extra JPEG fusion time while keeping full-quality pyramid fusion as the default.
- **True Dual-Core SMP & End-to-End Speedups (`v0.2.0`)**:
  - **Active 2-Core SMP on Real Hardware**: Uses `FW 0210` native RTOS helper scheduling for both **JPG (Core 0 decode ∥ Core 1 fuse+encode)** and **RW2 (2-core parallel decode/fuse/encode)**, paired with 3-frame RAM preloading (`JPG_PRELOAD`) and zero-copy `file_rename` commit. Measured on real DC-S9 hardware: 14-bit `JPG + RW2 + Ultra HDR` drops from ~40 s down to **~24–25 s**, and pure JPG HDR completes in **~5–6 s**.
  - **AArch64 NEON SIMD Across Hot Paths**: Vectorized V8 RW2 3-frame fusion/codec, JPEG IDCT/FDCT, color conversion, selective entropy-only skipping in reference-only motion zones, and unified fast 12-bit/14-bit pipelines.
  - **Upgraded De-Ghosting**: Thumbnail-guided 64-bin exposure mapping with feathered motion blending on JPEG and noise-aware tolerance rejection on RAW.
- **Native Playback Database (`CONTENTS.D00`) Sync & Instant `DFS_Rename`**: Integrates `FW 0210` `DFS_Remove / DFS_Rename` and DCF database APIs so unused bracket frames are cleanly removed from both the SD card and in-camera Playback with zero `?` broken thumbnails (or renamed in place to `_EV1..3` in milliseconds when `Save Originals` is enabled).
- **Split Real-Time HUD Progress Bars (`RW2 HDR` + `JPG HDR`)**: Displays independent top-right percentage bars for `RW2 HDR` and `JPG HDR` during fusion and cleanly restores the stock `GC355` autofocus overlay on completion so Half-Press AF works immediately.
- **Handheld Shake Alignment**: Combines live in-body image stabilization gyroscope (`BIS Gyro`) angular-velocity integration priors (with automatic block-match fallback) and LUT-invariant `1:1` edge-gradient alignment.
- **One-Click Auto-AEB Linkage & True 14-Bit RAW**: Optional 2-step calibration links `HDR = ON/AUTO` to 3-shot Exposure Bracketing and `HDR = OFF` back to Single Shot, alongside an on-the-fly **True 14-Bit Photo RAW** toggle (enabled by default).
- **38.5 MiB 3-Tier DRAM Pool**: Backed by up to `~34 MiB` DRAM output staging & input preloading, `1 MiB` coherent scratch, `1 MiB` dynamic heap arena, and seamless SD spillover for high-ISO 14-bit frames.

---

## 🚀 Complete Beginner Step-by-Step Guide (Zero Prior Experience Needed)

Follow these **5 steps** in order — even if you have never installed camera homebrew before.

### Step 1: Verify Your Camera Model & Firmware Version

1. Confirm your camera body is a **Panasonic LUMIX DC-S9** (`MC8259`).
2. Turn on the camera, press `MENU/SET` → go to the **⚙️ Setup (Wrench) tab** → select **`Version Disp.`**.
3. Confirm **`Body Firmware` reads `Ver. 2.1`** (`FW 0210`).
   - If your firmware is older than `2.1`, update to official `Ver. 2.1` first. If your firmware is newer than `2.1`, **do NOT use this plugin**.

### Step 2: Install the `wlxz-v/latent-venus` State 8 Base (One-Time Setup Per Camera)

Stock LUMIX firmware does not boot custom files from the SD card out of the box. The **[`wlxz-v/latent-venus`](https://github.com/wlxz-v/latent-venus)** project provides a one-time **State 8** activation that enables DC-S9 (`FW 0210`) to check the SD card root for `S9AUTO.BIN` at startup.

1. **If you have NEVER installed `latent-venus` State 8 on your S9**:
   - Visit the official **[`wlxz-v/latent-venus` repository](https://github.com/wlxz-v/latent-venus)** and carefully follow its documentation / beginner installation guide to activate **State 8** on your DC-S9 (`FW 0210`).
   - Once State 8 is active on your camera body, you **never** need to repeat Step 2 again, even when switching SD cards.
2. **If you ALREADY use `latent-venus` on your S9**:
   - Your camera already has State 8 enabled — skip straight to **Step 3**!

### Step 3: Download the Release Archive & Extract to Your SD Card Root

1. Format an SD card in-camera first (recommended: UHS-II V60 or fast UHS-I V30) so the standard `DCIM` folder structure is ready.
2. Open the **[GitHub Releases page](https://github.com/latteye/lumix-s9-hdr/releases)** and download **`lumix-s9-hdr-v0.3.2-fw0210.zip`**. Extracting the archive gives you the packaged files:
   - `S9AUTO.BIN` (bootloader, `~1.1 KB`, with `FNV-1a32` verification and battery-free hot reload across all hooks)
   - `S9HDR.DAT` (resident HDR + Crazy LUTs payload, `~282 KB` in `v0.3.2`, within the `288 KiB` loader cap)
   - `S9FONT.BIN` (`24×24` full CJK font, `~1.5 MB`, for crisp Chinese `.cube` `TITLE` display in the LUT sidebar)
   - `S9HDR.CFG` (default plain-text `KEY=VALUE` configuration, automatically updated when you change menu settings in-camera; **when upgrading, keep your existing `S9HDR.CFG`**)
3. Insert the SD card into your computer and copy **`S9AUTO.BIN`**, **`S9HDR.DAT`**, **`S9FONT.BIN`**, and **`S9HDR.CFG`** directly into the **top-level root directory** of the SD card (do **not** put them inside a subfolder or inside `DCIM`). To use **Crazy LUTs 1024**, create a **`LUTS\`** folder at the root (ASCII subfolders supported) and drop up to 1,024 `.cube` / `.cub` / `.vlt` files inside:

```text
SD Card Root (e.g. H:\)
├── S9AUTO.BIN      <-- Must be at the root! (Back up any existing latent-venus S9AUTO.BIN first)
├── S9HDR.DAT       <-- Must be at the root!
├── S9FONT.BIN      <-- 24×24 CJK external font for Chinese .cube TITLE display
├── S9HDR.CFG       <-- Default HDR menu settings (updated automatically when changed in-camera)
├── S9HDR.TXT       <-- (Auto-created) Boot & HDR fusion diagnostic log
├── S9LUT.TXT       <-- (Auto-created) Crazy LUTs scan & RAM-injection diagnostic log
├── LUTS\           <-- (Optional) Put up to 1,024 .cube / .cub / .vlt files (ASCII subdirs + FAVORITE.TXT supported)
└── DCIM\
    └── 100_PANA\   <-- Standard camera photo directory
```

4. Safely eject the SD card and insert it back into your LUMIX DC-S9.

### Step 4: Power On & Open the In-Camera HDR Menu

1. Switch the camera **ON** into normal Photo Live View and **wait ~6 seconds** (the background service initializes ~6 seconds after boot whenever video recording is idle, and enables True 14-Bit RAW by default).
2. While in Photo Live View:
   - **Press `🗑️ Delete + Q` together** (the default shortcut; configurable to single-press `Delete` or `Q`) to open the **In-Camera HDR Menu**;
   - When `LUTS\` contains at least 1 LUT file, **long-press the physical `LUT` button (`>= 350ms`)** (or `Delete + LUT`) to jump straight into **Crazy LUTs 1024**, while **short-press `LUT` (`< 350ms`)** opens Panasonic's native LUT menu as usual.
3. The LUMIX-styled dual-tab overlay menu will appear:
   - **Left-Rail Tab Switching**: Press **`◄` (Left)** inside either tab to move focus onto the left vertical tab rail (amber frame), use **`▲ / ▼`** to switch between **`拍照` (HDR)** and **`LUT` (1024 LUTs)**, and press **`►` or `MENU/SET`** to enter the content list (`DISP` / `LUT` also toggle tabs).
   - **HDR Tab**: `▲ / ▼` moves across the 12 rows (`[1/2]` and `[2/2]`), `◄ / ►` / dials cycle options, `MENU/SET` triggers calibration or manual fusion.
   - **LUT Tab**: `▲ / ▼` steps by 1, `►` / dials jump `±10` rows, `MENU/SET` hot-loads the selected LUT with instant Live-View preview, `Q` rescans `LUTS\`, and `[OFF]` restores the stock built-in LUT.
   - **`🗑️ Delete / Back` or Half-Press Shutter**: Save settings to `S9HDR.CFG` and return immediately to Live View.

### Step 5: Enable HDR Mode, Set Up 3-Shot AEB & Shoot HDR!

For data safety in the `v0.1.0` initial release, the plugin ships with conservative opt-in defaults: **`HDR 开关` (`HDR_MODE`) = `关闭` (`OFF`)** and **`保留包围原图` (`SAVE_ORIGINALS`) = `保留 (_EV1..3)` (`1`)**. Before shooting your first HDR bracket, open the plugin menu (`Delete + Q`) and switch Row 1 (**`HDR 开关`**) to **`开启` (`ON`)** or **`自动` (`AUTO`)**, then choose either AEB workflow below:

#### Option A: Manual Camera AEB Setup (Simplest — Works Out of the Box)
1. In the plugin menu, set **`HDR 开关`** to **`开启` (`ON`)** (or `自动`) and exit to save.
2. Set your S9's Drive Mode to **AE Bracket (`3 shots · ±1 EV`, `±2 EV`, or `±3 EV`)** — pairing it with High-Speed Burst + Electronic Shutter is recommended so all 3 frames fire in a split second.
3. Set Image Quality to **`RAW+FINE`** (or set **`保留 HDR RW2` = `关闭 (仅JPG极速)`** in our menu and shoot **`FINE` JPEG-only** for ultra-fast LUT-JPEG HDR!).
4. Frame a high-contrast scene, half-press the shutter to lock AF, and **hold the shutter button until all 3 bracket shots complete**.

#### Option B: One-Click Auto-AEB Linkage (`一键联动机内AEB` — One-Time 2-Step Calibration)
Want the camera to **automatically switch into 3-shot AEB** when HDR is `ON/AUTO` and **automatically return to Single Shot** when HDR is `OFF`?
1. Put the camera in normal **Single Shot** drive mode first.
2. Open the HDR plugin menu, highlight Row 3 (**`一键联动机内AEB`**, default `关闭`), and press **`MENU/SET`** once (this enables Auto-AEB and starts calibration Step 1, changing status to `第2步:开AEB点SET`).
3. Exit the plugin menu, switch your camera's Drive Mode to **3-shot AE Bracket (e.g. `3F · ±2 EV`)**, reopen the plugin menu, highlight **`一键联动机内AEB`**, and press **`MENU/SET`** a second time (status changes to `已联动机内AEB`). Your `AEB_MAP` is saved permanently to `S9HDR.CFG`!

#### Progress HUD & Native Camera Playback
- ~2 seconds after releasing the shutter on a 3-shot bracket, the plugin strictly verifies EXIF `ExposureMode == 2` (`Auto bracket`), MakerNote burst sequence, capture timestamp intervals, and EV symmetry (ordinary single shots are never merged or deleted), then executes transactional synthesis:
  - Split **`RW2 HDR`** and **`JPG HDR`** percentage progress bars appear in the top-right corner, then automatically close ~4 seconds after completion while restoring the stock autofocus overlay.
- **Playback & File Naming**:
  - The merged HDR `.JPG` and `.RW2` take the **official camera filename of the 3rd (last) bracketed shot** (e.g., shooting `P1020101..103` produces `P1020103.JPG` + `P1020103.RW2`), so **pressing the camera's `▶ Playback` button displays the merged HDR image immediately**, and you can run **in-camera `RAW Processing -> Real-Time LUT`** directly on `P1020103.RW2`!
  - If **Save Originals (`保留包围原图`)** is `ON` (`v0.1.0` default), all 3 originals are atomically backed up on the SD card as `*_EV1`, `*_EV2`, and `*_EV3` (with automatic rollback if any backup or write fails) while Playback cleanly displays only the final merged slot.
  - If **Save Originals (`保留包围原图`)** is set to `OFF`, temporary outputs are validated and committed to the final slot first, and only after verification are the first two bracketed shots removed from both the SD card and the camera's in-RAM Playback database (`CONTENTS.D00` / `FILEINFO.TBL`), leaving zero broken thumbnails.

---

## 📋 Menu Reference (HDR Tab: 12 Items + LUT Tab: 1,024 Slots)

| Page | Menu Label (CN) | Options (**Bold** = Default) | Description |
| :---: | :--- | :--- | :--- |
| `[1/2]` | **HDR 开关** (HDR Mode) | **`关闭` (OFF)** / `自动` (AUTO) / `开启` (ON) | Master HDR synthesis switch (opt-in `OFF` by default; set to `ON` or `AUTO` to merge brackets). |
| `[1/2]` | **包围曝光跨度 (3张)** (3-Shot EV) | **`自动识别` (AUTO)** / `+/-1 EV` / `+/-2 EV` / `+/-3 EV` | 3-shot brackets use exact EXIF EVs; 5/7-shot brackets pick the matching `0/-/+` trio. |
| `[1/2]` | **一键联动机内AEB** (Auto-AEB Link) | **`关闭` (OFF)** / `未校准(点SET)` / `已联动机内AEB` | Conservative default `OFF`; Left/Right toggles link, `MENU/SET` runs 2-step calibration. |
| `[1/2]` | **真 14-Bit RAW** (True 14-Bit RAW) | **`开启 (真14位)`** / `关闭 (原厂12位)` | Live toggle for True 14-Bit still-photo ADC readout (`S18 / 0x0112`). |
| `[1/2]` | **保留 HDR RW2** (Keep HDR RW2) | **`开启 (JPG+RW2)`** / `关闭 (仅JPG极速)` | Set to `关闭` to skip RAW completely and merge 3 LUT JPEGs in ~5–6 seconds on hardware. |
| `[1/2]` | **保留包围原图** (Save Originals) | `不保留 (仅留成片)` / **`保留 (_EV1..3)`** | Default preserves originals as `_EV1.._EV3`; switch to `不保留` once comfortable. |
| `[1/2]` | **手持防抖对齐** (Handheld Align) | `关闭` (OFF) / `陀螺仪` (Gyro) / **`像素精配准` (Fine)** | Supports live BIS gyro priors (with automatic block-match fallback) and 1:1 edge-gradient ROI matching. |
| `[1/2]` | **运动去鬼影** (De-Ghosting) | `关闭` (OFF) / **`标准` (Standard)** / `强力` (Strong) | JPEG uses available camera thumbnails to estimate exposure differences and feather moving regions into the reference. Large images without usable thumbnails retain chroma detection. RAW rejects inconsistent samples using noise and exposure tolerances. Strong can reduce denoising and dynamic range in moving areas. |
| `[2/2]` | **菜单唤醒按键** (Wake Shortcut) | `删除` / **`删除+Q`** / `Q` | Customizes the Live-View shortcut that opens this menu (default `删除+Q`, zero single-key conflict). |
| `[2/2]` | **极速合成** (Fast Fuse, `v0.2.0`) | **`关闭` (OFF)** / `开启` (ON) | Enables fixed-point Mertens fusion, auxiliary chroma-AC skipping, and verbatim anchor MPF2 preview copy for faster JPEG fusion. |
| `[2/2]` | **Ultra HDR** (`v0.3.2`) | **`关闭` (OFF)** / `标准` (Standard) / `强力` (Strong) | Emits a 2-entry `APP2 MPF` (`Primary + GainMap`) + dual `ISO/IEC 21496-1` + `GContainer`/`OplusScale` Gain Map with filmic highlight shoulder — native HDR on **iPhone/Mac, Android, Chrome & Xiaohongshu** with zero **LUMIX Lab** deadlock. |
| `[2/2]` | **立即合成最近3张 [测试]** (Fuse Last 3 [Test]) | Press `MENU/SET` | Manually triggers HDR fusion on the latest 3 shots in the active DCIM folder (for testing). |

---

## 🛠️ Troubleshooting & FAQ

- **Q1: Pressing `Delete + Q` does not open the HDR menu?**
  1. Wait at least **6 seconds** after turning the camera on, and ensure you are in **Photo Live View** (not recording video, not in Playback, and with stock LUMIX menus closed).
  2. Check the SD card root on a computer for `S9HDR.TXT`:
     - **No `S9HDR.TXT` at all**: `S9AUTO.BIN` did not run — verify `S9AUTO.BIN` and `S9HDR.DAT` are in the root directory of the SD card, your firmware is `Ver. 2.1 (FW 0210)`, and `wlxz-v/latent-venus` State 8 was installed in Step 2.
     - **`S9HDR.TXT` exists**: Open it in a text editor and check `STATUS=` and `MENU_HOOK=INSTALLED` (keep `MODE=MENU` in `S9HDR.CFG`; diagnostic `MODE=CHECK` is strictly read-only and skips installing the menu hook).
  3. If a stock camera setting intercepts the wake trigger across power cycles (per `wlxz-v/latent-venus` v1.0.6 guidance): power off, remove the SD card and battery for ~30 seconds, boot once without the SD card, then power off and reinsert the SD card.
- **Q2: Nothing merged after pressing the shutter?**
  1. Open the menu (`Delete + Q`) and verify Row 1 (**`HDR 开关`**) is set to **`开启` (`ON`)** or **`自动` (`AUTO`)** (`v0.1.0` defaults to `OFF`).
  2. Make sure your camera is in **AE Bracket** mode and all **3 bracketed frames** actually fired (ordinary single shots are intentionally ignored by the EXIF bracket guard; if tapping the shutter only fired 1 frame in AEB mode, hold the shutter button until all 3 frames complete, or enable single-press bracket burst in the stock LUMIX menu).
- **Q3: Does Ultra HDR work on iPhone / Mac, Android, Xiaohongshu, AND LUMIX Lab simultaneously?**
  - **Yes!** Hardware testing in `v0.3.2` confirmed that LUMIX Lab only deadlocks on **`MPF NumberOfImages = 3`**. When `Ultra HDR` is enabled, the firmware omits the redundant `1440×1080` MPF2 preview and writes a clean **2-entry `APP2 MPF` (`Primary + GainMap`) + dual `ISO/IEC 21496-1 APP2`** layout — verified deadlock-free in DC-S9 Playback and **LUMIX Lab**, while lighting up HDR highlights natively across **iOS 18+ / macOS Photos, Android, Chrome, and Xiaohongshu**.
- **Q4: How do I disable or completely uninstall the plugin?**
  - Delete `S9AUTO.BIN` and `S9HDR.DAT` from the SD card root (or insert any other SD card) and power-cycle the camera. Nothing is ever modified in internal flash or EEPROM.

---

## 💻 Architecture & Building from Source

### Repository Layout

- `include/s9hdr/` & `src/`: Zero-dependency pure **C11** cross-platform core library (Panasonic 12/14-bit V8 lossless RW2 streaming codec, Baseline 4:2:2 LUT-JPEG codec & Mertens Laplacian pyramid, 16-bit linear DNG writer, handheld alignment, lock-free Dual-Core SMP pipeline) + desktop `s9hdr` CLI.
- `platform/venus/`: Freestanding AArch64 runtime & DC-S9 `FW 0210` platform layer (anchor & EEPROM write guards, RTOS file I/O bridge, `ABGR8888` Chinese OSD menu & split progress HUD, Auto-AEB linkage, True 14-Bit RAW).
- `tools/`:
  - `build_sd_pack.py`: Compiles `sd_root/S9AUTO.BIN` + `sd_root/S9HDR.DAT` via `zig cc` (`aarch64-freestanding-none -mcpu=cortex_a53+neon`).
  - `gen_cjk_glyphs.py`: Reproducibly generates the `18×18` 1bpp Chinese glyph table (`platform/venus/s9_cjk_glyphs.h`).
- `tests/`:
  - `test_s9hdr.c`: Host C11 unit & end-to-end test suite (bit-exact V8 round-trip, de-ghosting, chroma-safe rolloff, 2-thread SMP bit-exactness, `< 464 KiB` heap ceiling).
  - `test_unicorn_aarch64.py`: Offline ARM64 Unicorn Engine emulation & hardware safety suite (`0x10F810000..0x10F9163FF` EEPROM write-trap, `8 KiB` RTOS stack watermark, Dual-Core SMP preemption, and `DISP1` Live-View safety).

### 1. Build & Test Desktop CLI (`s9hdr`)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --output-on-failure -C Release
```

**Desktop CLI Examples:**
```bash
# Inspect IFD0 / EXIF / V8 strip metadata of any DC-S9 RW2
./build/s9hdr inspect P1022946.RW2

# Merge 3 bracketed RW2s into a native 14-bit V8 HDR RW2 (compatible with in-camera Real-Time LUT!)
./build/s9hdr fuse -o P1022948_HDR.RW2 --align block --deghost 1.0 --tonemap rolloff --mem-report \
  P1022946.RW2 P1022947.RW2 P1022948.RW2

# Or export a 16-bit linear Bayer DNG 1.4 for desktop RAW editors
./build/s9hdr fuse -o merged_hdr.dng --align block P1022946.RW2 P1022947.RW2 P1022948.RW2
```

### 2. Cross-Compile SD Card Pack & Run ARM64 Emulation Suite

Requires Python 3.10+ and [Zig](https://ziglang.org/) (`zig cc` AArch64 cross-compiler), plus `pip install unicorn` for ARM64 CPU emulation:

```bash
# Build sd_root/S9AUTO.BIN, sd_root/S9HDR.DAT, sd_root/S9FONT.BIN, and sd_root/lumix-s9-hdr-v0.3.2-fw0210.zip
python tools/build_sd_pack.py

# Run all 9 AArch64 Unicorn hardware-safety & functional emulation scenarios
python tests/test_unicorn_aarch64.py

# Check RAW instruction counts, residuals and neutral JPEG motion with the matching build map
python tests/bench_hdr.py
```

The benchmark uses pre-aligned synthetic frames with alignment disabled. `kernel` estimates instructions in the three-frame NEON kernel; `job` includes self-test, codecs and simulated I/O. Compare builds made with the same toolchain. Small frames amplify setup costs; instruction counts are not camera timings.

The JPEG benchmark also checks that decoding the next row starts before the first row finishes encoding and that single- and dual-core outputs match byte for byte. For unshifted 4:2:2 auxiliary frames, the decoder reads entropy codes without reconstructing pixels inside fully reference-only regions, retaining neighboring blocks for the contrast filter.

---

## 📄 License

Starting from **`v0.3.2`**, this project is licensed under the **GNU General Public License v3.0 (`GPL-3.0`)**, `Copyright (c) 2026-2027 latteye`. See [`LICENSE`](./LICENSE) for the full license text.

> **Copyleft Notice**: Any redistributed derivative work, modified firmware payload, or integrated product built on this codebase must also be licensed under **`GPL-3.0`** with full corresponding source code disclosed.

