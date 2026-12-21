# parcel_sorting — Parcel Sorting GUI for R1 + GHand5

Standalone GUI for the parcel-sorting application (快递分拣), independent of the
other script folders under `scripts` — no imports from sibling script
folders; only `config` and the GHand Python SDK are shared.

Functionality inherited from `GHand-R1-real/control_r1ghand_gui_direct.py`:

| Feature | Where |
| --- | --- |
| Sync real R1 (13-DOF bridge, triple-validated enable) | `main_process/r1_service.py` |
| Connect left / right GHand5 (NIC refresh, bus scan, slave offset, right-hand-master rule, keepalive + WKC monitor) | `main_process/hand_service.py` |
| Quick presets: left open / right open | `main_process/hand_service.py` |
| **NEW** dexterity test: 4-finger gentle curl (thumb untouched), left and right, abortable | `main_process/hand_service.py` |
| R1 head camera streams: panorama (img) / left eye / right eye | `main_process/camera_service.py` |
| Head+waist calibration reference pose: save current / go to reference (panel sits at the top of the arm tab, as in the original GUI) | `main_process/head_ref_service.py` |
| **NEW** 设置原点 / 返回原点: persistent home pose (10 arm joints + waist, same file as the original GUI) with ~2 s smoothstep return and sliders that follow the motion | `main_process/home_service.py` |
| 13-DOF arm sliders with velocity-limited ramp (no jerky motion, 不能猛冲) | `main_process/r1_service.py` + `renderer/panels.py` |
| Error analysis | `main_process/error_service.py` + `renderer/error_window.py` |

## Run

From the repository root, run the following command.

```bash
python3 scripts/parcel_sorting/main.py
```

(Needs the GHand SDK importable — `~/GHand-Python-SDK-V2.0.1/src` on PYTHONPATH —
and the R1 arm bridges running for the sync/analysis features.)

## Look & feel — industrial HMI console

The UI is an industrial control-panel style (工业 HMI 风): dark charcoal
ground, amber accents, color-coded status LEDs paired with text, a
title-bar + footer strip with a live clock — the look of a machine console
rather than a desktop app.  All colors live in `renderer/theme.py`.

UI chrome (buttons, tabs, labels, statuses) is Chinese; the *content* of
error messages stays English on purpose (per requirement 具体关节名不用中文写).

The arm page (手臂 13 DOF) keeps the original GUI's layout: the
标定参考位（头部+腰部，手眼标定用） frame with 📌 记住当前位 / 🎯 回参考位
buttons sits at the top, below it the 原点 frame (🏠 设置原点 / ↩ 返回原点,
same semantics as the original's pico_row_home), and the 13 joints below are
one vertical column of rows — full joint name + one horizontal slider per row
(resolution 0.001, slider expands to fill the row).

GUI ↔ robot sync behaves like the original: enabling sync snaps the sliders
to the real robot pose once; afterwards the sliders show the commanded
targets (they are not continuously overwritten from feedback, so a drag is
never fought by the 20 ms timer). Real pose is mirrored back into the sliders
only while the robot is externally driven — during 返回原点 (every 33 ms, like
the original's `_pico_return_tick`) and after 回参考位.

## Architecture — Electron-style main / renderer / IPC

```
scripts/parcel_sorting/
├── main.py                      # entry: builds services + renderer
├── main_process/                # "main process" — native services, NO Tk
│   ├── ipc.py                   # IpcBus (ipcMain/ipcRenderer equivalent)
│   ├── r1_service.py            # R1 SHM bridge, 100 Hz ramp, watchdog
│   ├── hand_service.py          # GHand5 EtherCAT worker + dexterity test
│   ├── camera_service.py        # gst-launch-1.0 stream processes
│   ├── head_ref_service.py      # calibration reference save/go
│   ├── home_service.py          # 设置原点/返回原点 (persistent, ~2 s return)
│   └── error_service.py         # English error analysis (fixed)
├── renderer/                    # "renderer process" — pure Tk UI
│   ├── app.py                   # main window + drain pump
│   ├── panels.py                # Connection / Arm(+HeadRef) / Camera panels
│   └── error_window.py          # error analysis view
└── data/head_ref.json           # saved calibration reference pose
```

* `IpcBus.invoke(channel, payload)` — renderer → main, synchronous and cheap
  (never blocks on hardware; long ops are queued to worker threads).
* `IpcBus.emit(channel, payload)` — main → renderer, thread-safe outbox.
  The renderer pumps `bus.drain()` from a `root.after(50)` timer, so all UI
  updates run on the Tk thread while services run on their own threads.

## Safety: smooth motion (不能猛冲)

* Slider changes only update **targets**; a 100 Hz ramp thread interpolates
  toward them with per-joint velocity limits (arm 0.6 rad/s, head/waist
  0.35 rad/s) and flushes the SHM only on change.
* Enabling R1 sync requires triple validation: state SHM readable + not
  all-zero + heartbeat fresh. Targets then snap to the **real** robot pose so
  the robot never jumps toward stale zeros; on any failure, sends stay blocked.
* A watchdog disables sync if the bridge stops bumping the heartbeat.
* 返回原点 (home.go) goes through the same ramp plus the original GUI's
  60 × 33 ms smoothstep interpolation; it enables sync first if needed
  (triple-validated) and aborts if the heartbeat is lost mid-return. The
  original GUI flushed mode=1 even with an unreadable bridge state — this one
  refuses instead. 设置原点 (home.save) validates state + heartbeat before
  saving, exactly like the original.

## Error analysis — fixes vs. the original

The original `error_analyzer.py` had two problems, both fixed here:

1. **Per-joint errors were suppressed exactly when they matter.** The original
   gated every joint-level message behind `if state == 1:` (hand RUNNING).
   During a protective stop or abnormal run the user got no information about
   *which* joint(s) faulted. Now joint-level errors report in **every** hand
   state, grouped by joint name (one line per transition category).
2. **Chinese names.** All output is English: R1 slots use real joint names
   (`left_shoulder_pitch`), hand sides are `Left hand` / `Right hand`, hand
   joints carry a description (`index_pip (index PIP)`), and ErrorCode /
   State names come straight from the SDK enum (`MOTOR_STALL`,
   `PROTECTIVE_STOPPED`, ...) so the description always matches the firmware.

## Dexterity test

Per hand: open preset → curl the 4 fingers (index/middle/ring/little PIP+MCP,
~0.4–0.55 rad, low speed 40 / low torque 60) → hold 1.5 s → release to open.
The thumb is never touched. Abortable at any stage; abort releases to open.
