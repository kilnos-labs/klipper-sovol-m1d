# Klipper for the Sovol M1D

This is the Klipper that runs on the Sovol M1D: Klipper v0.13.0-407
(0ba01beaa858) with its full history, and Sovol's changes on top as one
commit, taken from a printer with updates up to 2026-11-26.

12 of the 21 klippy modules Sovol added have no license notice. They are
included because klippy loads them as part of itself, so Klipper's GNU
GPLv3 (see [COPYING](COPYING)) should cover them. All are in
`klippy/extras/`: `axis_limit.py`, `chess_step_calc.py`,
`hot_bed_check.py`, `hot_bed_height_check.py`, `nozzle_camera_snap.py`,
`nozzle_tool_xy_offset.py`, `nozzle_tool_zero_xy.py`,
`thermal_adjust.py`, `tool_x_y_check.py`, `tools_calibrate.py`,
`user_config.py` and `x_rot_calc_store.py`.

Klipper's own README follows.

---

Welcome to the Klipper project!

[![Klipper](docs/img/klipper-logo-small.png)](https://www.klipper3d.org/)

https://www.klipper3d.org/

The Klipper firmware controls 3d-Printers. It combines the power of a
general purpose computer with one or more micro-controllers. See the
[features document](https://www.klipper3d.org/Features.html) for more
information on why you should use the Klipper software.

Start by [installing Klipper software](https://www.klipper3d.org/Installation.html).

Klipper software is Free Software. See the [license](COPYING) or read
the [documentation](https://www.klipper3d.org/Overview.html). We
depend on the generous support from our
[sponsors](https://www.klipper3d.org/Sponsors.html).
