import os
import json
import logging
import math

OFFSET_LIMIT_EPSILON = 1.e-9


class NozzleToolXYOffset:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        # User/session G-code origin saved across RESUME.  This is separate
        # from per-tool offsets, which live only in ToolGcodeTransform.
        self.resume_offset = None

        self.img_dir = config.get('img_dir', '/home/sovol/klipper/imgs')
        self.result_prefix = 'tool_offset_result_'
        self.max_abs_xy_offset = config.getfloat(
            'max_abs_xy_offset', 1.4, above=0.)

        self.gcode.register_command(
            'INIT_T0_REFERENCE',
            self.cmd_INIT_T0_REFERENCE,
            desc="Check or initialize T0 reference image"
        )
        self.gcode.register_command(
            'SHOW_TOOL_OFFSETS',
            self.cmd_SHOW_TOOL_OFFSETS,
            desc="Show current runtime tool XY offsets"
        )
        self.gcode.register_command(
            'LOAD_TOOL_OFFSET_RESULT',
            self.cmd_LOAD_TOOL_OFFSET_RESULT,
            desc="Load external calculated tool XY offset result from json"
        )
        self.gcode.register_command(
            'APPLY_TOOL_OFFSET',
            self.cmd_APPLY_TOOL_OFFSET,
            desc="Apply current runtime tool XY offset to printer config"
        )
        self.gcode.register_command(
            'SYNC_ACTIVE_TOOL_OFFSET_RUNTIME',
            self.cmd_SYNC_ACTIVE_TOOL_OFFSET_RUNTIME,
            desc="Re-apply active tool XY/Z offset into current gcode session"
        )
        self.gcode.register_command(
            'APPLY_ALL_TOOL_OFFSETS',
            self.cmd_APPLY_ALL_TOOL_OFFSETS,
            desc="Apply runtime offsets of all tools to printer config"
        )
        self.gcode.register_command(
            'DUMP_TOOL_OFFSETS_TO_APPLY',
            self.cmd_DUMP_TOOL_OFFSETS_TO_APPLY,
            desc="Show what values will be applied to config"
        )
        self.gcode.register_command(
            'ZERO_TOOL_XY_OFFSET',
            self.cmd_ZERO_TOOL_XY_OFFSET,
            desc="Zero runtime XY offset of a tool"
        )

        logging.info("NozzleToolXYOffset plugin loaded (external-json mode)")

    def _img_path(self, nozzle):
        return os.path.join(self.img_dir, f'nozzle_{nozzle}.jpg')

    def _ref_img_t0_path(self):
        return os.path.join(self.img_dir, 'ref_nozzle_0.jpg')

    def _result_path(self, nozzle):
        return os.path.join(self.img_dir, f'{self.result_prefix}{nozzle}.json')

    def _find_tool_obj(self, nozzle_number):
        for name, obj in self.printer.lookup_objects():
            has_offsets = hasattr(obj, 'gcode_x_offset') and hasattr(obj, 'gcode_y_offset')
            if not has_offsets:
                continue

            if hasattr(obj, 'tool_number'):
                try:
                    if int(obj.tool_number) == int(nozzle_number):
                        return obj
                except Exception:
                    pass

            obj_name = getattr(obj, 'name', None)
            if obj_name in (f"T{nozzle_number}", f"tool T{nozzle_number}"):
                return obj

        return None

    def _get_runtime_offsets(self, nozzle_number):
        tool_obj = self._find_tool_obj(nozzle_number)
        if tool_obj is None:
            raise self.printer.command_error(
                f"[Vision][ERROR] could not find tool object for nozzle/tool {nozzle_number}"
            )

        x = tool_obj.gcode_x_offset if tool_obj.gcode_x_offset is not None else 0.0
        y = tool_obj.gcode_y_offset if tool_obj.gcode_y_offset is not None else 0.0
        z = getattr(tool_obj, 'gcode_z_offset', 0.0)
        z = z if z is not None else 0.0
        return tool_obj, float(x), float(y), float(z)

    def _get_homing_xyz(self):
        gcode_move = self.printer.lookup_object('gcode_move', default=None)
        if gcode_move is None:
            return None
        try:
            homing = gcode_move.get_status()['homing_origin']
            return [float(homing[0]), float(homing[1]), float(homing[2])]
        except Exception:
            return None

    def _apply_runtime_tool_transform(self, tool_obj, axes='XYZ'):
        toolchanger = self.printer.lookup_object('toolchanger', default=None)
        if toolchanger is None:
            raise self.printer.command_error(
                "[Vision][ERROR] toolchanger not available")
        toolchanger.set_tool_offset_transform(tool_obj, axes)

    def _apply_tool_offset_to_config(self, nozzle_number, include_z=False):
        tool_obj, x, y, z = self._get_runtime_offsets(nozzle_number)
        section = f"tool T{nozzle_number}"
        configfile = self.printer.lookup_object('configfile')

        try:
            configfile.set(section, 'gcode_x_offset', f"{x:.9f}")
            configfile.set(section, 'gcode_y_offset', f"{y:.9f}")
            if include_z:
                configfile.set(section, 'gcode_z_offset', f"{z:.6f}")
        except Exception as e:
            raise self.printer.command_error(
                f"[Vision][ERROR] failed to write config section [{section}]: {e}"
            )

        tool_name = getattr(tool_obj, 'name', f'T{nozzle_number}')
        return tool_name, x, y, z, section

    def cmd_INIT_T0_REFERENCE(self, gcmd):
        ref_path = self._ref_img_t0_path()
        img_t0 = self._img_path(0)

        if os.path.exists(ref_path):
            gcmd.respond_info(f"[Vision] T0 reference already exists: {ref_path}")
            return

        if not os.path.exists(img_t0):
            raise self.printer.command_error(
                f"[Vision][ERROR] missing current T0 image: {img_t0}. Please capture nozzle_0.jpg first."
            )

        try:
            with open(img_t0, "rb") as src, open(ref_path, "wb") as dst:
                dst.write(src.read())
        except Exception as e:
            raise self.printer.command_error(
                f"[Vision][ERROR] failed to initialize T0 reference: {e}"
            )

        gcmd.respond_info(f"[Vision] T0 reference initialized: {ref_path}")

    def cmd_SHOW_TOOL_OFFSETS(self, gcmd):
        lines = ["[Vision] Current runtime tool offsets:"]
        found = False
        for _, obj in self.printer.lookup_objects():
            if hasattr(obj, 'gcode_x_offset') and hasattr(obj, 'gcode_y_offset'):
                name = getattr(obj, 'name', '?')
                x = obj.gcode_x_offset if obj.gcode_x_offset is not None else 0.0
                y = obj.gcode_y_offset if obj.gcode_y_offset is not None else 0.0
                lines.append(f"  {name}: X={x:.6f}, Y={y:.6f}")
                found = True

        if not found:
            lines.append("  (no tool object with gcode_x_offset found)")
        gcmd.respond_info("\n".join(lines))

    def cmd_ZERO_TOOL_XY_OFFSET(self, gcmd):
        nozzle_number = gcmd.get_int('NOZZLE', None)
        if nozzle_number is None:
            raise gcmd.error("NOZZLE parameter required")
        tool_obj, old_x, old_y, _ = self._get_runtime_offsets(nozzle_number)
        tool_obj.gcode_x_offset = 0.0
        tool_obj.gcode_y_offset = 0.0
        toolchanger = self.printer.lookup_object('toolchanger', default=None)
        if toolchanger is not None:
            toolchanger.refresh_tool_offset_transform(tool_obj)
        gcmd.respond_info(
            "[Vision] Tool T%d XY offset cleared: "
            "X %.6f -> 0.000000, Y %.6f -> 0.000000"
            % (nozzle_number, old_x, old_y))

    def cmd_DUMP_TOOL_OFFSETS_TO_APPLY(self, gcmd):
        include_z = gcmd.get_int('INCLUDE_Z', 0) == 1
        lines = ["[Vision] Runtime tool offsets to apply into config:"]
        found = False
        for nozzle_number in range(1, 7):
            try:
                _, x, y, z = self._get_runtime_offsets(nozzle_number)
                if include_z:
                    lines.append(f"  [tool T{nozzle_number}] X={x:.3f}, Y={y:.3f}, Z={z:.6f}")
                else:
                    lines.append(f"  [tool T{nozzle_number}] X={x:.3f}, Y={y:.3f}")
                found = True
            except Exception:
                pass

        if not found:
            lines.append("  (no tool offsets found)")
        lines.append("[Vision] Runtime values only. Run APPLY_... and SAVE_CONFIG to persist.")
        gcmd.respond_info("\n".join(lines))

    def cmd_LOAD_TOOL_OFFSET_RESULT(self, gcmd):
        nozzle_number = gcmd.get_int('NOZZLE', None)
        if nozzle_number is None:
            nozzle_number = gcmd.get_int('TOOL', None)
        if nozzle_number is None:
            raise self.printer.command_error("[Vision][ERROR] missing NOZZLE or TOOL parameter")

        result_path = self._result_path(nozzle_number)
        if not os.path.exists(result_path):
            raise self.printer.command_error(
                f"[Vision][ERROR] result file not found: {result_path}"
            )

        try:
            with open(result_path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception as e:
            raise self.printer.command_error(
                f"[Vision][ERROR] failed to read result json: {e}"
            )

        if not data.get("ok", False):
            raise self.printer.command_error(
                f"[Vision][ERROR] external calc failed: {data.get('error', 'unknown error')}"
            )

        x_mm = float(data["x_mm"])
        y_mm = float(data["y_mm"])
        dx_px = float(data["dx_px"])
        dy_px = float(data["dy_px"])
        scoreA = float(data.get("scoreA", data.get("fit_scoreA", 0.0)))
        scoreB = float(data.get("scoreB", data.get("fit_scoreB", 0.0)))

        offset_x = gcmd.get_float('OFFSET_X', 0.0)
        offset_y = gcmd.get_float('OFFSET_Y', 0.0)

        final_x = x_mm + offset_x
        final_y = y_mm + offset_y

        if nozzle_number == 0:
            gcmd.respond_info(
                f"[Vision] T0 drift check from external result: dx_px={dx_px:.3f}, dy_px={dy_px:.3f}, "
                f"X={x_mm:.6f}mm, Y={y_mm:.6f}mm"
            )
            return

        if not math.isfinite(final_x) or not math.isfinite(final_y):
            raise self.printer.command_error(
                "[Vision][ERROR] final tool XY offset is not finite")
        if (abs(final_x) > self.max_abs_xy_offset + OFFSET_LIMIT_EPSILON
                or abs(final_y) >
                self.max_abs_xy_offset + OFFSET_LIMIT_EPSILON):
            raise self.printer.command_error(
                "[Vision][ERROR] final T%d-to-T0 XY offset exceeds %.3fmm: "
                "X=%.6fmm, Y=%.6fmm. Please clean the nozzle, check tool "
                "movement, and recalibrate."
                % (nozzle_number, self.max_abs_xy_offset,
                   final_x, final_y))

        tool_obj = self._find_tool_obj(nozzle_number)
        if tool_obj is None:
            raise self.printer.command_error(
                f"[Vision][ERROR] could not find tool object for nozzle/tool {nozzle_number}"
            )

        old_x = tool_obj.gcode_x_offset if tool_obj.gcode_x_offset is not None else 0.0
        old_y = tool_obj.gcode_y_offset if tool_obj.gcode_y_offset is not None else 0.0

        tool_obj.gcode_x_offset = final_x
        tool_obj.gcode_y_offset = final_y
        toolchanger = self.printer.lookup_object('toolchanger', default=None)
        if toolchanger is not None:
            toolchanger.refresh_tool_offset_transform(tool_obj)

        tool_name = getattr(tool_obj, 'name', f'T{nozzle_number}')
        offset_info = ""
        if offset_x != 0.0 or offset_y != 0.0:
            offset_info = f", OFFSET_X={offset_x:.6f}, OFFSET_Y={offset_y:.6f}"
        gcmd.respond_info(
            f"[Vision] {tool_name} external result loaded: dx_px={dx_px:.3f}, dy_px={dy_px:.3f}, "
            f"scoreA={scoreA:.3f}, scoreB={scoreB:.3f}, "
            f"X={x_mm:.6f}mm, Y={y_mm:.6f}mm{offset_info}\n"
            f"[Vision] Updated runtime {tool_name} offsets: "
            f"X {old_x:.6f} -> {tool_obj.gcode_x_offset:.6f}, "
            f"Y {old_y:.6f} -> {tool_obj.gcode_y_offset:.6f}\n"
            f"[Vision] Runtime only; run APPLY_TOOL_OFFSET or "
            f"APPLY_ALL_TOOL_OFFSETS before SAVE_CONFIG."
        )

    def cmd_SYNC_ACTIVE_TOOL_OFFSET_RUNTIME(self, gcmd):
        save = gcmd.get_int('SAVE', 0)
        apply_offset = gcmd.get_int('APPLY', 0)
        move = gcmd.get_int('MOVE', 0)
        move_speed = gcmd.get_float('MOVE_SPEED', 150.0, above=0.)
        axes = gcmd.get('AXES', 'XYZ').upper()
        if not axes or any(axis not in 'XYZ' for axis in axes):
            raise self.printer.command_error(
                "[Vision][ERROR] AXES must contain only X, Y and/or Z")

        if save:
            homing = self._get_homing_xyz()
            if homing is None:
                gcmd.respond_info(
                    "[Vision] Resume offset SAVE failed: gcode_move unavailable")
                return
            self.resume_offset = homing
            gcmd.respond_info(
                "[Vision] Resume offset SAVED: X=%.6f Y=%.6f Z=%.6f"
                % (homing[0], homing[1], homing[2]))
            return

        if apply_offset:
            if self.resume_offset is None:
                gcmd.respond_info(
                    "[Vision] Resume offset APPLY skipped: nothing saved")
                return
            x, y, z = self.resume_offset
            cmd = "SET_GCODE_OFFSET X=%.6f Y=%.6f Z=%.6f" % (x, y, z)
            if move:
                cmd += " MOVE=1 MOVE_SPEED=%.3f" % move_speed
            self.gcode.run_script_from_command(cmd)
            self.resume_offset = None
            gcmd.respond_info(
                "[Vision] Resume offset APPLIED: X=%.6f Y=%.6f Z=%.6f (move=%d)"
                % (x, y, z, move))
            return

        toolchanger = self.printer.lookup_object('toolchanger', default=None)
        if toolchanger is None or not hasattr(toolchanger, 'get_selected_tool'):
            raise self.printer.command_error(
                "[Vision][ERROR] toolchanger not available"
            )
        active_tool = toolchanger.get_selected_tool()
        if active_tool is None:
            raise self.printer.command_error(
                "[Vision][ERROR] no active tool selected"
            )
        tool_name = getattr(active_tool, 'name', '?')
        self._apply_runtime_tool_transform(active_tool, axes)
        _, x, y, z = self._get_runtime_offsets(getattr(active_tool, 'tool_number', -1))
        gcmd.respond_info(
            f"[Vision] Re-applied active tool transform [{tool_name}] "
            f"AXES={axes}: X={x:.6f}, Y={y:.6f}, Z={z:.6f}"
        )

    def cmd_APPLY_TOOL_OFFSET(self, gcmd):
        nozzle_number = gcmd.get_int('NOZZLE', None)
        if nozzle_number is None:
            nozzle_number = gcmd.get_int('TOOL', None)
        if nozzle_number is None:
            raise self.printer.command_error("[Vision][ERROR] missing NOZZLE or TOOL parameter")

        if nozzle_number <= 0:
            raise self.printer.command_error("[Vision][ERROR] APPLY_TOOL_OFFSET only supports T1~Tn, not T0")

        include_z = gcmd.get_int('INCLUDE_Z', 0) == 1
        _, x, y, z, section = self._apply_tool_offset_to_config(nozzle_number, include_z=include_z)

        if include_z:
            gcmd.respond_info(
                f"[Vision] Applied runtime offsets to config [{section}]: X={x:.9f}, Y={y:.9f}, Z={z:.6f} "
                f"(pending only, run SAVE_CONFIG to persist)"
            )
        else:
            gcmd.respond_info(
                f"[Vision] Applied runtime offsets to config [{section}]: X={x:.9f}, Y={y:.9f} "
                f"(pending only, run SAVE_CONFIG to persist)"
            )

    def cmd_APPLY_ALL_TOOL_OFFSETS(self, gcmd):
        include_z = gcmd.get_int('INCLUDE_Z', 0) == 1
        start_tool = gcmd.get_int('START', 1)
        end_tool = gcmd.get_int('END', 6)

        if start_tool < 1:
            start_tool = 1
        if end_tool < start_tool:
            raise self.printer.command_error("[Vision][ERROR] END must be >= START")

        applied = []
        for nozzle_number in range(start_tool, end_tool + 1):
            try:
                _, x, y, z, section = self._apply_tool_offset_to_config(nozzle_number, include_z=include_z)
                if include_z:
                    applied.append(f"  [{section}] X={x:.3f}, Y={y:.3f}, Z={z:.6f}")
                else:
                    applied.append(f"  [{section}] X={x:.3f}, Y={y:.3f}")
            except Exception as e:
                raise self.printer.command_error(
                    f"[Vision][ERROR] failed on T{nozzle_number}: {e}"
                )

        if not applied:
            raise self.printer.command_error("[Vision][ERROR] no tool offsets applied")

        gcmd.respond_info(
            "[Vision] Applied runtime offsets into config (pending only):\n"
            + "\n".join(applied)
            + "\n[Vision] Run SAVE_CONFIG to persist."
        )


def load_config(config):
    return NozzleToolXYOffset(config)
