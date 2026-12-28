# /home/sovol/klipper/klippy/extras/nozzle_camera_snap.py

class NozzleCameraSnap:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")

        self.gcode.register_command(
            "SNAP_TOOL_AT_CAMERA_AUTO",
            self.cmd_SNAP_TOOL_AT_CAMERA_AUTO,
            desc="Move selected nozzle to camera point with automatic old XY offset compensation, snap photo, and restore Y reference"
        )

        self.gcode.register_command(
            "REPORT_TOOL_XY_OFFSET",
            self.cmd_REPORT_TOOL_XY_OFFSET,
            desc="Report current runtime XY offset of a tool"
        )

    def _get_tool(self, nozzle):
        tool_name = f"tool T{nozzle}"
        try:
            tool = self.printer.lookup_object(tool_name)
        except Exception:
            raise self.gcode.error(f"Tool {tool_name} not found")
        return tool

    def _get_tool_offset(self, nozzle):
        tool = self._get_tool(nozzle)
        xoff = getattr(tool, "gcode_x_offset", 0.0) or 0.0
        yoff = getattr(tool, "gcode_y_offset", 0.0) or 0.0
        return float(xoff), float(yoff)

    def cmd_REPORT_TOOL_XY_OFFSET(self, gcmd):
        nozzle = gcmd.get_int("NOZZLE", None)
        if nozzle is None:
            raise gcmd.error("NOZZLE parameter required")
        xoff, yoff = self._get_tool_offset(nozzle)
        gcmd.respond_info(
            f"[Vision] Tool T{nozzle} runtime XY offset: X={xoff:.6f}, Y={yoff:.6f}"
        )

    def cmd_SNAP_TOOL_AT_CAMERA_AUTO(self, gcmd):
        nozzle = gcmd.get_int("NOZZLE", None)
        if nozzle is None:
            raise gcmd.error("NOZZLE parameter required")

        px = gcmd.get_float("PX", 301.5)
        py = gcmd.get_float("PY", 47.0)
        refy = gcmd.get_float("REFY", 295.0)
        pz = gcmd.get_float("PZ", 5.0)
        fxy = gcmd.get_int("FXY", 6000)
        fz = gcmd.get_int("FZ", 1200)
        dwell = gcmd.get_int("DWELL", 500)

        xoff, yoff = self._get_tool_offset(nozzle)

        toolhead = self.printer.lookup_object("toolhead")
        curpos = toolhead.get_position()

        gcmd.respond_info(
            f"[Vision] SNAP T{nozzle}: "
            f"PX={px:.3f}, PY={py:.3f}, REFY={refy:.3f}, "
            f"XOFF={xoff:.6f}, YOFF={yoff:.6f}"
        )

        # 1) 强制绝对坐标
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("M400")

        # 2) 安全抬Z
        if curpos[2] < pz:
            self.gcode.run_script_from_command(f"G1 Z{pz:.3f} F{fz}")
            self.gcode.run_script_from_command("M400")

        # 3) 先按旧offset反补偿，到统一物理X / 统一参考线Y
        self.gcode.run_script_from_command(
            f"G1 X{px - xoff:.6f} Y{refy - yoff:.6f} F{fxy}"
        )
        self.gcode.run_script_from_command("M400")

        # 4) 把当前参考线定义成局部Y=0
        self.gcode.run_script_from_command("SET_KINEMATIC_POSITION Y=0")
        self.gcode.run_script_from_command("M400")

        # 5) 从参考线前进到拍照点，这一段Y也要补偿
        self.gcode.run_script_from_command(
            f"G1 Y{py - yoff:.6f} F{fxy}"
        )
        self.gcode.run_script_from_command("M400")
        self.gcode.run_script_from_command(f"G4 P{dwell}")

        # 6) 拍照
        self.gcode.run_script_from_command(
            f'RUN_SHELL_COMMAND CMD=GET_PHOTO PARAMS="--nozzle {nozzle}"'
        )
        self.gcode.run_script_from_command(f"G4 P{dwell}")

        # 7) 回参考线，这一段Y同样补偿
        self.gcode.run_script_from_command(f"G1 Y{-yoff:.6f} F{fxy}")
        self.gcode.run_script_from_command("M400")

        # 8) 恢复全局Y定义
        self.gcode.run_script_from_command(
            f"SET_KINEMATIC_POSITION Y={refy:.6f}"
        )
        self.gcode.run_script_from_command("M400")


def load_config(config):
    return NozzleCameraSnap(config)