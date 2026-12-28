# /home/sovol/klipper/klippy/extras/nozzle_tool_zero_xy.py

class NozzleToolZeroXY:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")

        # 注册 GCODE 指令
        self.gcode.register_command(
            "ZERO_TOOL_XY_OFFSET",
            self.cmd_ZERO_TOOL_XY_OFFSET,
            desc="Zero runtime XY offset of a tool"
        )

    def cmd_ZERO_TOOL_XY_OFFSET(self, gcmd):
        nozzle = gcmd.get_int("NOZZLE", None)
        if nozzle is None:
            raise gcmd.error("NOZZLE parameter required")

        tool_name = f"tool T{nozzle}"

        try:
            tool = self.printer.lookup_object(tool_name)
        except:
            raise gcmd.error(f"Tool {tool_name} not found")

        # 记录旧值
        old_x = tool.gcode_x_offset if tool.gcode_x_offset else 0.0
        old_y = tool.gcode_y_offset if tool.gcode_y_offset else 0.0

        # 清零
        tool.gcode_x_offset = 0.0
        tool.gcode_y_offset = 0.0

        # 输出日志
        gcmd.respond_info(
            f"[Vision] Tool T{nozzle} XY offset cleared: "
            f"X {old_x:.6f} -> 0.000000, "
            f"Y {old_y:.6f} -> 0.000000"
        )


def load_config(config):
    return NozzleToolZeroXY(config)