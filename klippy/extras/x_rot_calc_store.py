# /home/sovol/klipper/klippy/extras/x_rot_calc_store.py
# -*- coding: utf-8 -*-

import os


RESULT_DIR = "/home/sovol/klipper/chess_imgs"


class XRotCalcStore:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")

        self.primary_result = None
        self.dual_result = None

        self.gcode.register_command(
            "SET_X_ROT_CALC_RESULT",
            self.cmd_SET_X_ROT_CALC_RESULT,
            desc="Store calculated X rotation_distance result for PRIMARY or DUAL"
        )
        self.gcode.register_command(
            "GET_X_ROT_CALC_RESULT",
            self.cmd_GET_X_ROT_CALC_RESULT,
            desc="Show stored calculated X rotation_distance results"
        )
        self.gcode.register_command(
            "CLEAR_X_ROT_CALC_RESULT",
            self.cmd_CLEAR_X_ROT_CALC_RESULT,
            desc="Clear stored calculated X rotation_distance results"
        )
        self.gcode.register_command(
            "LOAD_X_ROT_CALC_RESULT",
            self.cmd_LOAD_X_ROT_CALC_RESULT,
            desc="Load calculated X rotation_distance result from step_calc.py output"
        )

    def get_status(self, eventtime):
        return {
            "primary_result": self.primary_result,
            "dual_result": self.dual_result,
        }

    def cmd_SET_X_ROT_CALC_RESULT(self, gcmd):
        target = gcmd.get("TARGET", "").strip().upper()
        value = gcmd.get_float("VALUE", None, above=0.)
        if target not in ("PRIMARY", "DUAL"):
            raise gcmd.error("TARGET must be PRIMARY or DUAL")
        if value is None:
            raise gcmd.error("VALUE must be specified")

        self._store_result(target, value)

        gcmd.respond_info(
            "Stored X rotation_distance result:"
            "\n  TARGET=%s"
            "\n  VALUE=%.9f"
            % (target, value)
        )

    def _store_result(self, target, value):
        if target == "PRIMARY":
            self.primary_result = value
        else:
            self.dual_result = value

        save_variables = self.printer.lookup_object("save_variables", None)
        if save_variables is not None:
            var_name = "x_rot_calc_result_%s" % (target.lower(),)
            save_variables.save_variable(var_name, float(value))

    def _get_result_path(self, target, gcmd):
        default_path = os.path.join(
            RESULT_DIR,
            "x_rot_calc_result_%s.txt" % (target.lower(),)
        )
        return gcmd.get("PATH", default_path)

    def cmd_LOAD_X_ROT_CALC_RESULT(self, gcmd):
        target = gcmd.get("TARGET", "").strip().upper()
        if target not in ("PRIMARY", "DUAL"):
            raise gcmd.error("TARGET must be PRIMARY or DUAL")

        result_path = self._get_result_path(target, gcmd)
        if not os.path.exists(result_path):
            raise gcmd.error("X rotation_distance result file not found: %s"
                             % (result_path,))

        try:
            with open(result_path, "r", encoding="utf-8") as f:
                raw_value = f.read().strip().splitlines()[0]
            value = float(raw_value)
        except Exception as exc:
            raise gcmd.error("Unable to read X rotation_distance result from %s: %s"
                             % (result_path, str(exc)))

        if value <= 0.:
            raise gcmd.error("X rotation_distance result must be positive")

        self._store_result(target, value)
        gcmd.respond_info(
            "Loaded X rotation_distance result:"
            "\n  TARGET=%s"
            "\n  VALUE=%.9f"
            "\n  source=%s"
            "\n  saved_by=save_variables"
            % (target, value, result_path)
        )

    def cmd_GET_X_ROT_CALC_RESULT(self, gcmd):
        p = "None" if self.primary_result is None else "%.9f" % self.primary_result
        d = "None" if self.dual_result is None else "%.9f" % self.dual_result
        gcmd.respond_info(
            "Stored X rotation_distance results:"
            "\n  PRIMARY=%s"
            "\n  DUAL=%s"
            % (p, d)
        )

    def cmd_CLEAR_X_ROT_CALC_RESULT(self, gcmd):
        self.primary_result = None
        self.dual_result = None
        gcmd.respond_info("Cleared stored X rotation_distance results")


def load_config(config):
    return XRotCalcStore(config)
