# Support fans that are controlled by gcode
#
# Copyright (C) 2016-2024  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import fan, output_pin

class PrinterFanGeneric:
    cmd_SET_FAN_SPEED_help = "Sets the speed of a fan"
    cmd_SET_FAN_FACTOR_help = "Sets the speed factor for a generic fan (10%-100%)"
    def __init__(self, config):
        self.printer = config.get_printer()
        self.fan = fan.Fan(config, default_shutdown_speed=0.)
        self.fan_name = config.get_name().split()[-1]
        self.use_speed_factor = False
        self.speed_factor = 1.0
        self._last_cmd_speed = 0.

        # Template handling
        self.template_eval = output_pin.lookup_template_eval(config)

        gcode = self.printer.lookup_object("gcode")
        gcode.register_mux_command("SET_FAN_SPEED", "FAN",
                                   self.fan_name,
                                   self.cmd_SET_FAN_SPEED,
                                   desc=self.cmd_SET_FAN_SPEED_help)
        gcode.register_mux_command("SET_FAN_FACTOR", "FAN",
                                   self.fan_name,
                                   self.cmd_SET_FAN_FACTOR,
                                   desc=self.cmd_SET_FAN_FACTOR_help)

    def get_status(self, eventtime):
        status = self.fan.get_status(eventtime)
        status['speed_factor'] = self.speed_factor if self.use_speed_factor else None
        status['use_speed_factor'] = self.use_speed_factor
        return status

    def _apply_factor(self, speed):
        if self.use_speed_factor:
            return speed * self.speed_factor
        return speed

    def _set_fan_output(self, raw_speed):
        self._last_cmd_speed = raw_speed
        actual_speed = self._apply_factor(raw_speed)
        self.fan.set_speed_from_command(actual_speed)

    def _template_update(self, text):
        try:
            value = float(text)
        except ValueError as e:
            logging.exception("fan_generic template render error")
            value = 0.
        self._last_cmd_speed = value
        self.fan.set_speed(self._apply_factor(value))

    def cmd_SET_FAN_SPEED(self, gcmd):
        speed = gcmd.get_float('SPEED', None, 0.)
        template = gcmd.get('TEMPLATE', None)
        if (speed is None) == (template is None):
            raise gcmd.error("SET_FAN_SPEED must specify SPEED or TEMPLATE")
        if template is not None:
            self.template_eval.set_template(gcmd, self._template_update)
            return
        self._set_fan_output(speed)

    def cmd_SET_FAN_FACTOR(self, gcmd):
        enable = gcmd.get_int('ENABLE', None)
        if enable is not None:
            if not bool(enable):
                self.use_speed_factor = False
                self.speed_factor = 1.0
                self.fan.set_speed_from_command(self._last_cmd_speed)
            return
        factor = gcmd.get_float('FACTOR', None, minval=0.1, maxval=1.0)
        if factor is None:
            raise gcmd.error(
                "SET_FAN_FACTOR requires FACTOR (0.1~1.0) or ENABLE parameter"
            )
        self.speed_factor = factor
        self.use_speed_factor = True

        actual_speed = self._apply_factor(self._last_cmd_speed)
        self.fan.set_speed_from_command(actual_speed)

def load_config_prefix(config):
    return PrinterFanGeneric(config)