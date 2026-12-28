# Support for toolchangers
#
# Copyright (C) 2023 Viesturs Zarins <viesturz@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

from . import toolchanger

class Tool:

    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.name = config.get_name()
        toolchanger_name = config.get('toolchanger', 'toolchanger')
        self.main_toolchanger = self.printer.load_object(config, 'toolchanger')
        self.toolchanger = self.printer.load_object(config, toolchanger_name)
        self.pickup_gcode = self.gcode_macro.load_template(
            config, 'pickup_gcode',
            self._config_get(config, 'pickup_gcode', ''))
        self.dropoff_gcode = self.gcode_macro.load_template(
            config, 'dropoff_gcode',
            self._config_get(config, 'dropoff_gcode', ''))
        self.before_change_gcode = self.gcode_macro.load_template(
            config, 'before_change_gcode',
            self._config_get(config, 'before_change_gcode', ''))
        self.after_change_gcode = self.gcode_macro.load_template(
            config, 'after_change_gcode',
            self._config_get(config, 'after_change_gcode', ''))
        self.recover_gcode = self.gcode_macro.load_template(
            config, 'recover_gcode',
            self._config_get(config, 'recover_gcode', ''))

        # Tool offsets
        self.gcode_x_offset = self._config_getfloat(
            config, 'gcode_x_offset', 0.0)
        self.gcode_y_offset = self._config_getfloat(
            config, 'gcode_y_offset', 0.0)
        self.gcode_z_offset = self._config_getfloat(
            config, 'gcode_z_offset', 0.0)

        # Free-form parameters
        self.params = {
            **self.toolchanger.params,
            **toolchanger.get_params_dict(config),
        }
        self.original_params = {}
        self.extruder_name = self._config_get(config, 'extruder', None)
        self.heater_name = self._config_get(config, 'heater', None)
        self.extruder = None
        self.heater = None
        self.extruder_stepper_name = self._config_get(
            config, 'extruder_stepper', None)
        self.extruder_stepper = None
        self.fan_name = self._config_get(config, 'fan', None)
        self.fan = None
        if self.fan_name:
            self.toolchanger.require_fan_switcher()

        # Per-tool probe
        self.probe_name = self._config_get(config, 'tool_probe', None)
        self.probe = None
        if self.probe_name:
            self.probe = self.printer.load_object(config, self.probe_name)
            self.toolchanger.add_probe(self.probe)

        # Tool number / restore axis
        self.tool_number = config.getint('tool_number', -1, minval=0)
        self.t_command_restore_axis = self._config_get(
            config, 't_command_restore_axis', 'XYZ')

        # Detection (official: inverted logic — triggered means ABSENT)
        self.detect_state = toolchanger.DETECT_UNAVAILABLE
        detect_pin_name = config.get('detection_pin', None)
        if detect_pin_name:
            self.printer.load_object(
                config, 'buttons').register_buttons(
                    [detect_pin_name], self._handle_detect)
            self.detect_state = toolchanger.DETECT_PRESENT

        # Gcode registration
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command(
            "ASSIGN_TOOL", "TOOL", self.name, self.cmd_ASSIGN_TOOL,
            desc=self.cmd_ASSIGN_TOOL_help)

        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect)

    def _handle_connect(self):
        # IMPORTANT: register the tool number FIRST so that a failure in
        # any of the optional lookups below cannot leave the tool
        # unregistered (which would silently break T0/T1/... commands).
        if self.tool_number >= 0:
            self.assign_tool(self.tool_number, replace=False)

        # Optional hardware bindings (failures here are not fatal for
        # the T-command registration, but let's still be explicit).
        self.extruder = None
        if self.extruder_name:
            self.extruder = self.printer.lookup_object(self.extruder_name)

        self.extruder_stepper = None
        if self.extruder_stepper_name:
            self.extruder_stepper = self.printer.lookup_object(
                self.extruder_stepper_name)

        if self.heater_name:
            self.heater = self.printer.lookup_object(self.heater_name)
        elif self.extruder is not None:
            self.heater = self.extruder.get_heater()
            self.heater_name = self.extruder_name

        if self.fan_name:
            self.fan = self.printer.lookup_object(
                self.fan_name, default=None)
            if self.fan is None:
                self.fan = self.printer.lookup_object(
                    "fan_generic " + self.fan_name, default=None)

    def _handle_detect(self, eventtime, is_triggered):
        # Official behavior (2026.2.8): triggered = ABSENT, open = PRESENT
        self.detect_state = (
            toolchanger.DETECT_ABSENT if is_triggered
            else toolchanger.DETECT_PRESENT)
        self.toolchanger.note_detect_change(self, eventtime)

    def set_parameter(self, name, value):
        if name in self.params and name not in self.original_params:
            self.original_params[name] = self.params[name]
        self.params[name] = value
        self._apply_param(name, value)

    def reset_parameter(self, name):
        if name in self.original_params:
            value = self.original_params[name]
            self.params[name] = value
            self._apply_param(name, value)

    def save_parameter(self, name):
        configfile = self.printer.lookup_object('configfile')
        configfile.set(self.name, name, self.params[name])

    def __str__(self):
        return self.name

    def _apply_param(self, name, value):
        if name == 'gcode_x_offset':
            self.gcode_x_offset = float(value)
        elif name == 'gcode_y_offset':
            self.gcode_y_offset = float(value)
        elif name == 'gcode_z_offset':
            self.gcode_z_offset = float(value)
        else:
            return
        # If this tool is currently transformed, update the transform/mesh
        # coordinate view immediately while keeping the physical head still.
        self.main_toolchanger.refresh_tool_offset_transform(self)

    def get_status(self, eventtime):
        return {
            **self.params,
            'name': self.name,
            'toolchanger': self.toolchanger.name,
            'detect_state': self.detect_state,
            'tool_number': self.tool_number,
            'extruder': self.extruder_name,
            'heater': self.heater_name,
            'extruder_stepper': self.extruder_stepper_name,
            'fan': self.fan_name,
            'active': self.main_toolchanger.get_selected_tool() is self,
            'gcode_x_offset': self.gcode_x_offset or 0.0,
            'gcode_y_offset': self.gcode_y_offset or 0.0,
            'gcode_z_offset': self.gcode_z_offset or 0.0,
        }

    def get_offset(self):
        return [
            self.gcode_x_offset or 0.0,
            self.gcode_y_offset or 0.0,
            self.gcode_z_offset or 0.0,
        ]

    cmd_ASSIGN_TOOL_help = 'Assign tool to tool number'

    def cmd_ASSIGN_TOOL(self, gcmd):
        self.assign_tool(gcmd.get_int('N', minval=0), replace=True)

    def assign_tool(self, number, replace=False):
        prev_number = self.tool_number
        self.tool_number = number
        self.main_toolchanger.assign_tool(
            self, number, prev_number, replace)
        self.register_t_gcode(number)

    def register_t_gcode(self, number):
        gcode = self.printer.lookup_object('gcode')
        name = 'T%d' % (number)
        desc = 'Select tool %d' % (number)
        # Peek at the current handler without deleting it.
        existing = gcode.register_command(name, None)
        if existing is not None:
            # Somebody else (usually [gcode_macro T0]) already owns this
            # command. Put it back and refuse to silently shadow it.
            gcode.register_command(name, existing, desc=desc)
            logging.warning(
                "Tool %s: '%s' is already registered by another handler "
                "(most likely a [gcode_macro %s]); the built-in tool "
                "selection command was NOT registered. Remove the user "
                "macro to let the toolchanger own the T-command.",
                self.name, name, name)
            return

        tc = self.main_toolchanger
        axis = self.t_command_restore_axis

        def func(gcmd, _tc=tc, _number=number, _axis=axis):
            tool = _tc.lookup_tool(_number)
            if tool is None:
                raise gcmd.error(
                    "Tool T%d has not been assigned. Run "
                    "ASSIGN_TOOL TOOL='%s' N=%d first."
                    % (_number, self.name, _number))
            _tc.select_tool(gcmd, tool, _axis)

        gcode.register_command(name, func, desc=desc)
        logging.info("Tool %s registered T%d", self.name, number)

    def activate(self):
        toolhead = self.printer.lookup_object('toolhead')
        gcode = self.printer.lookup_object('gcode')

        hotend_extruder = toolhead.get_extruder().name
        if self.extruder_name and self.extruder_name != hotend_extruder:
            gcode.run_script_from_command(
                "ACTIVATE_EXTRUDER EXTRUDER='%s'" % (self.extruder_name,))

        hotend_extruder = toolhead.get_extruder().name
        if self.extruder_stepper and hotend_extruder:
            gcode.run_script_from_command(
                "SYNC_EXTRUDER_MOTION EXTRUDER='%s' MOTION_QUEUE="
                % (hotend_extruder,))
            gcode.run_script_from_command(
                "SYNC_EXTRUDER_MOTION EXTRUDER='%s' MOTION_QUEUE='%s'"
                % (self.extruder_stepper_name, hotend_extruder))

    def deactivate(self):
        if not self.extruder_stepper:
            return
        toolhead = self.printer.lookup_object('toolhead')
        gcode = self.printer.lookup_object('gcode')
        hotend_extruder = toolhead.get_extruder().name
        gcode.run_script_from_command(
            "SYNC_EXTRUDER_MOTION EXTRUDER='%s' MOTION_QUEUE="
            % (self.extruder_stepper_name,))
        gcode.run_script_from_command(
            "SYNC_EXTRUDER_MOTION EXTRUDER='%s' MOTION_QUEUE=%s"
            % (self.extruder_stepper_name, hotend_extruder))

    def _config_get(self, config, name, default_value):
        return config.get(
            name, self.toolchanger.config.get(name, default_value))

    def _config_getfloat(self, config, name, default_value):
        return config.getfloat(
            name, self.toolchanger.config.getfloat(name, default_value))

    def _config_getboolean(self, config, name, default_value):
        return config.getboolean(
            name, self.toolchanger.config.getboolean(name, default_value))


def load_config_prefix(config):
    return Tool(config)
