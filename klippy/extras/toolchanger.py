# Support for toolchnagers
#
# Copyright (C) 2023 Viesturs Zarins <viesturz@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import ast, bisect, logging
from unittest.mock import sentinel
from . import tool_probe_endstop

STATUS_UNINITALIZED = 'uninitialized'
STATUS_INITIALIZING = 'initializing'
STATUS_READY = 'ready'
STATUS_CHANGING = 'changing'
STATUS_ERROR = 'error'
INIT_ON_HOME = 0
INIT_MANUAL = 1
INIT_FIRST_USE = 2
ON_AXIS_NOT_HOMED_ABORT = 0
ON_AXIS_NOT_HOMED_HOME = 1
XYZ_TO_INDEX = {'x': 0, 'X': 0, 'y': 1, 'Y': 1, 'z': 2, 'Z': 2}
INDEX_TO_XYZ = 'XYZ'
DETECT_UNAVAILABLE = "unavailable"
DETECT_ABSENT = "absent"
DETECT_PRESENT = "mounted"

_FUTURE = 9999999999999999.


class ToolInterval:
    def __init__(self, start, tool):
        self.start = start
        self.tool = tool
        self.end = _FUTURE


class ToolMissingHelper:
    def __init__(self, toolchanger, config):
        self.printer = config.get_printer()
        self.toolchanger = toolchanger
        self.reactor = self.printer.get_reactor()
        self.enabled = config.getboolean('abort_on_tool_missing', False)
        self.wait_time = config.getfloat('tool_missing_delay', 2.0, above=0.)
        self.active_intervals = []
        self.tool_lasttime = 0.
        self.current_tool = None
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.sdcard = self.printer.lookup_object('virtual_sdcard')

    def activate(self, tool):
        if self.enabled:
            self.toolhead.register_lookahead_callback(
                lambda t: self.activate_at_time(t, tool))

    def deactivate(self):
        if self.enabled:
            self.toolhead.register_lookahead_callback(
                lambda t: self.deactivate_at_time(t))

    def activate_at_time(self, time, tool):
        if len(self.active_intervals) == 0 or self.active_intervals[-1].end <= time:
            self.active_intervals.append(ToolInterval(time, tool))
        if len(self.active_intervals) > 10:
            del self.active_intervals[0]
        self.tool_lasttime = time
        self.reactor.register_callback(
            lambda _: self._tool_change_delayed(time, tool),
            time + self.wait_time)

    def deactivate_at_time(self, time):
        if len(self.active_intervals) > 0 and self.active_intervals[-1].end >= time:
            self.active_intervals[-1].end = time
        self.activate_lasttime = 0.

    def note_tool_change(self, eventtime, current_tool):
        logging.info(f"Tool change to {current_tool} - detected, waiting... ")
        self.tool_lasttime = eventtime
        self.current_tool = current_tool
        self.reactor.register_callback(
            lambda _: self._tool_change_delayed(eventtime, current_tool),
            eventtime + self.wait_time)

    def find_interval_at(self, eventtime):
        return next((i for i in self.active_intervals
                     if i.start <= eventtime <= i.end), None)

    def _tool_change_delayed(self, time, current_tool):
        interval = self.find_interval_at(time)
        if interval is None:
            logging.info(f"Tool change to {current_tool}, no active tool requested, ignoring")
        elif self.tool_lasttime != time:
            logging.info(f"Tool change to {current_tool} ignored, changed again before timeout")
        elif not self.sdcard.is_active():
            logging.info(f"Tool change to {current_tool} ignored, not printing")
        elif interval and interval.tool == current_tool:
            logging.info(f"Tool change to {current_tool}, as expected")
        else:
            logging.error(f"Tool change to {current_tool} at {time} - "
                          f"mismatch after wait time, expected {interval}, erroring out!!!")
            self.toolchanger.process_error(None, "Tool no longer attached.")


class Toolchanger:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.config = config
        self.gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode_move = self.printer.load_object(config, 'gcode_move')
        self.name = config.get_name()
        self.params = get_params_dict(config)

        init_options = {'home': INIT_ON_HOME, 'manual': INIT_MANUAL,
                        'first-use': INIT_FIRST_USE}
        self.initialize_on = config.getchoice('initialize_on', init_options, 'first-use')
        self.verify_tool_pickup = config.getboolean('verify_tool_pickup', True)
        self.require_tool_present = config.getboolean('require_tool_present', False)
        self.transfer_fan_speed = config.getboolean('transfer_fan_speed', True)
        self.uses_axis = config.get('uses_axis', 'xyz').lower()
        home_options = {'abort': ON_AXIS_NOT_HOMED_ABORT,
                        'home': ON_AXIS_NOT_HOMED_HOME}
        self.on_axis_not_homed = config.getchoice('on_axis_not_homed',
                                                  home_options, 'abort')
        self.initialize_gcode = self.gcode_macro.load_template(
            config, 'initialize_gcode', '')
        self.error_gcode = self.gcode_macro.load_template(
            config, 'error_gcode') if config.get('error_gcode', None) else None
        self.default_before_change_gcode = self.gcode_macro.load_template(
            config, 'before_change_gcode', '')
        self.default_after_change_gcode = self.gcode_macro.load_template(
            config, 'after_change_gcode', '')
        self.tool_missing_helper = ToolMissingHelper(self, config)
        # Pre-read inherited options so missing sections don't throw.
        config.get('pickup_gcode', None)
        config.get('dropoff_gcode', None)
        config.get('recover_gcode', None)
        config.getfloat('gcode_x_offset', None)
        config.getfloat('gcode_y_offset', None)
        config.getfloat('gcode_z_offset', None)
        config.get('t_command_restore_axis', None)
        config.get('extruder', None)
        config.get('fan', None)
        config.get_prefix_options('params_')

        self.status = STATUS_UNINITALIZED
        self.active_tool = None
        self.detected_tool = None
        self.has_detection = False
        self.tools = {}
        self.tool_numbers = []
        self.tool_names = []
        self.error_message = ''
        self.next_change_id = 1
        self.current_change_id = -1
        self.gcode_transform = ToolGcodeTransform()
        self.printer.register_event_handler("gcode:command_error",
                                            self._handle_command_error)
        self.printer.register_event_handler("homing:home_rails_begin",
                                            self._handle_home_rails_begin)
        self.printer.register_event_handler("bed_mesh:set_mesh",
                                            self._handle_bed_mesh_set)
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)
        self.printer.register_event_handler("klippy:shutdown",
                                            self._handle_shutdown)
        self.gcode.register_command("INITIALIZE_TOOLCHANGER",
                                    self.cmd_INITIALIZE_TOOLCHANGER,
                                    desc=self.cmd_INITIALIZE_TOOLCHANGER_help)
        self.gcode.register_command("SET_TOOL_TEMPERATURE",
                                    self.cmd_SET_TOOL_TEMPERATURE,
                                    desc=self.cmd_SET_TOOL_TEMPERATURE_help)
        self.gcode.register_command("SELECT_TOOL",
                                    self.cmd_SELECT_TOOL,
                                    desc=self.cmd_SELECT_TOOL_help)
        self.gcode.register_command("SELECT_TOOL_ERROR",
                                    self.cmd_SELECT_TOOL_ERROR,
                                    desc=self.cmd_SELECT_TOOL_ERROR_help)
        if not self.require_tool_present:
            self.gcode.register_command("UNSELECT_TOOL",
                                        self.cmd_UNSELECT_TOOL,
                                        desc=self.cmd_UNSELECT_TOOL_help)
        self.gcode.register_command("ENTER_DOCKING_MODE",
                                    self.cmd_ENTER_DOCKING_MODE,
                                    desc="Manually enter docking mode")
        self.gcode.register_command("EXIT_DOCKING_MODE",
                                    self.cmd_EXIT_DOCKING_MODE,
                                    desc="Manually exit docking mode")
        self.gcode.register_command("TEST_TOOL_DOCKING",
                                    self.cmd_TEST_TOOL_DOCKING,
                                    desc=self.cmd_TEST_TOOL_DOCKING_help)
        self.gcode.register_command("SET_TOOL_PARAMETER",
                                    self.cmd_SET_TOOL_PARAMETER)
        self.gcode.register_command("RESET_TOOL_PARAMETER",
                                    self.cmd_RESET_TOOL_PARAMETER)
        self.gcode.register_command("SAVE_TOOL_PARAMETER",
                                    self.cmd_SAVE_TOOL_PARAMETER)
        self.gcode.register_command("VERIFY_TOOL_DETECTED",
                                    self.cmd_VERIFY_TOOL_DETECTED)
        self.gcode.register_command("ADJUST_Z_AFTER_TOOL_NOZZLE_HOME",
                                    self.cmd_ADJUST_Z_AFTER_TOOL_NOZZLE_HOME)
        self.gcode.register_command("CLEAR_TOOL_OFFSET",
                                    self.cmd_CLEAR_TOOL_OFFSET,
                                    desc=self.cmd_CLEAR_TOOL_OFFSET_help)
        self.gcode.register_command(
            "MOVE_TO_MACHINE_POSITION",
            self.cmd_MOVE_TO_MACHINE_POSITION,
            desc=self.cmd_MOVE_TO_MACHINE_POSITION_help)
        self.fan_switcher = None
        self.tool_probe_endstop = None
        self.validate_tool_timer = None

    def require_fan_switcher(self):
        if not self.fan_switcher:
            self.fan_switcher = FanSwitcher(self, self.config)

    def add_probe(self, probe):
        if not self.tool_probe_endstop:
            self.tool_probe_endstop = tool_probe_endstop.ToolProbeEndstop(
                self.config, standalone=False)
        self.tool_probe_endstop.add_probe(self.config, probe)

    def _handle_home_rails_begin(self, homing_state, rails):
        if self.initialize_on == INIT_ON_HOME and self.status == STATUS_UNINITALIZED:
            self.initialize(self.detected_tool)

    def _handle_bed_mesh_set(self, bed_mesh):
        tool = self.gcode_transform.tool
        if tool is not None:
            self._sync_bed_mesh_tool_offset(tool,
                                            self.gcode_transform.axes)

    def _handle_connect(self):
        self.status = STATUS_UNINITALIZED
        self.active_tool = None
        self.gcode_transform.next_transform = self.gcode_move.set_move_transform(
            self.gcode_transform, force=True)

    def _handle_command_error(self):
        if self.status not in (STATUS_CHANGING, STATUS_INITIALIZING):
            return
        self.status = STATUS_UNINITALIZED
        self.tool_missing_helper.deactivate()
        self.active_tool = None
        self.gcode_transform.set_tool(None)

    def _handle_shutdown(self):
        self.status = STATUS_UNINITALIZED
        self.tool_missing_helper.deactivate_at_time(_FUTURE)
        self.active_tool = None
        self.gcode_transform.set_tool(None)

    def get_status(self, eventtime):
        homing_origin = self.gcode_move.get_status(
            eventtime)['homing_origin']
        tool_offsets = self.gcode_transform._offsets()
        machine_origin = self.gcode.Coord([
            homing_origin[index] + tool_offsets[index]
            for index in range(3)
        ])
        return {**self.params,
                'name': self.name,
                'status': self.status,
                'tool': self.active_tool.name if self.active_tool else None,
                'tool_number': self.active_tool.tool_number if self.active_tool else -1,
                'detected_tool': self.detected_tool.name if self.detected_tool else None,
                'detected_tool_number': self.detected_tool.tool_number if self.detected_tool else -1,
                'tool_numbers': self.tool_numbers,
                'tool_names': self.tool_names,
                'has_detection': self.has_detection,
                'tool_offset_active': self.gcode_transform.tool is not None,
                'tool_offset_axes': self.gcode_transform.axes,
                'machine_origin': machine_origin,
                }

    def assign_tool(self, tool, number, prev_number, replace=False):
        if number in self.tools and not replace:
            raise Exception('Duplicate tools with number %s' % (number,))
        if prev_number in self.tools:
            del self.tools[prev_number]
            self.tool_numbers.remove(prev_number)
            self.tool_names.remove(tool.name)
        self.tools[number] = tool
        position = bisect.bisect_left(self.tool_numbers, number)
        self.tool_numbers.insert(position, number)
        self.tool_names.insert(position, tool.name)

        self.has_detection = any(t.detect_state != DETECT_UNAVAILABLE
                                 for t in self.tools.values())
        all_detection = all(t.detect_state != DETECT_UNAVAILABLE
                            for t in self.tools.values())
        if self.has_detection and not all_detection:
            raise self.config.error("Some tools missing detection pin")
        has_probe = any(t.probe is not None for t in self.tools.values())
        all_probe = all(t.probe is not None for t in self.tools.values())
        if has_probe and not all_probe:
            raise self.config.error("Some tools are missing tool_probe")

    cmd_INITIALIZE_TOOLCHANGER_help = "Initialize the toolchanger"

    def cmd_INITIALIZE_TOOLCHANGER(self, gcmd):
        tool = self.gcmd_tool(gcmd, self.detected_tool)
        was_error = self.status == STATUS_ERROR
        self.initialize(tool)
        if was_error and gcmd.get_int("RECOVER", default=0) == 1:
            if not tool:
                raise gcmd.error("Cannot recover, no tool")
            self._recover_position(gcmd, tool)

    cmd_SELECT_TOOL_help = 'Select active tool'

    def cmd_SELECT_TOOL(self, gcmd):
        tool_name = gcmd.get('TOOL', None)
        if tool_name:
            tool = self.printer.lookup_object(tool_name)
            if not tool:
                raise gcmd.error("Select tool: TOOL=%s not found" % (tool_name))
            restore_axis = gcmd.get('RESTORE_AXIS', tool.t_command_restore_axis)
            self.select_tool(gcmd, tool, restore_axis)
            return
        tool_nr = gcmd.get_int('T', None)
        if tool_nr is not None:
            tool = self.lookup_tool(tool_nr)
            if not tool:
                raise gcmd.error("Select tool: T%d not found" % (tool_nr))
            restore_axis = gcmd.get('RESTORE_AXIS', tool.t_command_restore_axis)
            self.select_tool(gcmd, tool, restore_axis)
            return
        raise gcmd.error("Select tool: Either TOOL or T needs to be specified")

    cmd_SET_TOOL_TEMPERATURE_help = 'Set temperature for tool'

    def cmd_SET_TOOL_TEMPERATURE(self, gcmd):
        temp = gcmd.get_float('TARGET', 0.)
        wait = gcmd.get_int('WAIT', 0) == 1
        tool = self._get_tool_from_gcmd(gcmd)
        if not tool.heater:
            raise gcmd.error(
                "SET_TOOL_TEMPERATURE: No extruder or heater specified for tool %s"
                % (tool.name))
        heaters = self.printer.lookup_object('heaters')
        heaters.set_temperature(tool.heater, temp, wait)

    def _get_tool_from_gcmd(self, gcmd):
        tool_name = gcmd.get('TOOL', None)
        tool_nr = gcmd.get_int('T', None)
        if tool_name:
            tool = self.printer.lookup_object(tool_name)
        elif tool_nr is not None:
            tool = self.lookup_tool(tool_nr)
            if not tool:
                raise gcmd.error("SET_TOOL_TEMPERATURE: T%d not found" % (tool_nr))
        else:
            tool = self.active_tool
            if not tool:
                raise gcmd.error(
                    "SET_TOOL_TEMPERATURE: No tool specified and no active tool")
        return tool

    cmd_SELECT_TOOL_ERROR_help = "Abort tool change and mark the active toolchanger as failed"

    def cmd_SELECT_TOOL_ERROR(self, gcmd):
        if self.status != STATUS_CHANGING and self.status != STATUS_INITIALIZING:
            gcmd.respond_info('SELECT_TOOL_ERROR called while not selecting, doing nothing')
            return
        message = gcmd.get('MESSAGE', '')
        self.process_error(gcmd.error, message)

    cmd_UNSELECT_TOOL_help = "Unselect active tool without selecting a new one"

    def cmd_UNSELECT_TOOL(self, gcmd):
        if not self.active_tool:
            return
        restore_axis = gcmd.get('RESTORE_AXIS',
                                self.active_tool.t_command_restore_axis)
        self.select_tool(gcmd, None, restore_axis)

    def cmd_ENTER_DOCKING_MODE(self, gcmd):
        if self.status == STATUS_UNINITALIZED and self.initialize_on == INIT_FIRST_USE:
            self.initialize(self.detected_tool)
        if self.status != STATUS_READY:
            raise gcmd.error(
                "Cannot enter docking mode, toolchanger status is %s, reason: %s"
                % (self.status, self.error_message))
        self.status = STATUS_CHANGING
        self.tool_missing_helper.deactivate()
        self._save_state("", None)

    def cmd_EXIT_DOCKING_MODE(self, gcmd):
        if self.status != STATUS_CHANGING:
            raise gcmd.error(
                "Cannot exit docking mode, toolchanger status is %s, reason: %s"
                % (self.status, self.error_message))
        self._restore_state_and_transform(self.active_tool)
        self.status = STATUS_READY
        self.tool_missing_helper.activate(self.active_tool)

    cmd_CLEAR_TOOL_OFFSET_help = (
        "Temporarily suspend the active tool XYZ transform without changing "
        "tool calibration values or user G-code offsets"
    )

    def cmd_CLEAR_TOOL_OFFSET(self, gcmd):
        self.set_tool_offset_transform(None)

    cmd_MOVE_TO_MACHINE_POSITION_help = (
        "Move to absolute machine coordinates while preserving homing_origin "
        "and the active ToolGcodeTransform"
    )

    def cmd_MOVE_TO_MACHINE_POSITION(self, gcmd):
        origin = self.gcode_move.get_status()['homing_origin']
        tool_offsets = self.gcode_transform._offsets()
        params = {}
        for index, axis in enumerate('XYZ'):
            target = gcmd.get_float(axis, None)
            if target is not None:
                params[axis] = target - origin[index] - tool_offsets[index]
        if not params:
            raise gcmd.error(
                "MOVE_TO_MACHINE_POSITION requires X, Y and/or Z")
        speed = gcmd.get_float('F', None, above=0.)
        if speed is not None:
            params['F'] = speed
        was_absolute = self.gcode_move.absolute_coord
        self.gcode_move.absolute_coord = True
        try:
            self.gcode_move.cmd_G1(self.gcode.create_gcode_command(
                "G1", "G1", params))
        finally:
            self.gcode_move.absolute_coord = was_absolute

    cmd_TEST_TOOL_DOCKING_help = "Unselect active tool and select it again"

    def cmd_TEST_TOOL_DOCKING(self, gcmd):
        restore_axis = gcmd.get('RESTORE_AXIS',
                                self.active_tool.t_command_restore_axis)
        self.test_tool_selection(gcmd, restore_axis)

    def initialize(self, select_tool=None):
        if self.status == STATUS_CHANGING:
            raise Exception('Cannot initialize while changing tools')
        should_run_initialize = self.status != STATUS_INITIALIZING
        extra_context = {
            'dropoff_tool': None,
            'pickup_tool': select_tool.name if select_tool else None,
        }
        if should_run_initialize:
            self.status = STATUS_INITIALIZING
            self.run_gcode('initialize_gcode', self.initialize_gcode, extra_context)
        if select_tool or self.has_detection:
            self._configure_toolhead_for_tool(select_tool)
            if select_tool:
                self.set_tool_offset_transform(select_tool)
                self.run_gcode('after_change_gcode',
                               select_tool.after_change_gcode, extra_context)
            if self.require_tool_present and self.active_tool is None:
                raise self.gcode.error(
                    '%s failed to initialize, require_tool_present set and '
                    'no tool present after initialization' % (self.name,))

        if should_run_initialize:
            if self.status == STATUS_INITIALIZING:
                self.status = STATUS_READY
                self.tool_missing_helper.activate(self.active_tool)
                self.gcode.respond_info('%s initialized, active %s' %
                                        (self.name,
                                         self.active_tool.name if self.active_tool else None))
            else:
                raise self.gcode.error('%s failed to initialize, error: %s' %
                                       (self.name, self.error_message))

    def select_tool(self, gcmd, tool, restore_axis):
        if self.status == STATUS_UNINITALIZED and self.initialize_on == INIT_FIRST_USE:
            self.initialize(self.detected_tool)
        if self.status != STATUS_READY:
            raise gcmd.error(
                "Cannot select tool, toolchanger status is %s, reason: %s"
                % (self.status, self.error_message))
        if self.active_tool == tool:
            self.set_tool_offset_transform(tool)
            return

        this_change_id = self.next_change_id
        self.next_change_id += 1
        self.current_change_id = this_change_id
        try:
            self.ensure_homed(gcmd)
            self.status = STATUS_CHANGING
            self._save_state(restore_axis, tool)
            start_position = self._position_with_tool_offset(
                self.last_change_gcode_position, tool)
            extra_context = {
                'dropoff_tool': self.active_tool.name if self.active_tool else None,
                'pickup_tool': tool.name if tool else None,
                'start_position': self._position_to_xyz(start_position, 'xyz'),
                'restore_position': self._position_to_xyz(start_position, restore_axis),
            }

            before_change_gcode = (self.active_tool.before_change_gcode
                                   if self.active_tool
                                   else self.default_before_change_gcode)
            self.run_gcode('before_change_gcode', before_change_gcode, extra_context)

            self.tool_missing_helper.deactivate()
            if self.active_tool:
                self.run_gcode('tool.dropoff_gcode',
                               self.active_tool.dropoff_gcode, extra_context)
            self._configure_toolhead_for_tool(tool)
            self.set_tool_offset_transform(tool)
            if tool is not None:
                self.run_gcode('tool.pickup_gcode',
                               tool.pickup_gcode, extra_context)
                if self.has_detection and self.verify_tool_pickup:
                    toolhead = self.printer.lookup_object('toolhead')
                    reactor = self.printer.get_reactor()
                    toolhead.wait_moves()
                    reactor.pause(reactor.monotonic() + 0.2)
                    self.validate_detected_tool(tool,
                                                respond_info=gcmd.respond_info,
                                                raise_error=gcmd.error)
                self.tool_missing_helper.activate(tool)
                self.run_gcode('after_change_gcode',
                               tool.after_change_gcode, extra_context)

            self._restore_state_and_transform(tool)
            self.status = STATUS_READY
            if not tool:
                gcmd.respond_info('Tool unselected')
            self.current_change_id = -1
        except gcmd.error:
            if self.status == STATUS_ERROR:
                pass
            else:
                self.current_change_id = -1
                raise

    def process_error(self, raise_error, message):
        self.status = STATUS_ERROR
        self.error_message = message
        is_inside_toolchange = self.current_change_id != -1
        self.current_change_id = -1
        if self.error_gcode:
            extra_context = {}
            if is_inside_toolchange:
                start_position = self._position_with_tool_offset(
                    self.last_change_gcode_position, self.last_change_pickup_tool)
                extra_context = {
                    'start_position': self._position_to_xyz(start_position, "xyz"),
                    'restore_position': self._position_to_xyz(
                        start_position, self.last_change_restore_axis),
                    'pickup_tool': self.last_change_pickup_tool,
                }
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=_toolchange_state MOVE=0")
            self.run_gcode('error_gcode', self.error_gcode, extra_context)
            if is_inside_toolchange:
                pause_state = self.gcode_move.saved_states.get('PAUSE_STATE', None)
                if pause_state and self.last_change_pickup_tool:
                    pause_state['last_position'] = self.last_change_gcode_position

        if raise_error:
            raise raise_error(message)

    def _recover_position(self, gcmd, tool):
        start_position = self._position_with_tool_offset(
            self.last_change_gcode_position, tool)
        extra_context = {
            'pickup_tool': tool.name if tool else None,
            'start_position': self._position_to_xyz(start_position, "xyz"),
            'restore_position': self._position_to_xyz(
                start_position, self.last_change_restore_axis),
        }
        self.run_gcode('recover_gcode', tool.recover_gcode, extra_context)
        self._restore_state_and_transform(tool)

    def test_tool_selection(self, gcmd, restore_axis):
        if self.status != STATUS_CHANGING:
            raise self.gcode.error(
                "Docking test requires STATUS_CHANGING, status is %s"
                % (self.status,))
        tool = self.active_tool
        if not tool:
            raise gcmd.error("Cannot test tool, no active tool")

        gcode_position = list(self.gcode_move.get_status()['gcode_position'])
        start_position = self._position_with_tool_offset(gcode_position, None)
        extra_context = {
            'dropoff_tool': tool.name if tool else None,
            'pickup_tool': tool.name if tool else None,
            'start_position': self._position_to_xyz(start_position, 'xyz'),
            'restore_position': self._position_to_xyz(start_position, restore_axis),
        }

        self.run_gcode('tool.dropoff_gcode',
                       self.active_tool.dropoff_gcode, extra_context)
        self.run_gcode('tool.pickup_gcode',
                       tool.pickup_gcode, extra_context)
        self._restore_axis(gcode_position, restore_axis)
        gcmd.respond_info('Tool testing done')

    def lookup_tool(self, number):
        return self.tools.get(number, None)

    def get_selected_tool(self):
        return self.active_tool

    def note_detect_change(self, tool, eventtime):
        detected = None
        detected_names = []
        for tool in self.tools.values():
            if tool.detect_state == DETECT_PRESENT:
                detected = tool
                detected_names.append(tool.name)
        if len(detected_names) > 1:
            detected = None
        self.detected_tool = detected
        self.tool_missing_helper.note_tool_change(eventtime, detected)

    def require_detected_tool(self, respond_info):
        if self.detected_tool is not None:
            return self.detected_tool
        detected = None
        detected_names = []
        for tool in self.tools.values():
            if tool.detect_state == DETECT_PRESENT:
                detected = tool
                detected_names.append(tool.name)
        if len(detected_names) > 1:
            respond_info("Multiple tools detected: %s" % (detected_names,))
        if detected is None:
            respond_info("No tool detected")
        return detected

    def validate_detected_tool(self, expected, respond_info, raise_error):
        actual = self.require_detected_tool(respond_info)
        if actual != expected:
            expected_name = expected.name if expected else "None"
            actual_name = actual.name if actual else "None"
            message = "Expected tool %s but active is %s" % (expected_name, actual_name)
            self.process_error(raise_error, message)

    def cmd_VERIFY_TOOL_DETECTED(self, gcmd):
        self._ensure_toolchanger_ready(gcmd)
        expected = self.gcmd_tool(gcmd, self.active_tool)
        if not self.has_detection:
            return
        toolhead = self.printer.lookup_object('toolhead')
        reactor = self.printer.get_reactor()
        if gcmd.get_int("ASYNC", 0) == 1:
            if self.error_gcode is None:
                raise gcmd.error(
                    "VERIFY_TOOL_DETECTED ASYNC=1 needs error_gcode to be defined")

            def timer_handler(reactor_time):
                self.validate_detected_tool(expected,
                                            respond_info=gcmd.respond_info,
                                            raise_error=None)
                return reactor.NEVER
            if self.validate_tool_timer:
                reactor.unregister_timer(self.validate_tool_timer)
            self.validate_tool_timer = toolhead.register_lookahead_callback(
                lambda print_time: reactor.register_timer(
                    timer_handler,
                    reactor.monotonic() + 0.2 + max(
                        0.0,
                        print_time - toolhead.mcu.estimated_print_time(
                            reactor.monotonic()))))
        else:
            toolhead.wait_moves()
            reactor.pause(reactor.monotonic() + 0.2)
            self.validate_detected_tool(expected,
                                        respond_info=gcmd.respond_info,
                                        raise_error=gcmd.error)

    def _configure_toolhead_for_tool(self, tool):
        if self.active_tool:
            self.active_tool.deactivate()
        self.active_tool = tool
        if self.tool_probe_endstop:
            probe = tool.probe if tool else None
            self.tool_probe_endstop.set_active_probe(probe)
        if self.active_tool:
            self.active_tool.activate()

    def _position_to_xyz(self, position, axis):
        if len(position) < 3:
            raise Exception(f"Invalid position: {position}")
        result = {}
        for i in axis:
            index = XYZ_TO_INDEX[i]
            result[INDEX_TO_XYZ[index]] = position[index]
        return result

    def _position_with_tool_offset(self, position, tool):
        if len(position) < 3:
            raise Exception(f"Invalid position: {position}")
        result = []
        for i in range(3):
            v = position[i]
            if self.last_change_gcode_offset is not None:
                v += self.last_change_gcode_offset[i]
            if tool:
                if i == 0:
                    v += tool.gcode_x_offset
                elif i == 1:
                    v += tool.gcode_y_offset
                elif i == 2:
                    v += tool.gcode_z_offset
            result.append(v)
        result.extend(position[3:])
        return result

    def _save_state(self, restore_axis, tool):
        gcode_status = self.gcode_move.get_status()
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=_toolchange_state")
        self.last_change_pickup_tool = tool
        self.last_change_gcode_position = self._canonical_gcode_position(
            gcode_status['gcode_position'])
        self.last_change_gcode_offset = gcode_status['homing_origin']
        self.last_change_restore_axis = restore_axis

    def _canonical_gcode_position(self, position):
        result = list(position)
        tool = self.active_tool
        if tool is None:
            return result
        enabled = set(self.gcode_transform.axes
                      if self.gcode_transform.tool is tool else '')
        offsets = (tool.gcode_x_offset,
                   tool.gcode_y_offset,
                   tool.gcode_z_offset)
        for index, axis in enumerate('XYZ'):
            if axis not in enabled:
                result[index] -= offsets[index]
        return result

    def _restore_state_and_transform(self, tool):
        self.set_tool_offset_transform(tool)
        self.gcode.run_script_from_command(
            "RESTORE_GCODE_STATE NAME=_toolchange_state MOVE=0")
        self.last_change_gcode_offset = None
        if self.last_change_restore_axis:
            self._restore_axis(self.last_change_gcode_position,
                               self.last_change_restore_axis)
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_toolchange_state MOVE=0")

    def set_tool_offset_transform(self, tool, axes='XYZ'):
        if tool is not None and tool is not self.active_tool:
            raise self.printer.command_error(
                "Cannot apply offsets for inactive tool %s" % (tool.name,))
        requested_axes = str(axes).upper()
        if (tool is not None and
                (not requested_axes or
                 any(axis not in 'XYZ' for axis in requested_axes))):
            raise self.printer.command_error(
                "Tool offset AXES must contain only X, Y and/or Z")
        axes = ''.join(axis for axis in 'XYZ' if axis in requested_axes)
        self.gcode_transform.set_tool(tool, axes)
        self._sync_bed_mesh_tool_offset(tool, axes)
        self.gcode_move.reset_last_position()

    def refresh_tool_offset_transform(self, tool):
        if self.gcode_transform.tool is not tool:
            return
        axes = self.gcode_transform.axes
        self.set_tool_offset_transform(tool, axes)

    def _sync_bed_mesh_tool_offset(self, tool, axes):
        mesh = self.printer.lookup_object('bed_mesh', default=None)
        if mesh is None or not mesh.get_mesh():
            return
        enabled = set(axes)
        x = tool.gcode_x_offset if tool is not None and 'X' in enabled else 0.
        y = tool.gcode_y_offset if tool is not None and 'Y' in enabled else 0.
        z = tool.gcode_z_offset if tool is not None and 'Z' in enabled else 0.
        self.gcode.run_script_from_command(
            'BED_MESH_OFFSET X=%.6f Y=%.6f ZFADE=%.6f'
            % (-x, -y, -z))

    def _restore_axis(self, position, axis):
        pos = list(position)
        self.gcode.run_script_from_command("G90")
        self.gcode_move.cmd_G1(
            self.gcode.create_gcode_command("G0", "G0",
                                            self._position_to_xyz(pos, axis)))

    def run_gcode(self, name, template, extra_context):
        curtime = self.printer.get_reactor().monotonic()
        context = {
            **template.create_template_context(),
            'tool': self.active_tool.get_status(
                curtime) if self.active_tool else {},
            'toolchanger': self.get_status(curtime),
            **extra_context,
        }
        template.run_gcode_from_command(context)

    def cmd_SET_TOOL_PARAMETER(self, gcmd):
        tool = self._get_tool_from_gcmd(gcmd)
        name = gcmd.get("PARAMETER")
        value = ast.literal_eval(gcmd.get("VALUE"))
        tool.set_parameter(name, value)

    def cmd_RESET_TOOL_PARAMETER(self, gcmd):
        tool = self._get_tool_from_gcmd(gcmd)
        name = gcmd.get("PARAMETER")
        tool.reset_parameter(name)

    def cmd_SAVE_TOOL_PARAMETER(self, gcmd):
        tool = self._get_tool_from_gcmd(gcmd)
        name = gcmd.get("PARAMETER")
        if name not in tool.params:
            raise gcmd.error('Tool does not have parameter %s' % (name))
        tool.save_parameter(name)

    def cmd_ADJUST_Z_AFTER_TOOL_NOZZLE_HOME(self, gcmd):
        tool = self.active_tool
        if not tool:
            raise gcmd.error("ADJUST_Z_AFTER_TOOL_NOZZLE_HOME - no active tool")
        self._adjust_z_position_for_tool(tool)

    def _adjust_z_position_for_tool(self, tool):
        z_offset = tool.gcode_z_offset
        if z_offset != 0.0:
            logging.info(f"Toolchanger: Adjusting Z position after homing move by {z_offset}")
            toolhead = self.printer.lookup_object('toolhead')
            pos = list(toolhead.get_position())
            pos[2] += z_offset
            toolhead.set_position(pos)

    def ensure_homed(self, gcmd):
        if not self.uses_axis:
            return
        toolhead = self.printer.lookup_object('toolhead')
        curtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_kinematics().get_status(curtime)['homed_axes']
        needs_homing = any(axis not in homed for axis in self.uses_axis)
        if not needs_homing:
            return
        toolhead.wait_moves()
        curtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_kinematics().get_status(curtime)['homed_axes']
        axis_to_home = list(filter(lambda a: a not in homed, self.uses_axis))
        if not axis_to_home:
            return
        if self.on_axis_not_homed == ON_AXIS_NOT_HOMED_ABORT:
            raise gcmd.error(
                "Cannot perform toolchange, axis not homed. Required: %s, homed: %s"
                % (self.uses_axis, homed))
        axis_str = " ".join(axis_to_home).upper()
        gcmd.respond_info('Homing%s before toolchange' % (axis_str,))
        self.gcode.run_script_from_command("G28 %s" % (axis_str,))
        toolhead.wait_moves()
        curtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_kinematics().get_status(curtime)['homed_axes']
        axis_to_home = list(filter(lambda a: a not in homed, self.uses_axis))
        if axis_to_home:
            raise gcmd.error(
                "Cannot perform toolchange, required axis still not homed "
                "after homing move. Required: %s, homed: %s"
                % (self.uses_axis, homed))

    class sentinel:
        pass

    def gcmd_tool(self, gcmd, default=sentinel, extra_number_arg=None):
        tool_name = gcmd.get('TOOL', None)
        tool_number = gcmd.get_int('T', None)
        if tool_number is None and extra_number_arg:
            tool_number = gcmd.get_int(extra_number_arg, None)
        tool = None
        if tool_name:
            tool = self.printer.lookup_object(tool_name)
        if tool_number is not None:
            tool = self.lookup_tool(tool_number)
            if not tool:
                raise gcmd.error(f"Tool #{tool_number} is not assigned")
        if tool is None:
            if default == sentinel:
                raise gcmd.error('Missing TOOL=<name> or T=<number>')
            tool = default
        return tool

    def _ensure_toolchanger_ready(self, gcmd):
        if self.status not in [STATUS_READY, STATUS_CHANGING]:
            raise gcmd.error(
                f"VERIFY_TOOL_DETECTED: toolchanger not ready: status = {self.status}")


class FanSwitcher:
    def __init__(self, toolchanger, config):
        self.toolchanger = toolchanger
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.config = config
        self.has_multi_fan = bool(config.get_prefix_sections('multi_fan'))
        self.has_printer_fan = bool(config.has_section('fan'))
        self.pending_speed = None
        self.active_fan = None
        self.transfer_fan_speed = toolchanger.transfer_fan_speed
        if self.has_printer_fan:
            raise config.error(
                "Cannot use tool fans together with [fan], use [fan_generic] for tool fans.")
        if not self.has_multi_fan and not self.has_printer_fan:
            self.gcode.register_command("M106", self.cmd_M106)
            self.gcode.register_command("M107", self.cmd_M107)

    def activate_fan(self, fan):
        if self.has_multi_fan:
            self.gcode.run_script_from_command("ACTIVATE_FAN FAN='%s'" % (fan.name,))
            return
        if self.active_fan == fan or not self.transfer_fan_speed:
            return
        speed_to_set = self.pending_speed
        if self.active_fan:
            speed_to_set = self.active_fan.get_status(0)['speed']
            self.gcode.run_script_from_command(
                "SET_FAN_SPEED FAN='%s' SPEED=%s"
                % (self.active_fan.fan_name, 0.0))
        self.active_fan = fan
        if speed_to_set is not None:
            if self.active_fan:
                self.pending_speed = None
                self.gcode.run_script_from_command(
                    "SET_FAN_SPEED FAN='%s' SPEED=%s"
                    % (self.active_fan.fan_name, speed_to_set))
            else:
                self.pending_speed = speed_to_set

    def cmd_M106(self, gcmd):
        tool = self.toolchanger.gcmd_tool(
            gcmd, default=self.toolchanger.active_tool, extra_number_arg='P')
        speed = gcmd.get_float('S', 255., minval=0.) / 255.
        self.set_speed(speed, tool)

    def cmd_M107(self, gcmd):
        tool = self.toolchanger.gcmd_tool(
            gcmd, default=self.toolchanger.active_tool, extra_number_arg='P')
        self.set_speed(0.0, tool)

    def set_speed(self, speed, tool):
        if tool and tool.fan:
            self.gcode.run_script_from_command(
                "SET_FAN_SPEED FAN='%s' SPEED=%s" % (tool.fan.fan_name, speed))
        else:
            self.pending_speed = speed


class ToolGcodeTransform:
    def __init__(self):
        self.next_transform = None
        self.tool = None
        self.axes = ''

    def set_tool(self, tool, axes='XYZ'):
        self.tool = tool
        requested_axes = str(axes).upper()
        self.axes = ''.join(axis for axis in 'XYZ'
                            if axis in requested_axes) if tool else ''

    def _offsets(self):
        if not self.tool:
            return (0., 0., 0.)
        enabled = set(self.axes)
        return (
            self.tool.gcode_x_offset if 'X' in enabled else 0.,
            self.tool.gcode_y_offset if 'Y' in enabled else 0.,
            self.tool.gcode_z_offset if 'Z' in enabled else 0.,
        )

    def move(self, newpos, speed):
        if not self.tool:
            return self.next_transform.move(newpos, speed)
        offsets = self._offsets()
        transformed_pos = [
            newpos[0] + offsets[0],
            newpos[1] + offsets[1],
            newpos[2] + offsets[2],
        ] + newpos[3:]
        return self.next_transform.move(transformed_pos, speed)

    def get_position(self):
        base_pos = self.next_transform.get_position()
        if not self.tool:
            return base_pos
        offsets = self._offsets()
        return [
            base_pos[0] - offsets[0],
            base_pos[1] - offsets[1],
            base_pos[2] - offsets[2],
        ] + base_pos[3:]


def get_params_dict(config):
    result = {}
    for option in config.get_prefix_options('params_'):
        try:
            result[option] = ast.literal_eval(config.get(option))
        except ValueError:
            raise config.error(
                "Option '%s' in section '%s' is not a valid literal"
                % (option, config.get_name()))
    return result

def load_config(config):
    return Toolchanger(config)

def load_config_prefix(config):
    return Toolchanger(config)
