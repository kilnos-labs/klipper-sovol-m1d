# Filament Motion Sensor Module
#
# Copyright (C) 2021 Joshua Wherrett <thejoshw.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
from . import filament_switch_sensor

CHECK_RUNOUT_TIMEOUT = .250

class EncoderSensor:
    def __init__(self, config):
        # Read config
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        switch_pin = config.get('switch_pin')
        self.extruder_name = config.get('extruder', None)
        self.stepper_name = config.get('stepper', None)
        initial_source = config.get('initial_source', 'extruder')
        self._requested_source = str(initial_source).strip().upper()
        self.detection_length = config.getfloat(
                'detection_length', 7., above=0.)
        self.check_printing = config.getboolean(
                'check_printing', False)
        self.pulses_per_rotation = config.getint(
                'pulses_per_rotation', 1, minval=1)
        self.count_on_rising_edge = config.getboolean(
                'count_on_rising_edge', True)
        self.mm_per_pulse = config.getfloat('mm_per_pulse', None, above=0.)
        if self.mm_per_pulse is None:
            wheel_circumference = config.getfloat(
                    'wheel_circumference', None, above=0.)
            wheel_diameter = config.getfloat('wheel_diameter', None, above=0.)
            if wheel_circumference is None and wheel_diameter is not None:
                wheel_circumference = wheel_diameter * math.pi
            if wheel_circumference is not None:
                self.mm_per_pulse = wheel_circumference / self.pulses_per_rotation
        # Configure pins
        buttons = self.printer.load_object(config, 'buttons')
        buttons.register_buttons([switch_pin], self.encoder_event)
        # Get printer objects
        self.reactor = self.printer.get_reactor()
        self.runout_helper = filament_switch_sensor.RunoutHelper(config)
        self.gcode = self.printer.lookup_object('gcode')
        self.get_status = self._get_status
        self.extruder = None
        self.stepper = None
        self.motion_source = None
        self.motion_source_type = None
        self.force_move = None
        self.estimated_print_time = None
        # Initialise internal state
        self.filament_runout_pos = None
        self.pulse_count = 0
        self.pulse_count_since_reset = 0
        self.distance_mm = 0.0
        self.distance_mm_since_reset = 0.0
        self.last_pulse_time = None
        self.enabled = True
        # Register commands and event handlers
        self.printer.register_event_handler('klippy:ready',
                self._handle_ready)
        self.printer.register_event_handler('idle_timeout:printing',
                self._handle_printing)
        self.printer.register_event_handler('idle_timeout:ready',
                self._handle_not_printing)
        self.printer.register_event_handler('idle_timeout:idle',
                self._handle_not_printing)
        self.gcode.register_mux_command(
            "SET_FILAMENT_MOTION_SENSOR", "SENSOR", self.name,
            self.cmd_SET_FILAMENT_MOTION_SENSOR,
            desc=self.cmd_SET_FILAMENT_MOTION_SENSOR_help)
        self.gcode.register_mux_command(
            "QUERY_FILAMENT_MOTION_SENSOR", "SENSOR", self.name,
            self.cmd_QUERY_FILAMENT_MOTION_SENSOR,
            desc=self.cmd_QUERY_FILAMENT_MOTION_SENSOR_help)
        self.gcode.register_mux_command(
            "RESET_FILAMENT_MOTION_SENSOR", "SENSOR", self.name,
            self.cmd_RESET_FILAMENT_MOTION_SENSOR,
            desc=self.cmd_RESET_FILAMENT_MOTION_SENSOR_help)
    def _update_filament_runout_pos(self, eventtime=None):
        if eventtime is None:
            eventtime = self.reactor.monotonic()
        self.filament_runout_pos = (
                self._get_extruder_pos(eventtime) +
                self.detection_length)
    def _handle_ready(self):
        if self.extruder_name is not None:
            self.extruder = self.printer.lookup_object(self.extruder_name)
        self.force_move = self.printer.lookup_object('force_move')
        self.estimated_print_time = (
                self.printer.lookup_object('mcu').estimated_print_time)
        self._set_motion_source(self._requested_source)
        self._update_filament_runout_pos()
        self._extruder_pos_update_timer = self.reactor.register_timer(
                self._extruder_pos_update_event)
    def _handle_printing(self, print_time):
        self.reactor.update_timer(self._extruder_pos_update_timer,
                self.reactor.NOW)
    def _handle_not_printing(self, print_time):
        if self.check_printing:
            self.reactor.update_timer(self._extruder_pos_update_timer,
                    self.reactor.NOW)
        else:
            self.reactor.update_timer(self._extruder_pos_update_timer,
                    self.reactor.NEVER)
    def _get_extruder_pos(self, eventtime=None):
        if eventtime is None:
            eventtime = self.reactor.monotonic()
        print_time = self.estimated_print_time(eventtime)
        if self.motion_source_type == "STEPPER":
            mcu_pos = self.motion_source.get_past_mcu_position(print_time)
            return self.motion_source.mcu_to_commanded_position(mcu_pos)
        return self.motion_source.find_past_position(print_time)
    def _extruder_pos_update_event(self, eventtime):
        extruder_pos = self._get_extruder_pos(eventtime)
        # Check for filament runout
        self.runout_helper.note_filament_present(eventtime,
                extruder_pos < self.filament_runout_pos)
        return eventtime + CHECK_RUNOUT_TIMEOUT
    def encoder_event(self, eventtime, state):
        if not self.enabled:
            return
        if self.motion_source is not None:
            if state == self.count_on_rising_edge:
                self.pulse_count += 1
                self.pulse_count_since_reset += 1
                if self.mm_per_pulse is not None:
                    self.distance_mm += self.mm_per_pulse
                    self.distance_mm_since_reset += self.mm_per_pulse
                self.last_pulse_time = eventtime
                self._update_filament_runout_pos(eventtime)
            # Check for filament insertion
            # Filament is always assumed to be present on an encoder event
            self.runout_helper.note_filament_present(eventtime, True)

    def _set_motion_source(self, source):
        source = str(source).strip().upper()
        if source in ("EXTRUDER", "MOTION_QUEUE"):
            if self.extruder is None:
                raise self.printer.config_error(
                    "filament_motion_sensor %s: extruder not configured" % (self.name,))
            self.motion_source = self.extruder
            self.motion_source_type = "EXTRUDER"
        elif source in ("STEPPER", "FEED_STEPPER"):
            if self.stepper_name is None:
                raise self.printer.config_error(
                    "filament_motion_sensor %s: stepper not configured" % (self.name,))
            self.motion_source = self.force_move.lookup_stepper(self.stepper_name)
            self.motion_source_type = "STEPPER"
        else:
            raise self.printer.config_error(
                "filament_motion_sensor %s: invalid initial_source '%s'"
                % (self.name, source))
        if self.estimated_print_time is not None:
            self._update_filament_runout_pos()

    def _reset_counters(self, eventtime=None):
        if eventtime is None:
            eventtime = self.reactor.monotonic()
        self.pulse_count_since_reset = 0
        self.distance_mm_since_reset = 0.0
        self.last_pulse_time = eventtime
        if self.motion_source is not None:
            self._update_filament_runout_pos(eventtime)

    def _get_status(self, eventtime):
        s = dict(self.runout_helper.get_status(eventtime))
        s.update({
            "source": self.motion_source_type,
            "pulse_count": self.pulse_count,
            "pulse_count_since_reset": self.pulse_count_since_reset,
            "distance_mm": self.distance_mm,
            "distance_mm_since_reset": self.distance_mm_since_reset,
            "mm_per_pulse": self.mm_per_pulse,
            "pulses_per_rotation": self.pulses_per_rotation,
            "enabled": self.enabled,
            "last_pulse_time": self.last_pulse_time,
        })
        return s

    cmd_SET_FILAMENT_MOTION_SENSOR_help = "Set filament motion sensor source or enable/disable"
    def cmd_SET_FILAMENT_MOTION_SENSOR(self, gcmd):
        if self.estimated_print_time is None:
            raise gcmd.error("Filament Motion Sensor %s not ready" % (self.name,))
        enable = gcmd.get_int('ENABLE', None, minval=0, maxval=1)
        if enable is not None:
            self.enabled = bool(enable)
            return
        source = gcmd.get('SOURCE', None)
        if source is None:
            raise gcmd.error("Must specify SOURCE=EXTRUDER or SOURCE=STEPPER")
        self._requested_source = str(source).strip().upper()
        if self._requested_source not in ("EXTRUDER", "STEPPER"):
            raise gcmd.error("Invalid SOURCE, use EXTRUDER or STEPPER")
        self._set_motion_source(self._requested_source)
        #logging.info("FMS %s: %s" % (self.name, self.motion_source_type))

    cmd_QUERY_FILAMENT_MOTION_SENSOR_help = "Query filament motion sensor pulse/distance counters"
    def cmd_QUERY_FILAMENT_MOTION_SENSOR(self, gcmd):
        if self.mm_per_pulse is None:
            dist_msg = "distance_mm=unknown"
        else:
            dist_msg = "distance_mm=%.3f distance_mm_since_reset=%.3f" % (
                self.distance_mm, self.distance_mm_since_reset)
        gcmd.respond_info(
            "Filament Motion Sensor %s: source=%s pulse_count=%d pulse_count_since_reset=%d %s"
            % (self.name, self.motion_source_type, self.pulse_count,
               self.pulse_count_since_reset, dist_msg))

    cmd_RESET_FILAMENT_MOTION_SENSOR_help = "Reset filament motion sensor pulse/distance counters"
    def cmd_RESET_FILAMENT_MOTION_SENSOR(self, gcmd):
        if self.estimated_print_time is None:
            raise gcmd.error("Filament Motion Sensor %s not ready" % (self.name,))
        self._reset_counters()
        #logging.info("Filament Motion Sensor %s: counters reset" % (self.name,))

def load_config_prefix(config):
    return EncoderSensor(config)
