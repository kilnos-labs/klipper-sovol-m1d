# Auxiliary feed system for multi-channel filament handling
#
# Copyright (C) 2026  User
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import ast
import configparser
import logging
import threading
import time

from . import force_move

CHANNEL_COUNT = 6
FIRST_CHANNEL = 1
CHANNEL_SPACING = 10.0
SELECTOR_STEPPER_NAME = "tool_changer_stepper"
FEED_STEPPER_NAME = "feed_stepper"
NOZZLE_SENSOR_NAME = "nozzle_filament_1"
NEOPIXEL_NAME = "feed_neopixel"

FEED_CURRENT_NORMAL = 0.2
FEED_CURRENT_HIGH = 0.8

DEFAULT_SELECTOR_VELOCITY = 100.0
DEFAULT_HOMING_RETRACT = 2.5
DEFAULT_PREFEED_LENGTH = 100.0
DEFAULT_PREFEED_VELOCITY = 35.0
DEFAULT_LOAD_TIMEOUT = 0.0
DEFAULT_UNLOAD_MAX_LENGTH = 800.0
DEFAULT_UNLOAD_ASYNC_VELOCITY = 50.0
DEFAULT_UNLOAD_ASYNC_LENGTH = 1200.0
DEFAULT_UNLOAD_CHECK_LENGTH = 200.0
DEFAULT_UNLOAD_CHECK_RATIO = 0.7
DEFAULT_LOAD_CHECK_INTERVAL = 50.0
DEFAULT_LOAD_ERROR_THRESHOLD = 8.0
DEFAULT_SYNC_CHECK_INTERVAL = 50.0
DEFAULT_SYNC_CHECK_MIN_INTERVAL = 0.05
DEFAULT_SYNC_ERROR_THRESHOLD = 5.0
DEFAULT_SWITCH_DEBOUNCE_COUNT = 2
DEFAULT_DETECTION_LENGTH = 10.0
DEFAULT_CONFIRM_WINDOW_LENGTH = 20.0
DEFAULT_PAUSE_DELAY = 3.0
MM_PER_PULSE = 4.5

LOAD_SEGMENT_LENGTH = 20.0
LOAD_FAST_VELOCITY = 50.0
LOAD_ACCEL = 1200.0
LOAD_POLL_TIMEOUT_FACTOR = 1.0
LOAD_POLL_TIMEOUT_EXTRA = 0.05
LOAD_POLL_INTERVAL = 0.02
SYNC_MOVED_SUSPICIOUS = 1000.0
SYNC_CHECK_INTERVAL_TIME = 1.0
SELECTOR_MOVE_EXTRA_TIME = 0.05
PREFEED_DONE_EXTRA_TIME = 0.5
LED_URGENT_DELAY = 0.2
BLINK_INTERVAL = 1.0
MONITOR_INTERVAL = 0.5
STARTUP_LED_DELAY = 4.0
STARTUP_MONITOR_DELAY = 3.0

LED_OFF = "OFF"
LED_GREEN = "GREEN"
LED_GREEN_BLINK = "GREEN_BLINK"
LED_ORANGE = "ORANGE"

LED_COLOR_MAP = {
    LED_OFF: (0.0, 0.0, 0.0, 0.0),
    LED_GREEN: (0.0, 0.01, 0.0, 0.0),
    LED_ORANGE: (0.05, 0.01, 0.0, 0.0),
}

SYSTEM_IDLE = "idle"
SYSTEM_PRINTING = "printing"
SYSTEM_LOADING = "loading"
SYSTEM_UNLOADING = "unloading"
SYSTEM_PREFEEDING = "prefeeding"
JAM_STATE_IDLE = "IDLE"
JAM_STATE_PRINTING = "PRINTING"
JAM_STATE_PAUSED = "PAUSED"

class ChannelState(object):
    """Runtime state for a single filament channel."""

    def __init__(self, channel, switch_sensor, motion_sensor):
        self.channel = channel
        self.switch_sensor_name = switch_sensor
        self.motion_sensor_name = motion_sensor
        self.switch_obj = None
        self.motion_obj = None
        self.state = LED_OFF
        self.switch_last_state = False
        self.switch_debounce_count = 0
        self.switch_debounce_confirmed = None
        self.jam_detected = False
        self.double_check_mode = False
        self.check_start_pos = 0.0
        self.window_end_pos = None
        self.last_pulse_count = 0
        self.sync_checkpoint = 0.0
        self.sync_last_reset_mm = 0.0
        self.load_checkpoint = 0.0
        self.last_position = 0.0
        self.pause_triggered = False
        self.was_filament_removed = False
        self.accumulated_mm = 0.0     
        self.last_mcu_pos = 0         
        self.calibrated = False       
        self.window_reset_pending = False
        self.overflow_count = 0        
        self.confirm_mode = False     

    def to_dict(self):
        """Return a plain dict for compatibility with legacy callers."""
        return {
            'channel': self.channel,
            'switch_sensor': self.switch_sensor_name,
            'motion_sensor': self.motion_sensor_name,
            'state': self.state,
            'switch_last_state': self.switch_last_state,
            'switch_debounce_count': self.switch_debounce_count,
            'switch_debounce_confirmed': self.switch_debounce_confirmed,
            'jam_detected': self.jam_detected,
            'double_check_mode': self.double_check_mode,
            'check_start_pos': self.check_start_pos,
            'window_end_pos': self.window_end_pos,
            'last_pulse_count': self.last_pulse_count,
            'sync_checkpoint': self.sync_checkpoint,
            'load_checkpoint': self.load_checkpoint,
            'last_position': self.last_position,
            'pause_triggered': self.pause_triggered,
            'was_filament_removed': self.was_filament_removed,
            'accumulated_mm': self.accumulated_mm,
            'calibrated': self.calibrated,
            'overflow_count': self.overflow_count,
            'confirm_mode': self.confirm_mode,
        }

class RuntimeState(object):
    """Global runtime state of the auxiliary feed system."""

    def __init__(self):
        self.loading = False
        self.unloading = False
        self.prefeeding = False
        self.jam_detection_disabled = False
        self.jam_detection_state = JAM_STATE_IDLE
        self.is_printing = False
        self.is_flexible_extruder = False
        self.selector_homed = False
        self.channel_change_in_progress = False
        self.waiting_for_selector_homing = False
        self.is_homing = False
        self.sync_mode = True
        self.current_channel = 1
        self.prefeed_queue = []
        self.active_prefeed_channel = None
        self.load_start_time = None
        self.unload_start_time = None
        self.unload_failed_reason = None
        self.last_sync_check_time = 0.0

class AuxiliaryFeed(object):
   
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')

        self._init_logger()
        self._load_config(config)
        self._init_channels()
        self.runtime = RuntimeState()
        self._init_peripherals()
        self._register_commands()
        self._register_events()

    def _respond_prompt(self, msg):
        self.printer.lookup_object('gcode_macro')._action_respond_prompt(msg)

    def _init_logger(self):

        self.logger = logging.getLogger('AuxFeed')

    def _load_config(self, config):
        """Parse configuration parameters."""
        self.selector_velocity = config.getfloat(
            'selector_velocity', DEFAULT_SELECTOR_VELOCITY)
        self.homing_retract_distance = config.getfloat(
            'homing_retract_distance', DEFAULT_HOMING_RETRACT)
        self.prefeed_length = config.getfloat(
            'prefeed_length', DEFAULT_PREFEED_LENGTH)
        self.prefeed_velocity = config.getfloat(
            'prefeed_velocity', DEFAULT_PREFEED_VELOCITY)
        self.load_timeout = config.getfloat(
            'load_timeout', DEFAULT_LOAD_TIMEOUT, minval=0.)
        self.unload_max_length = config.getfloat(
            'unload_max_length', DEFAULT_UNLOAD_MAX_LENGTH)
        self.unload_async_velocity = config.getfloat(
            'unload_async_velocity', DEFAULT_UNLOAD_ASYNC_VELOCITY)
        self.unload_async_length_per_channel = {}
        for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
            self.unload_async_length_per_channel[i] = config.getfloat(
                'unload_async_length_%d' % i, DEFAULT_UNLOAD_ASYNC_LENGTH)
        self.unload_check_length = config.getfloat(
            'unload_check_length', DEFAULT_UNLOAD_CHECK_LENGTH, above=0.)
        self.unload_check_ratio = config.getfloat(
            'unload_check_ratio', DEFAULT_UNLOAD_CHECK_RATIO, minval=0.,
            maxval=1.)
        self.load_check_interval = config.getfloat(
            'load_check_interval', DEFAULT_LOAD_CHECK_INTERVAL)
        self.load_error_threshold = config.getfloat(
            'load_error_threshold', DEFAULT_LOAD_ERROR_THRESHOLD)
        self.sync_check_interval = config.getfloat(
            'sync_check_interval', DEFAULT_SYNC_CHECK_INTERVAL)
        self.sync_check_min_interval = config.getfloat(
            'sync_check_min_interval', DEFAULT_SYNC_CHECK_MIN_INTERVAL)
        self.sync_error_threshold = config.getfloat(
            'sync_error_threshold', DEFAULT_SYNC_ERROR_THRESHOLD)
        self.switch_debounce_count = config.getint(
            'switch_debounce_count', DEFAULT_SWITCH_DEBOUNCE_COUNT)
        self.detection_length = config.getfloat(
            'detection_length', DEFAULT_DETECTION_LENGTH, above=0.)
        self.clog_pulse_threshold = config.getint(
            'clog_pulse_threshold', 1, minval=1)
        self.pulse_overflow_reset_threshold = config.getint(
            'pulse_overflow_reset_threshold', 6, minval=1)
        self.confirm_window_length = config.getfloat(
            'confirm_window_length', DEFAULT_CONFIRM_WINDOW_LENGTH, above=0.)
        self.pause_on_runout = config.getboolean('pause_on_runout', True)
        self.pause_delay = config.getfloat(
            'pause_delay', DEFAULT_PAUSE_DELAY, minval=0.)
        self.mm_per_pulse = MM_PER_PULSE
        self.nozzle_to_channel = {i: i for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1)}

    def _init_channels(self):
      
        self.channels = {}
        for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
            self.channels[i] = ChannelState(
                i, 'fil_t%d' % i, 'fil_motion_t%d' % i)

    def _init_peripherals(self):
     
        self.toolhead = None
        self.mcu = None
        self.feed_stepper = None
        self.selector_stepper = None
        self.feed_mcu_stepper = None
        self.feed_tmc = None
        self._step_dist = None
        self.nozzle_sensor = None
        self.force_move = None
        self.flexible_extruder = None
        self._saved_variables = None
        self._neopixel = None
        self._led_helper = None
        self._last_tangle_check_mm = 0.0
        self._last_jam_channel = None
        self._log_throttle_ts = {}

        self.monitor_timer = None
        self.action_timer = None
        self.delayed_led_timer = None
        self.selector_timer = None
        self._blink_timers = {}
        self._blink_phase = {}

        self.load_complete_event = threading.Event()

        self.current_load_dist = 0
        self.load_segment_start_mcu_pos = 0
        self.load_segment_end_mm = 0.0
        self.load_poll_start_time = 0.0
        self.load_estimated_duration = 0.0
        self.prefeed_estimated_duration = 0.0
        self.unload_async_retract_dist = 0.0

    def _register_commands(self):
        commands = [
            ('AUX_FEED_LOAD_FILAMENT', self.cmd_AUX_FEED_LOAD_FILAMENT,
             "Load filament until nozzle sensor triggers"),
            ('AUX_FEED_UNLOAD_CHECK', self.cmd_AUX_FEED_UNLOAD_CHECK,
             "Synchronous unload pulse check"),
            ('AUX_FEED_UNLOAD_FILAMENT', self.cmd_AUX_FEED_UNLOAD_FILAMENT,
             "Unload filament"),
            ('AUX_FEED_SYNC_MODE', self.cmd_AUX_FEED_SYNC_MODE,
             "Set sync/async mode"),
            ('SELECT_CHANNEL', self.cmd_SELECT_CHANNEL,
             "Select filament channel"),
            ('AUX_FEED_RESET_STATE', self.cmd_AUX_FEED_RESET_STATE,
             "Force reset auxiliary feeder state"),
            ('AUX_FEED_RESET_LED', self.cmd_AUX_FEED_RESET_LED,
             "Reset all channel LED states"),
            ('AUX_FEED_RESET_ALL', self.cmd_AUX_FEED_RESET_ALL,
             "Reset state, LED and jam detection"),
            ('AUX_FEED_SELECTOR_HOMED', self.cmd_AUX_FEED_SELECTOR_HOMED,
             "Selector homing complete callback"),
            ('AUX_FEED_RESET_JAM_DETECTION', self.cmd_AUX_FEED_RESET_JAM_DETECTION,
             "Reset jam detection for current channel"),
            ('AUX_FEED_CALIBRATE_CLOG_DETECTION', self.cmd_AUX_FEED_CALIBRATE_CLOG_DETECTION,
             "Manual calibration: record stepper position and reset pulses for clog detection"),
            ('AUX_FEED_RESET_ALL_JAM', self.cmd_AUX_FEED_RESET_ALL_JAM,
             "Reset jam detection for all channels"),
            ('AUX_FEED_SET_JAM_DETECTION', self.cmd_AUX_FEED_SET_JAM_DETECTION,
             "Enable/disable jam detection temporarily"),
            ('AUX_FEED_CLEAR_END_PRINT', self.cmd_AUX_FEED_CLEAR_END_PRINT,
             "Clear LED and jam detection after print ends"),
            ('AUX_FEED_RESET_MOTION_PULSE', self.cmd_AUX_FEED_RESET_MOTION_PULSE,
             "Reset filament motion sensor pulse count for a channel"),
            ('AUX_FEED_CLOG_ALERT', self.cmd_AUX_FEED_CLOG_ALERT,
             "Report filament clog error and set channel LED to orange"),
            ('AUX_FEED_CLOG_CHECK', self.cmd_AUX_FEED_CLOG_CHECK,
             "Retry-read filament motion pulses after wash with settle delay"),
        ]
        for name, func, desc in commands:
            self.gcode.register_command(name, func, desc=desc)

    def _register_events(self):
        events = [
            ("klippy:connect", self._handle_connect),
            ("klippy:shutdown", self._handle_shutdown),
            ("idle_timeout:idle", self._on_idle_timeout_idle),
            ("idle_timeout:printing", self._on_idle_timeout_printing),
            ("idle_timeout:ready", self._on_idle_timeout_ready),
            ("aux_feed:prepare_channel", self._on_prepare_channel),
            ("pause_resume:resume", self._on_print_resumed),
            ("pause_resume:pause", self._on_print_paused),
        ]
        for event, handler in events:
            self.printer.register_event_handler(event, handler)

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.mcu = self.printer.lookup_object('mcu')

        self.feed_stepper = self._lookup_stepper('manual_stepper', FEED_STEPPER_NAME)
        if self.feed_stepper is None:
            self.feed_stepper = self._lookup_stepper('extruder_stepper', FEED_STEPPER_NAME)

        self.feed_tmc = self.printer.lookup_object(
            'tmc2209 extruder_stepper %s' % FEED_STEPPER_NAME, None)
        if self.feed_tmc is None:
            self.feed_tmc = self.printer.lookup_object(
                'tmc2209 manual_stepper %s' % FEED_STEPPER_NAME, None)

        self.selector_stepper = self._lookup_stepper('manual_stepper', SELECTOR_STEPPER_NAME)

        for ch in self.channels.values():
            ch.switch_obj = self.printer.lookup_object(
                'filament_switch_sensor %s' % ch.switch_sensor_name, None)
            ch.motion_obj = self.printer.lookup_object(
                'filament_motion_sensor %s' % ch.motion_sensor_name, None)

        self.nozzle_sensor = self.printer.lookup_object(
            'gcode_button %s' % NOZZLE_SENSOR_NAME, None)

        self.force_move = self.printer.lookup_object('force_move')
        self._saved_variables = self.printer.lookup_object('save_variables', None)

        self._neopixel = self.printer.lookup_object(
            'neopixel %s' % NEOPIXEL_NAME, None)
        if self._neopixel is not None:
            self._led_helper = self._neopixel.led_helper
        else:
            pass

        self.flexible_extruder = self.printer.lookup_object('flexible_extruder', None)
        if self.flexible_extruder is None:
            pass
        else:
            pass

        self._init_feed_mcu_stepper()
        self.reactor.register_timer(
            self._start_monitoring,
            self.reactor.monotonic() + STARTUP_MONITOR_DELAY)
        self.reactor.register_timer(
            self._init_led_on_startup,
            self.reactor.monotonic() + STARTUP_LED_DELAY)

    def _lookup_stepper(self, prefix, name):
        return self.printer.lookup_object('%s %s' % (prefix, name), None)

    def _init_feed_mcu_stepper(self):
        try:
            self.feed_mcu_stepper = self.force_move.lookup_stepper(FEED_STEPPER_NAME)
            self._step_dist = self.feed_mcu_stepper.get_step_dist()
        except Exception as e:
            self.feed_mcu_stepper = None
            self.logger.error(
                "AuxFeed: Failed to get MCU stepper '%s': %s. "
                "Sync jam detection will be disabled.", FEED_STEPPER_NAME, e)

    def _set_feed_current(self, run_current):
        if self.feed_tmc is None:
            return
        try:
            self.gcode.run_script_from_command(
                "SET_TMC_CURRENT STEPPER=%s CURRENT=%s"
                % (FEED_STEPPER_NAME, run_current))
        except Exception as e:
            pass

    def _boost_feed_current(self):
        self._set_feed_current(FEED_CURRENT_HIGH)

    def _restore_feed_current(self):
        self._set_feed_current(FEED_CURRENT_NORMAL)

    def _handle_shutdown(self):
        self.runtime.loading = False
        self.runtime.unloading = False
        self.runtime.prefeeding = False
        self.runtime.prefeed_queue = []
        self.runtime.active_prefeed_channel = None
        self.runtime.waiting_for_selector_homing = False
        self._cancel_timer('monitor_timer')
        self._cancel_timer('action_timer')
        self._cancel_timer('delayed_led_timer')
        self._cancel_timer('selector_timer')
        for channel in list(self._blink_timers.keys()):
            self._stop_blink(channel)

    def _cancel_timer(self, attr_name):
        timer = getattr(self, attr_name, None)
        if timer is not None:
            try:
                self.reactor.unregister_timer(timer)
            except Exception:
                pass
            setattr(self, attr_name, None)

    def _get_feed_position(self):
        try:
            if self.feed_mcu_stepper is not None:
                mcu_pos = self.feed_mcu_stepper.get_mcu_position()
                return self.feed_mcu_stepper.mcu_to_commanded_position(mcu_pos)
            elif self.flexible_extruder is not None:
                eventtime = self.reactor.monotonic()
                return self.flexible_extruder.find_past_position(eventtime)
            else:
                stepper = self.force_move.lookup_stepper(FEED_STEPPER_NAME)
                mcu_pos = stepper.get_mcu_position()
                return stepper.mcu_to_commanded_position(mcu_pos)
        except Exception:
            return None

    def _get_step_dist(self):
        if self._step_dist is not None:
            return self._step_dist
        if self.feed_mcu_stepper is not None:
            self._step_dist = self.feed_mcu_stepper.get_step_dist()
            return self._step_dist
        stepper = self.force_move.lookup_stepper(FEED_STEPPER_NAME)
        self._step_dist = stepper.get_step_dist()
        return self._step_dist

    def _read_saved_var_from_disk(self, varname, default=False):
        if self._saved_variables is None:
            return default
        filename = getattr(self._saved_variables, 'filename', None)
        if not filename:
            return default
        try:
            varfile = configparser.ConfigParser()
            varfile.read(filename)
            if (varfile.has_section('Variables')
                    and varfile.has_option('Variables', varname)):
                return ast.literal_eval(
                    varfile.get('Variables', varname))
        except Exception:
            return default
        return default

    def _is_print_jam_detection_disabled(self):
        if self.runtime.jam_detection_disabled:
            return True
        if self._saved_variables is None:
            return False
        try:
            variables = self._saved_variables.get_status(None).get('variables', {})
            if variables.get('print_jam_detection_disabled', False):
                return True
        except Exception:
            pass
        return self._read_saved_var_from_disk('print_jam_detection_disabled', False)

    def _get_switch_sensor_state(self, channel):
        sensor = self.channels[channel].switch_obj
        if not sensor:
            return False
        raw_state = sensor.runout_helper.filament_present
        ch = self.channels[channel]
        confirmed_state = ch.switch_debounce_confirmed
        if confirmed_state == raw_state:
            ch.switch_debounce_count = 0
        else:
            ch.switch_debounce_count += 1
            if ch.switch_debounce_count >= self.switch_debounce_count:
                ch.switch_debounce_confirmed = raw_state
                ch.switch_debounce_count = 0
                confirmed_state = raw_state
        return confirmed_state if confirmed_state is not None else raw_state

    def _get_nozzle_filament_present(self):
        sensor = getattr(self, 'nozzle_sensor', None)
        if sensor is None:
            return None
        return sensor.get_status(None).get('state') == 'PRESSED'

    def _is_actually_printing(self):
        try:
            vsd = self.printer.lookup_object('virtual_sdcard', None)
            if vsd is not None:
                file_path = vsd.file_path()
                if file_path:
                    print_stats = self.printer.lookup_object('print_stats', None)
                    if print_stats is not None:
                        status = print_stats.get_status(self.reactor.monotonic())
                        state = status.get('state', '')
                        if state == 'printing':
                            return True
                        if state == 'paused':
                            return False
                    return False
        except Exception:
            pass
        return False

    def _is_paused(self):
        try:
            print_stats = self.printer.lookup_object('print_stats', None)
            if print_stats is not None:
                status = print_stats.get_status(self.reactor.monotonic())
                return status.get('state', '') == 'paused'
        except Exception:
            pass
        return False

    def _get_idle_timeout_state(self):
        try:
            idle_timeout = self.printer.lookup_object('idle_timeout', None)
            if idle_timeout is not None:
                status = idle_timeout.get_status(self.reactor.monotonic())
                return status.get('state', 'Unknown')
        except Exception:
            pass
        return 'Unknown'

    def _get_dual_carriage_mode(self):
        try:
            dual_carriage = self.printer.lookup_object('dual_carriage', None)
            if dual_carriage:
                status = dual_carriage.get_status(self.reactor.monotonic())
                mode = status.get('mode', '')
                if mode in ('COPY', 'MIRROR'):
                    return mode
                for key in ('carriage_1', 'carriage_2'):
                    if status.get(key) in ('COPY', 'MIRROR'):
                        return status[key]
                if mode:
                    return mode
        except Exception:
            pass
        return 'FULL_CONTROL'

    def _is_flexible_extruder(self):
        try:
            toolhead = self.printer.lookup_object('toolhead', None)
            if toolhead:
                status = toolhead.get_status(self.reactor.monotonic())
                current_extruder = status.get('extruder', '')

                return current_extruder == 'flexible_extruder'
        except Exception as e:
            pass
           
        return self.runtime.is_flexible_extruder

    def _is_selector_enabled(self):
        if self.selector_stepper is None:
            return False
        try:
            stepper_enable = self.printer.lookup_object('stepper_enable')
            if SELECTOR_STEPPER_NAME in stepper_enable.steppers:
                enabled = stepper_enable.steppers[SELECTOR_STEPPER_NAME]
                return enabled
            home_state = getattr(self.selector_stepper, 'home_state', False)
            return home_state
        except Exception as e:
            return False

    def _trigger_selector_homing(self):
        if self.runtime.selector_homed:
            return True
        self.runtime.is_homing = True
        self.runtime.selector_homed = False
        self.runtime.waiting_for_selector_homing = True
        try:
            self.gcode.run_script_from_command("_SELECTOR_HOME")
        except Exception as e:
            self.runtime.waiting_for_selector_homing = False
            return False
        return False

    def _get_current_nozzle_id(self):
        nozzle_id = -1
        try:
            nozzle_changer = self.printer.lookup_object('nozzle_changer', None)
            if nozzle_changer is not None:
                nozzle_id = nozzle_changer.get_current_nozzle_id()
        except Exception:
            pass
        return nozzle_id

    def _get_toolchanger_tool_number(self):
        try:
            toolchanger = self.printer.lookup_object('toolchanger', None)
            if toolchanger is not None:
                return int(toolchanger.get_status(
                    self.reactor.monotonic())['tool_number'])
        except Exception:
            pass
        return -1

    def _switch_to_current_nozzle_channel(self):
        nozzle_id = self._get_current_nozzle_id()
        if 1 <= nozzle_id <= CHANNEL_COUNT:
            self._exec_gcode("SELECT_CHANNEL NOZZLE=%d" % nozzle_id)
            return
        fallback = self._get_toolchanger_tool_number()
        if 1 <= fallback <= CHANNEL_COUNT:
            self._exec_gcode("SELECT_CHANNEL NOZZLE=%d" % fallback)
            return
        # Keep the explicitly selected channel; never overwrite it with a
        # placeholder derived from a transient slot-sensor inference.
        self._log_throttled(
            'switch_channel_keep',
            "AuxFeed: nozzle_id invalid (%s), keep explicit channel %s",
            nozzle_id, self.runtime.current_channel)

    def _log_throttled(self, key, msg, *args):
        now = self.reactor.monotonic()
        last = self._log_throttle_ts.get(key, 0.0)
        if now - last < 30.0:
            return
        self._log_throttle_ts[key] = now
        self.logger.warning(msg, *args)

    def _wait_for_motion_idle(self):
        if self.printer.is_shutdown():
            return
        toolhead = getattr(self, 'toolhead', None)
        if toolhead is None:
            toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is not None:
            toolhead.wait_moves()

    def _set_sync_mode(self, sync):
        if self.runtime.sync_mode == sync:
            return
        self.runtime.sync_mode = sync
        queue = 'flexible_extruder' if sync else ''
        self._exec_gcode(
            "SYNC_EXTRUDER_MOTION EXTRUDER=%s MOTION_QUEUE=%s" %
            (FEED_STEPPER_NAME, queue))

    def _do_move(self, distance, velocity):
        self._exec_gcode("G1 E%s F%s" % (distance, velocity))


    def _exec_gcode(self, cmd):
        if self.printer.is_shutdown():
            return
        try:
            self.gcode.run_script_from_command(cmd)
        except Exception:
            if self.printer.is_shutdown():
                return

    def _reset_state(self):
      
        self.runtime.loading = False
        self.runtime.unloading = False
        self.runtime.prefeeding = False
        self.runtime.prefeed_queue = []
        self.runtime.active_prefeed_channel = None
        self.runtime.current_channel = 1
        self.runtime.sync_mode = True
        self.runtime.selector_homed = False
        self.runtime.waiting_for_selector_homing = False
        self.runtime.load_start_time = None
        self.runtime.unload_start_time = None
        self.runtime.channel_change_in_progress = False
        self.runtime.is_homing = False
        self._cancel_timer('action_timer')
        self._cancel_timer('delayed_led_timer')
        self._cancel_timer('selector_timer')
        for channel in list(self._blink_timers.keys()):
            self._stop_blink(channel)

    def _reset_leds(self, force=False):
       
        if force:
            self._clear_led_fault_codes()
        self._update_all_leds(force=force)

    def _clear_led_fault_codes(self):
      
        for ch in self.channels.values():
            ch.state = LED_OFF
            ch.pause_triggered = False
            ch.was_filament_removed = False
            ch.last_pulse_count = 0
            ch.sync_last_reset_mm = 0.0
            ch.sync_checkpoint = 0.0
            ch.load_checkpoint = 0.0
            ch.last_position = 0.0
            ch.switch_debounce_count = 0
            ch.switch_debounce_confirmed = None

    def _clear_fault_codes(self):
        
        self._clear_led_fault_codes()
        self._clear_all_channels_jam_state(reset_calibrated=True)
        self._last_tangle_check_mm = 0.0
        self._last_jam_channel = None
        self._clear_flexible_heating_flag()

    def _clear_flexible_heating_flag(self):
        gvar = self.printer.lookup_object('gcode_macro _global_var', None)
        if gvar is not None and hasattr(gvar, 'variable_flexible_head_heating_completed'):
            gvar.variable_flexible_head_heating_completed = False

    def _reset_channel_jam_detection(self, channel, eventtime=None, reset_calibrated=False):

        if eventtime is None:
            eventtime = self.reactor.monotonic()
        try:
            current_pos = self._get_feed_position()
            if current_pos is None:
                current_pos = 0.0
        except Exception as e:
            current_pos = 0.0
        ch = self.channels[channel]
        ch.window_end_pos = None
        ch.double_check_mode = False
        ch.confirm_mode = False
        ch.jam_detected = False
        ch.check_start_pos = current_pos
        ch.accumulated_mm = 0.0
        if self.feed_mcu_stepper is not None:
            ch.last_mcu_pos = self.feed_mcu_stepper.get_mcu_position()
        if reset_calibrated:
            ch.calibrated = False
        if not self._reset_motion_sensor_counters(channel):
            ch.calibrated = False
            return False
        return True

    def _clear_all_channels_jam_state(self, reset_calibrated=False):
        
        for ch_num in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
            self._reset_channel_jam_detection(ch_num, reset_calibrated=reset_calibrated)

    def _clear_end_print(self):
       
        self._reset_leds(force=True)
        self._clear_all_channels_jam_state()
        self.gcode.respond_info("AuxFeed: End-of-print clear complete")

    def _reset_all(self):
       
        self._reset_state()
        self._clear_fault_codes()

    def _check_all_channels_jam_accumulation(self, eventtime):
       
        if self._is_print_jam_detection_disabled():
            return
        if self.runtime.channel_change_in_progress:
            return
        if self.runtime.loading or self.runtime.unloading:
            return
        if not self._is_actually_printing():
            return
        if not self.runtime.sync_mode:
            return

        if self.feed_mcu_stepper is None:
            return
        try:
            current_mcu_pos = self.feed_mcu_stepper.get_mcu_position()
        except Exception as e:
            return

        selected_channel = self.runtime.current_channel
        flexible_channel = self._get_fed_channel()
        if not 1 <= flexible_channel <= CHANNEL_COUNT:
            self._log_throttled(
                'jam_no_valid_channel',
                "AuxFeed: no valid physical nozzle channel "
                "(selected_channel=%s), skip jam check", selected_channel)
            return
        if selected_channel != flexible_channel:
            self._log_throttled(
                'jam_selected_channel_mismatch',
                "AuxFeed: selected channel Ch%s does not match physical "
                "nozzle channel Ch%s, skip jam check",
                selected_channel, flexible_channel)
            return
        for ch_num, ch in self.channels.items():
            if not ch.calibrated:
                continue
            if ch_num != flexible_channel:
                continue

            if ch.window_reset_pending:
                if not self._reset_motion_sensor_counters(ch_num):
                    # Keep the completed window pending and retry the reset on
                    # the next monitor tick.  Never evaluate stale pulses.
                    return
                ch.window_reset_pending = False
                ch.accumulated_mm = 0.0
                ch.last_mcu_pos = current_mcu_pos  # discard extrusion between settlement and reset

            delta = current_mcu_pos - ch.last_mcu_pos
            if delta > 0:
                ch.accumulated_mm += delta * self._get_step_dist()
            ch.last_mcu_pos = current_mcu_pos

            # The confirm window is terminated only by reaching its extrusion
            # length or by one of the channel reset points.
            window_length = (self.confirm_window_length
                             if ch.confirm_mode else self.detection_length)
            if ch.accumulated_mm >= window_length:
                pulses = self._get_channel_pulse_count(ch_num, eventtime)
                if pulses is None:
                    # A sensor failure is not evidence of a clog.  Preserve
                    # the window and retry instead of converting the error to
                    # a zero-pulse jam.
                    return
                if pulses >= self.clog_pulse_threshold:
                    if pulses > self.pulse_overflow_reset_threshold:
                        ch.double_check_mode = True
                    ch.confirm_mode = False
                    ch.window_reset_pending = True
                    if ch.jam_detected:
                        ch.jam_detected = False
                else:
                    ch.window_reset_pending = True
                    if ch.confirm_mode:
                        ch.confirm_mode = False
                        self._handle_jam_detected(ch_num, pulses)
                    elif ch.double_check_mode:
                        ch.confirm_mode = True
                    else:
                        self._handle_jam_detected(ch_num, pulses)

    def _handle_jam_detected(self, channel, pulses=0):
        if self.channels[channel].jam_detected:
            return
        if not self._is_actually_printing():
            return
        is_detected = self._get_switch_sensor_state(channel)
        if not is_detected:
            return
        if not self.pause_on_runout:
            return
        fed_channel = self._get_fed_channel()
        if channel != fed_channel:
            self._log_throttled(
                'jam_channel_mismatch',
                "AuxFeed: jam on Ch%s ignored, fed channel is %s",
                channel, fed_channel)
            return
        dc_mode = self._get_dual_carriage_mode()
        if dc_mode not in ['COPY', 'MIRROR']:
            if not self._is_flexible_extruder():
                return

        self.channels[channel].jam_detected = True
        self._last_jam_channel = channel

        try:
            self._exec_gcode(
                "SET_GCODE_VARIABLE MACRO=PAUSE "
                "VARIABLE=aux_feed_clog_check_status VALUE=True")
        except Exception:
            pass
        self.gcode.respond_raw("Channel %s Filament Suspected Clog" % channel)
        self._do_pause_print(channel, pulses)

    def _do_pause_print(self, channel, pulses=0):
        try:
            self.gcode.run_script("PAUSE")
        except Exception as e:
            self.channels[channel].jam_detected = False
            self.logger.error(
                "AuxFeed: Ch%s clog pause failed: %s", channel, e)

    def _trigger_pause_print(self):
        if not self._is_actually_printing():
            return
        try:
            self.gcode.run_script("PAUSE")
        except Exception as e:
            pass

    def _handle_filament_runout(self, channel):
        # The selector is moved asynchronously during a nozzle change.  Its
        # requested channel is updated before the physical nozzle and selector
        # have settled, so current_channel alone is not proof that this channel
        # is feeding the attached nozzle.
        fed_channel = self._get_fed_channel()
        active_flex = self._is_flexible_feed_active()
        if (not active_flex
                or self.runtime.channel_change_in_progress
                or channel != fed_channel):
            self._log_throttled(
                'runout_channel_mismatch',
                "AuxFeed: runout on selected Ch%s ignored; active_flex=%s, "
                "physical nozzle channel is Ch%s (changing=%s)",
                channel, active_flex,
                fed_channel,
                self.runtime.channel_change_in_progress)
            return
        # PAUSE.runout_nozzle is a physical nozzle id, not a selector channel.
        # They are normally identical, but nozzle_to_channel is configurable;
        # storing the channel here would compare the wrong value with the
        # configured continue-printing source and could switch the wrong tool.
        runout_nozzle = self._get_current_nozzle_id()
        if not FIRST_CHANNEL <= runout_nozzle <= CHANNEL_COUNT:
            runout_nozzle = self._get_toolchanger_tool_number()
        if not FIRST_CHANNEL <= runout_nozzle <= CHANNEL_COUNT:
            self._log_throttled(
                'runout_nozzle_unknown',
                "AuxFeed: Ch%s runout ignored; attached nozzle is unknown",
                channel)
            return
        try:
            self._exec_gcode(
                "SET_GCODE_VARIABLE MACRO=PAUSE "
                "VARIABLE=runout_nozzle VALUE=%d" % runout_nozzle)
        except Exception as e:
            self.logger.error(
                "AuxFeed: Ch%s report runout nozzle failed: %s", channel, e)
        try:
            self._exec_gcode(
                "SET_GCODE_VARIABLE MACRO=PAUSE "
                "VARIABLE=aux_feed_runout VALUE=True")
        except Exception as e:
            pass
        try:
            self.gcode.run_script("PAUSE")
        except Exception as e:
            self.logger.error(
                "AuxFeed: Ch%s filament runout pause failed: %s", channel, e)

    def _on_print_paused(self, eventtime):
        self.runtime.jam_detection_state = JAM_STATE_PAUSED
        return eventtime

    def _on_print_resumed(self, eventtime):
        if self._is_print_jam_detection_disabled():
            return eventtime
        cur_ch = self.runtime.current_channel
        self.runtime.jam_detection_state = JAM_STATE_PRINTING

        
        for ch_num, channel_obj in self.channels.items():
         
            if channel_obj.jam_detected:
                channel_obj.jam_detected = False
            if channel_obj.state == LED_ORANGE:
                channel_obj.state = LED_OFF
                self._set_led_color(ch_num, LED_OFF)
            is_detected = self._get_switch_sensor_state(ch_num)
            new_led_state = LED_GREEN if is_detected else LED_OFF
            if channel_obj.state != new_led_state:
                channel_obj.state = new_led_state
                self._set_led_color(ch_num, new_led_state)
        return eventtime

    def _on_idle_timeout_idle(self, eventtime):
        if self.runtime.jam_detection_state != JAM_STATE_IDLE:
            pass
        self.runtime.jam_detection_state = JAM_STATE_IDLE
        self._clear_all_channels_jam_state()
        return eventtime

    

    def _on_idle_timeout_printing(self, eventtime):
        if self._is_print_jam_detection_disabled():
            return eventtime
        for ch_num, ch in self.channels.items():
            if ch.jam_detected:
                ch.jam_detected = False
        self.runtime.jam_detection_state = JAM_STATE_PRINTING
        return eventtime

    def _on_idle_timeout_ready(self, eventtime):
        if self.runtime.jam_detection_state != JAM_STATE_IDLE:
            pass
        self.runtime.jam_detection_state = JAM_STATE_IDLE
        return eventtime

    def _on_extruder_changed(self, eventtime, extruder):
        was_flexible = self.runtime.is_flexible_extruder
        self.runtime.is_flexible_extruder = (extruder == 'flexible_extruder')
        if self.runtime.is_flexible_extruder and not was_flexible and self.runtime.sync_mode:
            try:
                self._exec_gcode(
                    "SYNC_EXTRUDER_MOTION EXTRUDER=%s MOTION_QUEUE=" % FEED_STEPPER_NAME)
            except Exception:
                pass
            self.reactor.register_timer(
                lambda et: self._delayed_sync_resync(et),
                eventtime + 0.1)
        return eventtime

    def _delayed_sync_resync(self, eventtime):
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        if self.runtime.sync_mode and self.runtime.is_flexible_extruder:
            extruder = self.printer.lookup_object('flexible_extruder', None)
            if extruder is not None:
                try:
                    self._exec_gcode(
                        "SYNC_EXTRUDER_MOTION EXTRUDER=%s MOTION_QUEUE=flexible_extruder" %
                        FEED_STEPPER_NAME)
                except Exception as e:
                    pass
        return self.reactor.NEVER

    def _on_prepare_channel(self, eventtime, nozzle_n):
        if nozzle_n < 1 or nozzle_n > CHANNEL_COUNT:
            self.logger.error("AuxFeed: Invalid nozzle %s", nozzle_n)
            return eventtime
        channel = self.nozzle_to_channel[nozzle_n]
        self.runtime.channel_change_in_progress = True
        self._async_select_channel(channel)
        return eventtime

    def _start_monitoring(self, eventtime):
        self._update_all_leds()
        self.monitor_timer = self.reactor.register_timer(
            self._sensor_monitor_callback, self.reactor.monotonic() + MONITOR_INTERVAL)
        return self.reactor.NEVER

    def _sensor_monitor_callback(self, eventtime):
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        if not self.runtime.loading and not self.runtime.unloading:
            for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
                is_detected = self._get_switch_sensor_state(i)
                if is_detected and not self.channels[i].switch_last_state:
                    self._enqueue_prefeed(i)
                self.update_channel_led_state_machine(i)
                self.channels[i].switch_last_state = is_detected
        if self.runtime.loading or self.runtime.prefeeding:
            self._monitor_motion_sensors(eventtime)
        elif self.runtime.sync_mode:
            self._check_all_channels_jam_accumulation(eventtime)
        if self.runtime.waiting_for_selector_homing and self.runtime.selector_homed:
            self.runtime.waiting_for_selector_homing = False
        if (self.runtime.prefeed_queue and not self.runtime.prefeeding
                and self._can_start_prefeed(eventtime)):
            self.runtime.prefeeding = True
            self._process_prefeed_queue()
        return eventtime + MONITOR_INTERVAL

    def _monitor_motion_sensors(self, eventtime):
        if self.runtime.prefeeding:
            pass
        elif self.runtime.loading:
            self._check_load_motion(eventtime)

    def _check_load_motion(self, eventtime):
        pass

    def _selector_position_for_channel(self, channel):
        return (channel - 1) * CHANNEL_SPACING

    def _on_selector_homed(self):
        self.runtime.selector_homed = True
        self.runtime.waiting_for_selector_homing = False
        nozzle_id = self._get_current_nozzle_id()
     
        if self.selector_stepper is not None:
            retract_dist = self.homing_retract_distance
            self.selector_stepper.do_enable(1)
            self.selector_stepper.do_move(-retract_dist, self.selector_velocity, 0.0, sync=True)
            self.selector_stepper.do_set_position(0.0)
        if 1 <= nozzle_id <= CHANNEL_COUNT:
            channel = self.nozzle_to_channel[nozzle_id]
            old_channel = self.runtime.current_channel
         
            self.runtime.current_channel = channel
            if self.selector_stepper is not None:
                pos = self._selector_position_for_channel(channel)
                self.selector_stepper.do_enable(1)
                self.selector_stepper.do_move(pos, self.selector_velocity, 0.0, sync=False)
        else:
            old_channel = self.runtime.current_channel
       
            self.runtime.current_channel = 1
        self._update_all_leds()

    def _async_select_channel(self, channel, callback=None):
        if self.selector_stepper is None:
            self.logger.error("AuxFeed: selector_stepper not initialized")
            return
        self.runtime.current_channel = channel
        self.runtime.channel_change_in_progress = True
        pos = self._selector_position_for_channel(channel)
        distance = abs(pos - self.selector_stepper.commanded_pos)
        if distance < 0.001:
            distance = 0.001
        self._exec_gcode(
            "MANUAL_STEPPER STEPPER=%s ENABLE=1" % SELECTOR_STEPPER_NAME)
        self._exec_gcode(
            "MANUAL_STEPPER STEPPER=%s MOVE=%s SPEED=%s SYNC=0" %
            (SELECTOR_STEPPER_NAME, pos, self.selector_velocity))

        def _on_channel_switch_done(eventtime):
            channel_obj = self.channels[channel]
            channel_obj.sync_checkpoint = 0.0
            channel_obj.load_checkpoint = 0.0
            channel_obj.last_position = 0.0
            if self.feed_mcu_stepper is not None:
                channel_obj.last_mcu_pos = self.feed_mcu_stepper.get_mcu_position()
            sensor_obj = channel_obj.motion_obj
            if sensor_obj and hasattr(sensor_obj, 'reset'):
                sensor_obj.reset()
            self.runtime.channel_change_in_progress = False
            if callback:
                try:
                    callback(eventtime)
                except Exception as e:
                    self.logger.error("AuxFeed: selector callback error: %s", e)
            return self.reactor.NEVER

        move_time = distance / self.selector_velocity
        self._cancel_timer('selector_timer')
        self.selector_timer = self.reactor.register_timer(
            lambda et: _on_channel_switch_done(et),
            self.reactor.monotonic() + move_time + SELECTOR_MOVE_EXTRA_TIME)

    def _can_start_prefeed(self, eventtime=None):
        gvar = self.printer.lookup_object('gcode_macro _global_var', None)
        heating_completed = False
        if gvar is not None:
            heating_completed = getattr(gvar, 'variable_flexible_head_heating_completed', False)
        if heating_completed:
            return False
        selector_enabled = self._is_selector_enabled()
        if selector_enabled and not self.runtime.selector_homed:
            if not self._trigger_selector_homing():
                return False
        if not self.runtime.selector_homed:
            return False
        if self.runtime.loading:
            return False
        if self.runtime.unloading:
            return False
        if self._is_actually_printing():
            return False
        return True

    def _enqueue_prefeed(self, channel):
        if self.runtime.loading or self.runtime.unloading:
            if channel not in self.runtime.prefeed_queue:
                self.runtime.prefeed_queue.append(channel)
                self._set_channel_led(channel, LED_GREEN)
              
            return
        if self.runtime.prefeeding and self.runtime.active_prefeed_channel != channel:
            if channel not in self.runtime.prefeed_queue:
                self.runtime.prefeed_queue.append(channel)
                self._set_channel_led(channel, LED_GREEN)
 
            return
        if channel not in self.runtime.prefeed_queue:
            self.runtime.prefeed_queue.append(channel)
            self._set_channel_led(channel, LED_GREEN)
        can_start = self._can_start_prefeed(self.reactor.monotonic())
        if not self.runtime.prefeeding and can_start:
            self.runtime.prefeeding = True
            self._process_prefeed_queue()

    def _process_prefeed_queue(self):
        if not self.runtime.prefeed_queue:
            self.runtime.prefeeding = False
            self.runtime.active_prefeed_channel = None
            return
        if not self._can_start_prefeed(self.reactor.monotonic()):
            self.runtime.prefeeding = False
            self.runtime.active_prefeed_channel = None
            return
        channel = self.runtime.prefeed_queue.pop(0)
        self.runtime.active_prefeed_channel = channel
        old_channel = self.runtime.current_channel
        self.runtime.current_channel = channel
        if self.channels[channel].state == LED_ORANGE:
            is_detected = self._get_switch_sensor_state(channel)
            if is_detected:
                self._set_channel_led(channel, LED_GREEN)
            else:
                self._set_channel_led(channel, LED_OFF)
        if self.selector_stepper is None:
            self.logger.error("AuxFeed: selector_stepper not ready")
            self.runtime.prefeeding = False
            return
        pos = self._selector_position_for_channel(channel)
        self.selector_stepper.do_enable(1)
        distance = abs(pos - self.selector_stepper.commanded_pos)
        if distance < 0.001:
            distance = 0.001
        move_time = distance / self.selector_velocity
        self.selector_stepper.do_move(pos, self.selector_velocity, 0.0, sync=False)
        self._cancel_timer('action_timer')
        self.action_timer = self.reactor.register_timer(
            lambda et: self._prefeed_start_after_selector(et, channel),
            self.reactor.monotonic() + move_time + SELECTOR_MOVE_EXTRA_TIME)

    def _prefeed_start_after_selector(self, eventtime, channel):
        self._set_sync_mode(False)
        self._boost_feed_current()
        feed_length = self.prefeed_length
        feed_velocity = self.prefeed_velocity
        gcode_move = self.printer.lookup_object('gcode_move')
        gcode_move.reset_last_position()
        self._exec_gcode(
            "FORCE_MOVE STEPPER=%s DISTANCE=%s VELOCITY=%s" %
            (FEED_STEPPER_NAME, feed_length, feed_velocity))
        self.prefeed_estimated_duration = feed_length / feed_velocity
        self._cancel_timer('action_timer')
        self.action_timer = self.reactor.register_timer(
            self._prefeed_done_callback,
            eventtime + self.prefeed_estimated_duration + PREFEED_DONE_EXTRA_TIME)
        return self.reactor.NEVER

    def _prefeed_done_callback(self, eventtime):
        channel = self.runtime.active_prefeed_channel
        if channel is not None:
            if self._get_switch_sensor_state(channel):
                self._set_channel_led(channel, LED_GREEN)
            else:
                self._set_channel_led(channel, LED_OFF)
        self._restore_feed_current()
        if self.runtime.prefeed_queue:
            self._process_prefeed_queue()
        else:
            self._set_sync_mode(True)
            self.runtime.prefeeding = False
            self.runtime.active_prefeed_channel = None
            self._switch_to_current_nozzle_channel()
        return self.reactor.NEVER

    
    def cmd_AUX_FEED_LOAD_FILAMENT(self, gcmd):
        if self.runtime.loading or self.runtime.unloading:
            self._respond_prompt("AuxFeed: Already loading/unloading")
            return
        if self.runtime.prefeeding:
            self._respond_prompt("AuxFeed: Cannot load while prefeeding")
            return
        if self._get_nozzle_filament_present() is None:
            self._respond_prompt("AuxFeed: Nozzle sensor not configured")
            return
        self.runtime.loading = True
        self._boost_feed_current()
        gcode_move = self.printer.lookup_object('gcode_move')
        gcode_move.reset_last_position()
        try:
            self.load_complete_event.clear()
            self.current_load_dist = 0
            self.runtime.load_start_time = self.reactor.monotonic()
            ch = self.runtime.current_channel
            channel = self.channels[ch]
            channel.load_checkpoint = 0.0
            self.gcode.respond_info("AuxFeed: Starting Load...")
            sensor_name = channel.motion_sensor_name
            self._exec_gcode("SET_FILAMENT_MOTION_SENSOR SENSOR=%s SOURCE=STEPPER" % sensor_name)
            self._exec_gcode("RESET_FILAMENT_MOTION_SENSOR SENSOR=%s" % sensor_name)
            channel.last_pulse_count = 0
            self._set_sync_mode(False)
            self._load_loop(self.reactor.monotonic())
        except Exception as e:
            self.logger.exception("AuxFeed: Load error: %s", e)
            self._handle_load_error(str(e))

    def _load_loop(self, eventtime):
        if not self.runtime.loading:
            return self.reactor.NEVER
        start_time = self.runtime.load_start_time
        if (self.load_timeout > 0. and start_time is not None
                and eventtime - start_time > self.load_timeout):
            self._handle_load_error("Load Timeout")
            return self.reactor.NEVER
        nozzle_present = self._get_nozzle_filament_present()
        if nozzle_present is None:
            self._handle_load_error("Nozzle sensor not configured")
            return self.reactor.NEVER
        if nozzle_present:
            self._finish_load()
            return self.reactor.NEVER
        segment_length = LOAD_SEGMENT_LENGTH
        velocity = LOAD_FAST_VELOCITY
        stepper = self.force_move.lookup_stepper(FEED_STEPPER_NAME)
        self.load_segment_start_mcu_pos = stepper.get_mcu_position()
        self.load_segment_end_mm = max(segment_length - 0.5, 0.0)
        self.current_load_dist += segment_length
        self._exec_gcode(
            "FORCE_MOVE STEPPER=%s DISTANCE=%s VELOCITY=%s ACCEL=%s" %
            (FEED_STEPPER_NAME, segment_length, velocity, LOAD_ACCEL))
        self.load_poll_start_time = eventtime
        self.load_estimated_duration = segment_length / velocity
        self._cancel_timer('action_timer')
        self.action_timer = self.reactor.register_timer(self._load_poll_callback)
        self.reactor.update_timer(self.action_timer, eventtime + LOAD_POLL_INTERVAL)
        return self.reactor.NEVER

    def _get_executed_segment_mm(self, eventtime):
      
        try:
            stepper = self.force_move.lookup_stepper(FEED_STEPPER_NAME)
            print_time = stepper.get_mcu().estimated_print_time(eventtime)
            current_mcu_pos = stepper.get_past_mcu_position(print_time)
            moved_steps = abs(current_mcu_pos - self.load_segment_start_mcu_pos)
            return moved_steps * self._get_step_dist()
        except Exception:
            return 0.0

    def _load_poll_callback(self, eventtime):
        try:
            ch = self.runtime.current_channel
            if ch is None:
                return eventtime + 0.2
            start_time = self.runtime.load_start_time
            if (self.load_timeout > 0. and start_time is not None
                    and eventtime - start_time > self.load_timeout):
                self._handle_load_error("Load Timeout")
                return self.reactor.NEVER
            executed_mm = self._get_executed_segment_mm(eventtime)
            elapsed = eventtime - self.load_poll_start_time
            timed_out = (elapsed > self.load_estimated_duration
                         * LOAD_POLL_TIMEOUT_FACTOR + LOAD_POLL_TIMEOUT_EXTRA)
            if executed_mm < self.load_segment_end_mm and not timed_out:
                return eventtime + LOAD_POLL_INTERVAL
            if self._get_nozzle_filament_present():
                self._finish_load()
                return self.reactor.NEVER
            self._load_loop(eventtime)
            return self.reactor.NEVER
        except Exception as e:
            self.logger.error("AuxFeed: Load poll error: %s", e)
        return eventtime + LOAD_POLL_INTERVAL

    def _finish_load(self):
        self.runtime.loading = False
        self._restore_feed_current()
        self._set_sync_mode(True)
        self.gcode.respond_info("AuxFeed: Load Complete")
        self._respond_operation_end(
            "Load", True, dist=self.current_load_dist,
            start_time=self.runtime.load_start_time)
        self._clear_channel_fault_latch(self.runtime.current_channel)
        self._refresh_sensor_and_led()

    def _handle_load_error(self, reason):
        self.runtime.loading = False
        self._restore_feed_current()
        self._set_sync_mode(True)
        self._respond_prompt("AuxFeed Load Failed - %s" % reason)
        self._respond_operation_end(
            "Load", False, reason=reason,
            dist=self.current_load_dist, start_time=self.runtime.load_start_time)
        self._refresh_sensor_and_led()

    def cmd_AUX_FEED_UNLOAD_CHECK(self, gcmd):
        channel = gcmd.get_int('CHANNEL', 0, minval=0, maxval=CHANNEL_COUNT)
        if channel == 0:
            channel = self._get_fed_channel()
        if not FIRST_CHANNEL <= channel <= CHANNEL_COUNT:
            raise gcmd.error(
                "AuxFeed: no valid physical nozzle channel for unload check")
        continue_on_error = gcmd.get_int(
            'CONTINUE_ON_ERROR', 0, minval=0, maxval=1)
        check_length = self.unload_check_length
        sensor_name = self.channels[channel].motion_sensor_name
        self._exec_gcode(
            "SET_FILAMENT_MOTION_SENSOR SENSOR=%s SOURCE=STEPPER" % sensor_name)
        self._exec_gcode(
            "RESET_FILAMENT_MOTION_SENSOR SENSOR=%s" % sensor_name)
        self._exec_gcode("G91")
        remaining = check_length
        while remaining > 0.001:
            segment = min(remaining, 100.)
            self._exec_gcode(
                "G1 E-%s F%s" % (segment,
                                 self.unload_async_velocity * 60.))
            remaining -= segment
        self._exec_gcode("M400")
        self._exec_gcode("G90")
        try:
            self.reactor.pause(self.reactor.monotonic() + 0.3)
        except Exception:
            pass
        eventtime = self.reactor.monotonic()
        pulses = self._get_channel_pulse_count(channel, eventtime)
        if pulses is None:
            self._respond_prompt(
                "AuxFeed Unload Failed - Motion sensor unavailable")
            self._set_channel_led(channel, LED_ORANGE)
            return
        mm_per_pulse = self._get_motion_mm_per_pulse(channel)
        actual_mm = pulses * mm_per_pulse
        required_mm = check_length * self.unload_check_ratio
        if actual_mm < required_mm:
            self.logger.info(
                "AuxFeed: Unload check failed pulses=%d actual=%.1fmm "
                "required=%.1fmm", pulses, actual_mm, required_mm)
            self._respond_prompt(
                "AuxFeed Unload Failed - Filament stuck or clog detected")
            self._set_channel_led(channel, LED_ORANGE)
            return
        self.gcode.respond_info("AuxFeed: Unload check passed")
        self.gcode.run_script_from_command(
            "AUX_FEED_UNLOAD_FILAMENT CHANNEL=%d CONTINUE_ON_ERROR=%d "
            "WASH_POSITIONED=1 SYNC_RETRACT=%s" %
            (channel, continue_on_error, check_length))

    def cmd_AUX_FEED_UNLOAD_FILAMENT(self, gcmd):
        if self.runtime.loading or self.runtime.unloading:
            raise gcmd.error("AuxFeed: Already loading/unloading")
        if self.runtime.prefeeding:
            raise gcmd.error("AuxFeed: Cannot unload while prefeeding")
        continue_on_error = bool(gcmd.get_int(
            'CONTINUE_ON_ERROR', 0, minval=0, maxval=1))
        sync_retract = gcmd.get_float('SYNC_RETRACT', 0., minval=0.)
        wash_positioned = bool(gcmd.get_int(
            'WASH_POSITIONED', 0, minval=0, maxval=1))
        channel = gcmd.get_int('CHANNEL', self.runtime.current_channel)
        if channel < 1 or channel > CHANNEL_COUNT:
            raise gcmd.error("Invalid channel (1-6)")
        if not wash_positioned:
            nozzle_id = self._get_current_nozzle_id()
            if nozzle_id < 1 or nozzle_id > CHANNEL_COUNT:
                nozzle_id = self._get_toolchanger_tool_number()
            if nozzle_id < 1 or nozzle_id > CHANNEL_COUNT:
                raise gcmd.error(
                    "AuxFeed: Cannot unload before identifying the attached "
                    "T1-T6 nozzle")
            self.gcode.run_script_from_command(
                "_MOVE_TO_UNLOAD_WASH_POSITION NOZZLE=%d" % nozzle_id)
        old_channel = self.runtime.current_channel
        if old_channel != channel:
            pass
        self.runtime.current_channel = channel
        self.runtime.unloading = True
        self._boost_feed_current()
        gcode_move = self.printer.lookup_object('gcode_move')
        gcode_move.reset_last_position()
        try:
            self.unload_async_retract_dist = 0.0
            self.runtime.unload_start_time = self.reactor.monotonic()
            self.runtime.unload_failed_reason = None
            self.gcode.respond_info("AuxFeed: Starting Unload - Channel %s..." % channel)
            sensor_name = self.channels[channel].motion_sensor_name
            self._exec_gcode("SET_FILAMENT_MOTION_SENSOR SENSOR=%s SOURCE=STEPPER" % sensor_name)
            self._exec_gcode("RESET_FILAMENT_MOTION_SENSOR SENSOR=%s" % sensor_name)
            self._set_sync_mode(False)
            async_distance = max(
                self.unload_async_length_per_channel[channel] - sync_retract,
                0.)
            timeout = (async_distance / self.unload_async_velocity) * 2 + 10.0
            self._unload_async_start(async_distance)

           
            start_wait = self.reactor.monotonic()
            while self.runtime.unloading:
                now = self.reactor.monotonic()
                if now - start_wait > timeout:
                    self.logger.error("AuxFeed: Unload timeout after %.1fs", timeout)
                    self._handle_unload_error("Timeout")
                    break
                self.reactor.pause(now + 0.1)
            if self.runtime.unload_failed_reason is not None:
                reason = self.runtime.unload_failed_reason
                self.runtime.unload_failed_reason = None
                if continue_on_error:
                    gcmd.respond_info(
                        "AuxFeed Unload Failed: %s; continue-printing "
                        "sequence will proceed" % reason)
                return
        finally:
            self._restore_feed_current()

    def _unload_async_start(self, distance):
        if not self.runtime.unloading:
            return
        self.gcode.respond_info(
            "AuxFeed: Starting async unload (%smm speed %smm/s)..." %
            (distance, self.unload_async_velocity))
        self._unload_issue_move(distance, self._unload_finish_step)

    def _unload_issue_move(self, distance, callback):
        if distance > 0.:
            self._exec_gcode(
                "FORCE_MOVE STEPPER=%s DISTANCE=-%s VELOCITY=%s" %
                (FEED_STEPPER_NAME, distance, self.unload_async_velocity))
            self.unload_async_retract_dist += distance
            duration = distance / self.unload_async_velocity + 0.2
            self._cancel_timer('action_timer')
            self.action_timer = self.reactor.register_timer(
                callback, self.reactor.monotonic() + duration + 0.2)
            return
        callback(self.reactor.monotonic())

    def _unload_finish_step(self, eventtime):
        if not self.runtime.unloading:
            return self.reactor.NEVER
        self._finish_unload()
        return self.reactor.NEVER

    def _get_motion_mm_per_pulse(self, channel):
        ch = self.channels.get(channel)
        if ch is not None and ch.motion_obj is not None:
            try:
                status = ch.motion_obj.get_status(self.reactor.monotonic())
                mm_per_pulse = status.get('mm_per_pulse')
                if mm_per_pulse is not None and float(mm_per_pulse) > 0.:
                    return float(mm_per_pulse)
            except Exception:
                pass
        return self.mm_per_pulse

    def _finish_unload(self):
        total_dist = self.unload_async_retract_dist
        self.runtime.unloading = False
        self.runtime.unload_failed_reason = None
        self._restore_feed_current()
        self._set_sync_mode(True)
        self.gcode.respond_info("AuxFeed: Unload complete (distance=%.1fmm)" % total_dist)
        self._respond_operation_end(
            "Unload", True, dist=total_dist,
            start_time=self.runtime.unload_start_time)
        self._refresh_sensor_and_led()

    def _handle_unload_error(self, reason):
        self.runtime.unloading = False
        self.runtime.unload_failed_reason = reason
        self._restore_feed_current()
        self._set_sync_mode(True)
        self._respond_prompt("AuxFeed Unload Failed - %s" % reason)
        self._refresh_sensor_and_led()
        self._set_channel_led(self.runtime.current_channel, LED_ORANGE)

    def _clear_channel_fault_latch(self, channel):
        ch = self.channels.get(channel)
        if ch is None or ch.state != LED_ORANGE:
            return
        ch.state = LED_OFF
        ch.was_filament_removed = False
        ch.pause_triggered = False
        ch.jam_detected = False

    def _refresh_sensor_and_led(self):
        self.reset_all_leds()
        for ch in self.channels.values():
            ch.pause_triggered = False

   
    def _respond_operation_end(self, op_name, success, reason=None, dist=None, start_time=None):
        status = "SUCCESS" if success else "FAILED"
        msg = "AuxFeed: %s End (%s)" % (op_name, status)
        if dist is not None:
            msg += " dist=%.1fmm" % dist
        if start_time is not None:
            elapsed = max(0.0, self.reactor.monotonic() - start_time)
            msg += " time=%.1fs" % elapsed
        if reason:
            msg += " reason=%s" % reason
        self.gcode.respond_info(msg)

  
    def cmd_AUX_FEED_SYNC_MODE(self, gcmd):
        mode = gcmd.get('MODE', 'SYNC').upper()
        self._set_sync_mode(mode == 'SYNC')

    def cmd_SELECT_CHANNEL(self, gcmd):
        nozzle = gcmd.get_int('NOZZLE', None)
        channel = gcmd.get_int('CHANNEL', None)
        async_mode = gcmd.get_int('ASYNC', 0, minval=0, maxval=1)
        if nozzle is not None:
            if nozzle < 1 or nozzle > CHANNEL_COUNT:
                raise gcmd.error("Invalid nozzle (1-6)")
            channel = self.nozzle_to_channel[nozzle]
            async_mode = 1
        elif channel is None:
            channel = 1
        if channel < 1 or channel > CHANNEL_COUNT:
            raise gcmd.error("Invalid channel (1-6)")
        if self.selector_stepper is None:
            self.logger.error("AuxFeed: selector_stepper not ready, cannot select channel")
            return
        self._async_select_channel(channel)

    def cmd_AUX_FEED_RESET_STATE(self, gcmd):
        self._reset_state()

    def cmd_AUX_FEED_RESET_LED(self, gcmd):
        force = bool(gcmd.get_int('FORCE', 0))
        self._reset_leds(force=force)

    def cmd_AUX_FEED_RESET_ALL(self, gcmd):
        self._reset_all()

    def cmd_AUX_FEED_SELECTOR_HOMED(self, gcmd):
        self._on_selector_homed()

    def cmd_AUX_FEED_RESET_JAM_DETECTION(self, gcmd):
        if self._is_print_jam_detection_disabled():
            self.gcode.respond_info("AuxFeed: Jam detection is disabled, skip reset")
            return
        ch = self.runtime.current_channel
        self._reset_channel_jam_detection(ch)

    def cmd_AUX_FEED_RESET_ALL_JAM(self, gcmd):
        if self._is_print_jam_detection_disabled():
            self.gcode.respond_info("AuxFeed: Jam detection is disabled, skip reset")
            return
        self._clear_all_channels_jam_state()
        self.gcode.respond_info("AuxFeed: All channels jam detection reset")

    def cmd_AUX_FEED_CALIBRATE_CLOG_DETECTION(self, gcmd):
      
        channel = gcmd.get_int('CHANNEL', 0, minval=0, maxval=CHANNEL_COUNT)
        target_channels = self.channels.values() if channel == 0 else [self.channels[channel]]
        if self.feed_mcu_stepper is None:
            raise gcmd.error("AuxFeed: feed_mcu_stepper not ready, cannot calibrate")
        try:
            mcu_pos = self.feed_mcu_stepper.get_mcu_position()
            current_pos = self._get_feed_position() or 0.0
        except Exception as e:
            raise gcmd.error("AuxFeed: failed to get feed position: %s" % e)
        failed_channels = []
        for ch in target_channels:
            if not self._reset_motion_sensor_counters(ch.channel):
                ch.calibrated = False
                failed_channels.append(ch.channel)
                continue
            ch.accumulated_mm = 0.0
            ch.last_mcu_pos = mcu_pos
            ch.calibrated = True
            ch.jam_detected = False
            ch.double_check_mode = False
            ch.confirm_mode = False
        if failed_channels:
            self.gcode.respond_info(
                "AuxFeed: clog detection disabled for Ch%s because the "
                "motion sensor counter could not be reset" %
                ',Ch'.join(str(ch) for ch in failed_channels))
        if channel == 0 and not failed_channels:
            self.gcode.respond_info("AuxFeed: All channels calibrated for clog detection")
        elif channel == 0:
            self.gcode.respond_info(
                "AuxFeed: available channels calibrated for clog detection")
        elif not failed_channels:
            self.gcode.respond_info(
                "AuxFeed: Channel %s calibrated for clog detection" % channel)

    def cmd_AUX_FEED_SET_JAM_DETECTION(self, gcmd):
        enable = gcmd.get_int('ENABLE', 1, minval=0, maxval=1)
        self.runtime.jam_detection_disabled = not bool(enable)
        if self.runtime.jam_detection_disabled:
            pass
        else:

            ch = self.runtime.current_channel
            self._reset_channel_jam_detection(ch)

    def cmd_AUX_FEED_CLEAR_END_PRINT(self, gcmd):
        self._clear_end_print()

    def cmd_AUX_FEED_RESET_MOTION_PULSE(self, gcmd):
        """Reset filament motion sensor pulse count for a channel."""
        channel = gcmd.get_int('CHANNEL', 0, minval=0, maxval=CHANNEL_COUNT)
        if channel == 0:
            channel = self._get_fed_channel()
        if not FIRST_CHANNEL <= channel <= CHANNEL_COUNT:
            raise gcmd.error(
                "AuxFeed: no valid physical nozzle channel for pulse reset")
        if not self._reset_motion_sensor_counters(channel):
            # PAUSE has already run by the time this command is used for a
            # clog retry.  Clear the pending clog state and save heaters so a
            # later manual RESUME does not re-enter the failed retry path.
            self.gcode.run_script_from_command(
                "SET_GCODE_VARIABLE MACRO=PAUSE "
                "VARIABLE=aux_feed_clog_check_status VALUE=False\n"
                "SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=clog_pulses VALUE=-1\n"
                "NOZZLE_HEATER_SAVE")
            raise gcmd.error(
                "AuxFeed: Channel %s motion sensor reset failed" % channel)

    def cmd_AUX_FEED_CLOG_ALERT(self, gcmd):
        """Report filament clog error and set channel LED to orange."""
        channel = gcmd.get_int('CHANNEL', 0, minval=0, maxval=CHANNEL_COUNT)
        if channel == 0:
            channel = self._get_fed_channel()
        if not FIRST_CHANNEL <= channel <= CHANNEL_COUNT:
            raise gcmd.error(
                "AuxFeed: no valid physical nozzle channel for clog alert")
        self._respond_prompt("Channel %s Filament Clog" % channel)
        self._set_channel_led_urgent(channel, LED_ORANGE)

    def cmd_AUX_FEED_CLOG_CHECK(self, gcmd):
        channel = gcmd.get_int('CHANNEL', 0, minval=0, maxval=CHANNEL_COUNT)
        if channel == 0:
            channel = self._get_fed_channel()
        if not FIRST_CHANNEL <= channel <= CHANNEL_COUNT:
            raise gcmd.error(
                "AuxFeed: no valid physical nozzle channel for clog check")
        settle = gcmd.get_float('SETTLE', 0.3, minval=0.)
        retries = gcmd.get_int('RETRIES', 4, minval=0, maxval=20)
        retry_interval = gcmd.get_float('RETRY_INTERVAL', 0.2, minval=0.)
        eventtime = self.reactor.monotonic()
        pulses = self._get_channel_pulse_count(channel, eventtime)
        if pulses is None:
            self.gcode.run_script_from_command(
                "SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=clog_pulses VALUE=-1")
            self.gcode.respond_info(
                "AuxFeed: Ch%s clog check unavailable (motion sensor error)" % channel)
            return
        if pulses < 1:
            try:
                self.reactor.pause(eventtime + settle)
            except Exception:
                pass
            eventtime = self.reactor.monotonic()
            pulses = self._get_channel_pulse_count(channel, eventtime)
            if pulses is None:
                self.gcode.run_script_from_command(
                    "SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=clog_pulses VALUE=-1")
                self.gcode.respond_info(
                    "AuxFeed: Ch%s clog check unavailable (motion sensor error)" % channel)
                return
        attempt = 0
        while pulses < 1 and attempt < retries:
            try:
                self.reactor.pause(self.reactor.monotonic() + retry_interval)
            except Exception:
                break
            eventtime = self.reactor.monotonic()
            pulses = self._get_channel_pulse_count(channel, eventtime)
            if pulses is None:
                self.gcode.run_script_from_command(
                    "SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=clog_pulses VALUE=-1")
                self.gcode.respond_info(
                    "AuxFeed: Ch%s clog check unavailable (motion sensor error)" % channel)
                return
            attempt += 1
        self.gcode.run_script_from_command(
            "SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=clog_pulses VALUE=%d"
            % pulses)
        self.gcode.respond_info(
            "AuxFeed: Ch%s clog check pulses=%d" % (channel, pulses))

    def _get_fed_channel(self):
        """Return the channel required by the attached physical nozzle."""
        nozzle_id = self._get_current_nozzle_id()
        if not FIRST_CHANNEL <= nozzle_id <= CHANNEL_COUNT:
            nozzle_id = self._get_toolchanger_tool_number()
        if not FIRST_CHANNEL <= nozzle_id <= CHANNEL_COUNT:
            return -1
        return self.nozzle_to_channel.get(nozzle_id, -1)

    def _is_flexible_feed_active(self):
        """Return whether the attached flexible nozzle is actually printing."""
        if self._get_dual_carriage_mode() in ['COPY', 'MIRROR']:
            return True
        return self._is_flexible_extruder()

    def _reset_motion_sensor_counters(self, channel):
        """Reset one encoder counter and report whether it really succeeded."""
        if channel not in self.channels:
            self._log_throttled(
                'motion_sensor_invalid_channel_%s' % channel,
                "AuxFeed: invalid motion sensor channel Ch%s", channel)
            return False
        ch = self.channels[channel]
        if ch.motion_obj is None or not ch.motion_sensor_name:
            self._log_throttled(
                'motion_sensor_missing_%s' % channel,
                "AuxFeed: Ch%s motion sensor is unavailable", channel)
            return False
        try:
            self.gcode.run_script_from_command(
                "RESET_FILAMENT_MOTION_SENSOR SENSOR=%s" %
                ch.motion_sensor_name)
        except Exception as e:
            self._log_throttled(
                'motion_sensor_reset_%s' % channel,
                "AuxFeed: Ch%s motion sensor reset failed: %s", channel, e)
            return False
        return True

    def _get_channel_pulse_count(self, channel, eventtime):
        """Read pulse_count_since_reset for a channel's motion sensor."""
        ch = self.channels[channel]
        if ch.motion_obj is None:
            self._log_throttled(
                'motion_sensor_missing_%s' % channel,
                "AuxFeed: Ch%s motion sensor is unavailable", channel)
            return None
        try:
            status = ch.motion_obj.get_status(eventtime)
            return int(status.get('pulse_count_since_reset', 0))
        except Exception as e:
            self._log_throttled(
                'motion_sensor_read_%s' % channel,
                "AuxFeed: Ch%s motion sensor read failed: %s", channel, e)
            return None

    def get_status(self, eventtime):
        """Expose auxiliary feed status to Klipper macros/templates."""
        return {
            'current_channel': self.runtime.current_channel,
            'clog_pulse_threshold': self.clog_pulse_threshold,
            'sync_mode': self.runtime.sync_mode,
            'selector_homed': self.runtime.selector_homed,
            'loading': self.runtime.loading,
            'unloading': self.runtime.unloading,
            'prefeeding': self.runtime.prefeeding,
            'active_prefeed_channel': self.runtime.active_prefeed_channel or 0,
            'is_printing': self._is_actually_printing(),
            'is_flexible_extruder': self.runtime.is_flexible_extruder,
            'channel_states': [
                self.channels[i].state for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1)
            ],
            'switch_states': [
                bool(self.channels[i].switch_last_state) for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1)
            ],
            'nozzle_to_channel': self.nozzle_to_channel,
            'overflow_counts': [
                self.channels[i].overflow_count
                for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1)
            ],
            'channel_pulses': [
                self._get_channel_pulse_count(i, eventtime)
                for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1)
            ],
        }

    def _get_system_state(self):
        if self.runtime.loading:
            return SYSTEM_LOADING
        elif self.runtime.unloading:
            return SYSTEM_UNLOADING
        elif self.runtime.prefeeding:
            return SYSTEM_PREFEEDING
        elif self._is_actually_printing():
            return SYSTEM_PRINTING
        else:
            return SYSTEM_IDLE

    def _send_led_event(self):
        self.printer.send_event("aux_feed:update_led")

    def _set_channel_led_by_macro(self, channel, led_state):
        old_state = self.channels[channel].state
        if old_state != led_state:
            self.channels[channel].state = led_state
        if led_state == LED_GREEN_BLINK:
            self._ensure_blink(channel)
            return
        self._stop_blink(channel)
        self._set_led_color(channel, led_state)

    def _set_led_color(self, channel, led_state):
        if self._led_helper is None:
            return
        color = LED_COLOR_MAP.get(led_state, (0.0, 0.0, 0.0, 0.0))
        neo_index = 7 - channel
        try:
            self._led_helper._set_color(neo_index, color)
            self._led_helper._check_transmit()
        except Exception as e:
            pass
           

    def _ensure_blink(self, channel):
        if channel in self._blink_timers:
            return
        self._blink_phase[channel] = False
        neo_index = 7 - channel
        on_color = (0.0, 0.01, 0.0, 0.0)
        off_color = (0.0, 0.0, 0.0, 0.0)

        def _blink_cb(eventtime):
            if self.channels[channel].state != LED_GREEN_BLINK:
                self._blink_timers.pop(channel, None)
                return self.reactor.NEVER
            self._blink_phase[channel] = not self._blink_phase[channel]
            if self._led_helper is not None:
                try:
                    color = on_color if self._blink_phase[channel] else off_color
                    self._led_helper._set_color(neo_index, color)
                    self._led_helper._check_transmit()
                except Exception:
                    pass
            return eventtime + BLINK_INTERVAL

        self._blink_timers[channel] = self.reactor.register_timer(
            _blink_cb, self.reactor.monotonic() + BLINK_INTERVAL)

    def _stop_blink(self, channel):
        timer = self._blink_timers.pop(channel, None)
        if timer is not None:
            try:
                self.reactor.unregister_timer(timer)
            except Exception:
                pass
        self._blink_phase.pop(channel, None)

    def _set_channel_led(self, channel, led_state):
        self._set_channel_led_by_macro(channel, led_state)
        self._send_led_event()

    def _set_channel_led_urgent(self, channel, led_state):
        def _delayed_set_led(eventtime):
            self._set_channel_led_by_macro(channel, led_state)
            self._send_led_event()
            return self.reactor.NEVER
        self._cancel_timer('delayed_led_timer')
        self.delayed_led_timer = self.reactor.register_timer(
            _delayed_set_led, self.reactor.monotonic() + LED_URGENT_DELAY)

    def _should_blink_green(self, channel):
        if not self._is_actually_printing():
            return False
        if channel != self.runtime.current_channel:
            return False
        dc_mode = self._get_dual_carriage_mode()
        if dc_mode in ['COPY', 'MIRROR']:
            return True
        return self._is_flexible_extruder()

    def _update_led_idle(self, channel):
        is_detected = self._get_switch_sensor_state(channel)
        ch = self.channels[channel]
        if ch.state == LED_ORANGE:
            return
        if is_detected:
            self._set_channel_led(channel, LED_GREEN)
        else:
            self._set_channel_led(channel, LED_OFF)

    def _update_led_printing(self, channel):
        is_detected = self._get_switch_sensor_state(channel)
        ch = self.channels[channel]
        if ch.state == LED_ORANGE:
            return
        if channel != self.runtime.current_channel:
            if not is_detected:
                self._set_channel_led(channel, LED_OFF)
            else:
                self._set_channel_led(channel, LED_GREEN)
            return
        fed_channel = self._get_fed_channel()
        active_flex = self._is_flexible_feed_active()
        if (not active_flex
                or self.runtime.channel_change_in_progress
                or channel != fed_channel):
            # Keep the LED truthful, but do not turn a transient selector /
            # physical-nozzle mismatch into a runout pause or continuation.
            self._set_channel_led(
                channel, LED_GREEN if is_detected else LED_OFF)
            self._log_throttled(
                'runout_monitor_channel_mismatch',
                "AuxFeed: skip runout monitor for selected Ch%s; "
                "active_flex=%s, physical nozzle channel is Ch%s "
                "(changing=%s)",
                channel, active_flex, fed_channel,
                self.runtime.channel_change_in_progress)
            return
        if is_detected:
            if self._should_blink_green(channel):
                self._set_channel_led(channel, LED_GREEN_BLINK)
            else:
                self._set_channel_led(channel, LED_GREEN)
            ch.pause_triggered = False
        else:
            if ch.switch_last_state and not is_detected:
                self._set_channel_led_urgent(channel, LED_ORANGE)
                if not ch.pause_triggered:
                    self._respond_prompt("Channel %s Filament Broken" % channel)
                    ch.pause_triggered = True
                    self._handle_filament_runout(channel)
            else:
                self._set_channel_led(channel, LED_OFF)
                ch.pause_triggered = False

    def _update_led_loading(self, channel):
        if channel != self.runtime.current_channel:
            return
        is_detected = self._get_switch_sensor_state(channel)
        ch = self.channels[channel]
        if ch.state == LED_ORANGE:
            return
        if is_detected:
            self._set_channel_led(channel, LED_GREEN)
        else:
            self._set_channel_led(channel, LED_OFF)

    def _update_led_unloading(self, channel):
        if channel != self.runtime.current_channel:
            return
        is_detected = self._get_switch_sensor_state(channel)
        ch = self.channels[channel]
        if ch.state == LED_ORANGE:
            return
        if not is_detected:
            self._set_channel_led(channel, LED_OFF)

    def _update_led_prefeeding(self, channel):
        if channel != self.runtime.active_prefeed_channel:
            return
        ch = self.channels[channel]
        if ch.state == LED_ORANGE:
            return
        is_detected = self._get_switch_sensor_state(channel)
        if is_detected:
            self._set_channel_led(channel, LED_GREEN)

    def update_channel_led_state_machine(self, channel):
        if channel < 1 or channel > CHANNEL_COUNT:
            return
        if self.runtime.is_homing:
            return
        system_state = self._get_system_state()
        if system_state == SYSTEM_IDLE:
            self._update_led_idle(channel)
        elif system_state == SYSTEM_PRINTING:
            self._update_led_printing(channel)
        elif system_state == SYSTEM_LOADING:
            self._update_led_loading(channel)
        elif system_state == SYSTEM_UNLOADING:
            self._update_led_unloading(channel)
        elif system_state == SYSTEM_PREFEEDING:
            self._update_led_prefeeding(channel)

    def _update_channel_led(self, channel):
        self.update_channel_led_state_machine(channel)

    def _update_all_leds(self, force=False):
        for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
            is_detected = self._get_switch_sensor_state(i)
            ch = self.channels[i]
            if force or ch.state != LED_ORANGE:
                new_state = LED_GREEN if is_detected else LED_OFF
                if ch.state != new_state:
                    self._set_channel_led_by_macro(i, new_state)
                    ch.state = new_state
            ch.switch_last_state = is_detected
        self._send_led_event()

    def _init_led_on_startup(self, eventtime):
        for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
            is_detected = self._get_switch_sensor_state(i)
            led_state = LED_GREEN if is_detected else LED_OFF
            self.channels[i].state = led_state
            self._set_led_color(i, led_state)
        return self.reactor.NEVER

    def reset_all_leds(self):
        for i in range(FIRST_CHANNEL, CHANNEL_COUNT + 1):
            is_detected = self._get_switch_sensor_state(i)
            ch = self.channels[i]
            if ch.state != LED_ORANGE:
                if is_detected:
                    self._set_channel_led_by_macro(i, LED_GREEN)
                else:
                    self._set_channel_led_by_macro(i, LED_OFF)
            ch.switch_last_state = is_detected
        self._send_led_event()


def load_config(config):
    return AuxiliaryFeed(config)
