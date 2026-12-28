# Printer cooling fan
#
# Copyright (C) 2026  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import pulse_counter, output_pin

class Fan:
    def __init__(self, config, default_shutdown_speed=0.):
        self.printer = config.get_printer()
        self.last_fan_value = self.last_req_value = 0.
        self.name = config.get_name().split()[-1]
        self.heater_names = []
        self.max_power = config.getfloat('max_power', 1., above=0., maxval=1.)
        self.kick_start_time = config.getfloat('kick_start_time', 0.1,
                                               minval=0.)
        self.off_below = config.getfloat('off_below', default=0.,
                                         minval=0., maxval=1.)
        cycle_time = config.getfloat('cycle_time', 0.010, above=0.)
        hardware_pwm = config.getboolean('hardware_pwm', False)
        shutdown_speed = config.getfloat(
            'shutdown_speed', default_shutdown_speed, minval=0., maxval=1.)
        self.shutdown_speed = shutdown_speed
        # Setup pwm object
        ppins = self.printer.lookup_object('pins')
        self.mcu_fan = ppins.setup_pin('pwm', config.get('pin'))
        self.mcu_fan.setup_max_duration(0.)
        self.mcu_fan.setup_cycle_time(cycle_time, hardware_pwm)
        shutdown_power = max(0., min(self.max_power, shutdown_speed))
        self.mcu_fan.setup_start_value(0., shutdown_power)
        self.enable_pin = None
        enable_pin = config.get('enable_pin', None)
        if enable_pin is not None:
            self.enable_pin = ppins.setup_pin('digital_out', enable_pin)
            self.enable_pin.setup_max_duration(0.)

        # Create gcode request queue
        self.gcrq = output_pin.GCodeRequestQueue(config, self.mcu_fan.get_mcu(),
                                                 self._apply_speed)

        # Setup tachometer
        self.tachometer = FanTachometer(config)

        # Register callbacks
        self.printer.register_event_handler("gcode:request_restart",
                                            self._handle_request_restart)
        if shutdown_power > 0.:
            self.printer.register_event_handler("klippy:ready",
                                                self._handle_ready)
        self.rpm_error_triggered = False
        self.rpm_monitor_timer = None
        self.fan_start_time = 0.
        self._prev_check_fan_value = 0.
        self.rpm_monitor_enabled = config.getboolean('rpm_monitor', False)
        if self.rpm_monitor_enabled and self.tachometer.has_tachometer():
            self.printer.register_event_handler("klippy:ready",
                                                self._start_rpm_monitoring)

    def _start_rpm_monitoring(self):
        reactor = self.printer.get_reactor()
        self.rpm_monitor_timer = reactor.register_timer(
            self._check_rpm, reactor.monotonic() + 1.0)
    def _handle_ready(self):
        # If the MCU came up in shutdown_speed/default PWM state, force
        # one explicit 0% update so Klipper ownership matches the hardware.
        reactor = self.printer.get_reactor()
        mcu = self.mcu_fan.get_mcu()
        print_time = mcu.estimated_print_time(
            reactor.monotonic() + mcu.min_schedule_time())
        if self.enable_pin is not None:
            self.enable_pin.set_digital(print_time, 0)
        self.mcu_fan.set_pwm(print_time, 0.)
        self.last_fan_value = self.last_req_value = 0.

    def _is_printing(self):
        # Use the real print_stats state. idle_timeout stays "Printing" until
        # CANCEL_PRINT_BASE actually runs (end of the CANCEL_PRINT macro), so a
        # turned-off fan during a cancel would otherwise look like a printing-
        # time failure. print_stats.state flips to "cancelling"/"idle" as soon
        # as the cancel begins.
        try:
            print_stats = self.printer.lookup_object('print_stats', None)
            if print_stats is not None:
                state = print_stats.get_status(
                    self.printer.get_reactor().monotonic()).get('state', '')
                return state == 'printing'
        except Exception:
            pass
        # Fallback to idle_timeout only if print_stats is unavailable.
        try:
            idle_timeout = self.printer.lookup_object('idle_timeout', None)
            if idle_timeout is not None:
                status = idle_timeout.get_status(
                    self.printer.get_reactor().monotonic())
                if status.get('state') == 'Printing':
                    return status.get('printing_time', 0) > 0
        except Exception:
            pass
        return False

    def _check_rpm(self, eventtime):
        if self.printer.is_shutdown():
            return eventtime + 1.0
        try:
            tachometer_status = self.tachometer.get_status(eventtime)
            fan_rpm = tachometer_status.get('rpm')
            fan_speed = self.last_fan_value
            if self._prev_check_fan_value == 0. and fan_speed > 0.:
                self._prev_check_fan_value = fan_speed
                self.fan_start_time = eventtime
                self.rpm_error_triggered = False
                return eventtime + 1.0
            self._prev_check_fan_value = fan_speed
            if self.fan_start_time > 0 and (eventtime - self.fan_start_time) <= 20.0:
                return eventtime + 1.0
            if fan_speed >= 0.2 and fan_rpm is not None and fan_rpm == 0:
                if not self.rpm_error_triggered:
                    self.rpm_error_triggered = True
                    gcode = self.printer.lookup_object('gcode', None)
                    if gcode:
                        if self._is_printing():
                            msg = ("Fan %s RPM=0 during printing, "
                                   "shutting down!" % (self.name,))
                            gcode.respond_raw("!! " + msg)
                            try:
                                gcode.run_script("PAUSE")
                            except Exception:
                                pass
                        else:
                            gcode.respond_raw(
                                "!! Error: Fan %s RPM=0 but fan is running"
                                % (self.name,))
                            try:
                                pheaters = self.printer.lookup_object('heaters')
                                for hname in self.heater_names:
                                    pheaters.lookup_heater(hname).set_temp(0.)
                            except Exception:
                                pass
            elif fan_rpm is not None and fan_rpm > 0:
                if self.rpm_error_triggered:
                    self.rpm_error_triggered = False
        except Exception:
            pass
        return eventtime + 1.0
    def get_mcu(self):
        return self.mcu_fan.get_mcu()
    def _apply_speed(self, print_time, value):
        if value < self.off_below:
            value = 0.
        value = max(0., min(self.max_power, value * self.max_power))
        if value == self.last_fan_value:
            return "discard", 0.
        if self.enable_pin:
            if value > 0 and self.last_fan_value == 0:
                self.enable_pin.set_digital(print_time, 1)
            elif value == 0 and self.last_fan_value > 0:
                self.enable_pin.set_digital(print_time, 0)
        if (value and self.kick_start_time
            and (not self.last_fan_value or value - self.last_fan_value > .5)):
            self.last_req_value = value
            self.last_fan_value = self.max_power
            self.mcu_fan.set_pwm(print_time, self.max_power)
            if self.rpm_monitor_enabled:
                self.fan_start_time = print_time
                self.rpm_error_triggered = False
            return "delay", self.kick_start_time
        prev_fan_value = self.last_fan_value
        self.last_fan_value = self.last_req_value = value
        self.mcu_fan.set_pwm(print_time, value)
        if self.rpm_monitor_enabled and value > 0 and prev_fan_value == 0.:
            self.fan_start_time = print_time
            self.rpm_error_triggered = False
    def set_speed(self, value, print_time=None):
        self.gcrq.send_async_request(value, print_time)
    def set_speed_from_command(self, value):
        self.gcrq.queue_gcode_request(value)
    def _handle_request_restart(self, print_time):
        self.set_speed(0., print_time)

    def get_status(self, eventtime):
        tachometer_status = self.tachometer.get_status(eventtime)
        return {
            'speed': self.last_fan_value,
            'rpm': tachometer_status['rpm'],
        }

class FanTachometer:
    def __init__(self, config):
        printer = config.get_printer()
        self._freq_counter = None
        self._has_tachometer = False
        pin = config.get('tachometer_pin', None)
        if pin is not None:
            self._has_tachometer = True
            self.ppr = config.getint('tachometer_ppr', 2, minval=1)
            poll_time = config.getfloat('tachometer_poll_interval',
                                        0.0015, above=0.)
            sample_time = 1.
            self._freq_counter = pulse_counter.FrequencyCounter(
                printer, pin, sample_time, poll_time)

    def has_tachometer(self):
        return self._has_tachometer
    def get_status(self, eventtime):
        if self._freq_counter is not None:
            rpm = self._freq_counter.get_frequency() * 30. / self.ppr
        else:
            rpm = None
        return {'rpm': rpm}

class PrinterFan:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.fan = Fan(config)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command("M106", self.cmd_M106)
        gcode.register_command("M107", self.cmd_M107)
    def get_status(self, eventtime):
        return self.fan.get_status(eventtime)
    def cmd_M106(self, gcmd):
        # Set fan speed
        value = gcmd.get_float('S', 255., minval=0.) / 255.
        self.fan.set_speed_from_command(value)
    def cmd_M107(self, gcmd):
        # Turn fan off
        self.fan.set_speed_from_command(0.)

def load_config(config):
    return PrinterFan(config)
