# Tracking of PWM controlled heaters and their temperature control
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, logging, threading


######################################################################
# Heater
######################################################################

KELVIN_TO_CELSIUS = -273.15
MAX_HEAT_TIME = 3.0
AMBIENT_TEMP = 25.
PID_PARAM_BASE = 255.
MAX_MAINTHREAD_TIME = 5.0
QUELL_STALE_TIME = 7.0

class Heater:
    def __init__(self, config, sensor, power_manager=None):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.short_name = short_name = self.name.split()[-1]
        self.power_manager = power_manager
        self.force_pwm_flag = False
        # Setup sensor
        self.sensor = sensor
        self.min_temp = config.getfloat('min_temp', minval=KELVIN_TO_CELSIUS)
        self.max_temp = config.getfloat('max_temp', above=self.min_temp)
        # Store original values
        self.orig_min_temp = self.min_temp
        self.orig_max_temp = self.max_temp
        
        # Initialize with WIDE limits to prevent startup errors
        # The correct limits will be applied later in _check_disabled_status
        # if the heater is actually enabled
        self.sensor.setup_minmax(KELVIN_TO_CELSIUS, 99999.0)
        
        self.is_disabled_mode = False
        self.sv = None
        self.next_check_time = 0.
        self.nozzle_idx = -1
        if self.short_name == 'extruder':
            self.nozzle_idx = 0
        elif self.short_name.startswith('Nozzle_'):
            try:
                parts = self.short_name.split('_')
                if len(parts) == 2 and parts[1].isdigit():
                    self.nozzle_idx = int(parts[1])
            except ValueError:
                pass
        self.sensor.setup_callback(self.temperature_callback)
        self.pwm_delay = self.sensor.get_report_time_delta()
        # Register connect event handler
        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        # Setup temperature checks
        self.min_extrude_temp = config.getfloat(
            'min_extrude_temp', 170.,
            minval=self.min_temp, maxval=self.max_temp)
        is_fileoutput = (self.printer.get_start_args().get('debugoutput')
                         is not None)
        self.can_extrude = self.min_extrude_temp <= 0. or is_fileoutput
        self.max_power = config.getfloat('max_power', 1., above=0., maxval=1.)
        self.smooth_time = config.getfloat('smooth_time', 1., above=0.)
        self.inv_smooth_time = 1. / self.smooth_time
        self.verify_mainthread_time = -999.
        self.lock = threading.Lock()
        self.last_temp = self.smoothed_temp = self.target_temp = 0.
        self.last_temp_time = 0.
        # pwm caching
        self.next_pwm_time = 0.
        self.last_pwm_value = 0.
        # Setup control algorithm sub-class
        algos = {'watermark': ControlBangBang, 'pid': ControlPID}
        algo = config.getchoice('control', algos)
        self.control = algo(self, config)
        # Setup output heater pin
        heater_pin = config.get('heater_pin')
        ppins = self.printer.lookup_object('pins')
        self.mcu_pwm = ppins.setup_pin('pwm', heater_pin)
        pwm_cycle_time = config.getfloat('pwm_cycle_time', 0.100, above=0.,
                                         maxval=self.pwm_delay)
        self.mcu_pwm.setup_cycle_time(pwm_cycle_time)
        self.mcu_pwm.setup_max_duration(MAX_HEAT_TIME)
        # Load additional modules
        self.printer.load_object(config, "verify_heater %s" % (short_name,))
        self.printer.load_object(config, "pid_calibrate")
        gcode = self.printer.lookup_object("gcode")
        gcode.register_mux_command("SET_HEATER_TEMPERATURE", "HEATER",
                                   short_name, self.cmd_SET_HEATER_TEMPERATURE,
                                   desc=self.cmd_SET_HEATER_TEMPERATURE_help)
        gcode.register_mux_command(
            "SET_HEATER_MAX_POWER", "HEATER", short_name,
            self.cmd_SET_HEATER_MAX_POWER,
            desc=self.cmd_SET_HEATER_MAX_POWER_help
        )
        self.printer.register_event_handler("klippy:shutdown",
                                            self._handle_shutdown)
    def force_update_pwm(self):
        self.force_pwm_flag = True
    def set_pwm(self, read_time, value):
        if self.target_temp <= 0. or read_time > self.verify_mainthread_time:
            value = 0.
        if not self.force_pwm_flag:
            if ((read_time < self.next_pwm_time or not self.last_pwm_value)
                and abs(value - self.last_pwm_value) < 0.05):
                # No significant change in value - can suppress update
                return
        else:
            self.force_pwm_flag = False
        pwm_time = read_time + self.pwm_delay
        self.next_pwm_time = (pwm_time + MAX_HEAT_TIME
                              - (3. * self.pwm_delay + 0.001))
        if self.power_manager is not None:
            value = self.power_manager.check_power(self.short_name, value)
        self.last_pwm_value = value
        self.mcu_pwm.set_pwm(pwm_time, value)
        #logging.debug("%s: pwm=%.3f@%.3f (from %.3f@%.3f [%.3f])",
        #              self.name, value, pwm_time,
        #              self.last_temp, self.last_temp_time, self.target_temp)
    def temperature_callback(self, read_time, temp):
        self._check_disabled_status(read_time)
        if self.is_disabled_mode:
            temp = 0.0
            if self.target_temp != 0.0:
                self.target_temp = 0.0
        with self.lock:
            time_diff = read_time - self.last_temp_time
            self.last_temp = temp
            self.last_temp_time = read_time
            self.control.temperature_update(read_time, temp, self.target_temp)
            temp_diff = temp - self.smoothed_temp
            adj_time = min(time_diff * self.inv_smooth_time, 1.)
            self.smoothed_temp += temp_diff * adj_time
            self.can_extrude = (self.smoothed_temp >= self.min_extrude_temp)
        #logging.debug("temp: %.3f %f = %f", read_time, temp)
    def _handle_connect(self):
        self.sv = self.printer.lookup_object('save_variables', None)
        # Immediately check status upon connection to prevent start-up errors
        # if the heater is already disconnected and disabled
        reactor = self.printer.get_reactor()
        self._check_disabled_status(reactor.monotonic())

    def _check_disabled_status(self, eventtime):
        # Check if the heater should be disabled based on active_nozzles
        if self.sv and self.nozzle_idx != -1:
            try:
                variables = self.sv.get_status(None).get('variables', {})
                active_nozzles = variables.get('active_nozzles')
                if active_nozzles and self.nozzle_idx < len(active_nozzles):
                    should_disable = (int(active_nozzles[self.nozzle_idx]) == 0)
                    
                    if should_disable and not self.is_disabled_mode:
                        # Transition to Disabled
                        self.is_disabled_mode = True
                        self.sensor.setup_minmax(KELVIN_TO_CELSIUS, 99999.0)
                        self.min_temp = KELVIN_TO_CELSIUS
                        self.max_temp = 99999.0
                        self.target_temp = 0.0
                        logging.info("Heater %s disabled", self.name)
                    elif not should_disable and self.is_disabled_mode:
                        # Transition to Enabled
                        self.is_disabled_mode = False
                        self.sensor.setup_minmax(self.orig_min_temp, self.orig_max_temp)
                        self.min_temp = self.orig_min_temp
                        self.max_temp = self.orig_max_temp
                        logging.info("Heater %s enabled", self.name)
            except Exception:
                logging.debug("Heater %s: Failed to check active_nozzles", self.name)

    def _handle_shutdown(self):
        self.verify_mainthread_time = -999.
    # External commands
    def get_name(self):
        return self.name
    def get_short_name(self):
        return self.short_name
    def get_pwm_delay(self):
        return self.pwm_delay
    def get_max_power(self):
        return self.max_power
    def set_max_power(self, new_max_power):
        if not (0. < new_max_power <= 1.):
            raise self.printer.command_error(
                f"Invalid max_power {new_max_power:.3f} - must be between 0.001 and 1.0"
            )
        with self.lock:
            self.max_power = new_max_power
    def get_smooth_time(self):
        return self.smooth_time
    def set_temp(self, degrees):
        if self.is_disabled_mode:
            degrees = 0.
        if degrees and (degrees < self.min_temp or degrees > self.max_temp):
            raise self.printer.command_error(
                "Requested temperature (%.1f) out of range (%.1f:%.1f)"
                % (degrees, self.min_temp, self.max_temp))
        with self.lock:
            if self.power_manager is None:
                self.target_temp = degrees
            else:
                self.target_temp = self.power_manager.check_temperature(self.short_name, degrees)
    def get_temp(self, eventtime):
        est_print_time = self.mcu_pwm.get_mcu().estimated_print_time(eventtime)
        quell_time = est_print_time - QUELL_STALE_TIME
        with self.lock:
            if self.last_temp_time < quell_time:
                return 0., self.target_temp
            return self.smoothed_temp, self.target_temp
    def check_busy(self, eventtime):
        with self.lock:
            return self.control.check_busy(
                eventtime, self.smoothed_temp, self.target_temp)
    def set_control(self, control):
        with self.lock:
            old_control = self.control
            self.control = control
            self.target_temp = 0.
        return old_control
    def alter_target(self, target_temp):
        if target_temp:
            target_temp = max(self.min_temp, min(self.max_temp, target_temp))
        self.target_temp = target_temp
    def stats(self, eventtime):
        est_print_time = self.mcu_pwm.get_mcu().estimated_print_time(eventtime)
        if not self.printer.is_shutdown():
            self.verify_mainthread_time = est_print_time + MAX_MAINTHREAD_TIME
        with self.lock:
            target_temp = self.target_temp
            last_temp = self.last_temp
            last_pwm_value = self.last_pwm_value
            current_max_power = self.max_power
        is_active = target_temp or last_temp > 50.
        return is_active, '%s: target=%.0f temp=%.1f pwm=%.3f max_power=%.3f' % (
            self.short_name, target_temp, last_temp, last_pwm_value, current_max_power)
    def get_status(self, eventtime):
        with self.lock:
            target_temp = self.target_temp
            smoothed_temp = self.smoothed_temp
            last_pwm_value = self.last_pwm_value
            current_max_power = self.max_power
        return {'temperature': round(smoothed_temp, 2), 'target': target_temp,
                'power': last_pwm_value, 'max_power': current_max_power}
    cmd_SET_HEATER_TEMPERATURE_help = "Sets a heater temperature"
    def cmd_SET_HEATER_TEMPERATURE(self, gcmd):
        temp = gcmd.get_float('TARGET', 0.)
        pheaters = self.printer.lookup_object('heaters')
        pheaters.set_temperature(self, temp)
    cmd_SET_HEATER_MAX_POWER_help = "Dynamically set the maximum power of a heater (0.001~1.0)"
    def cmd_SET_HEATER_MAX_POWER(self, gcmd):
        new_max_power = gcmd.get_float("MAX_POWER", minval=0.001, maxval=1.0)
        self.set_max_power(new_max_power)
        # gcmd.respond_info(f"Successfully updated {self.name} max_power to {new_max_power:.3f}")


######################################################################
# Bang-bang control algo
######################################################################

class ControlBangBang:
    def __init__(self, heater, config):
        self.heater = heater
        self.max_delta = config.getfloat('max_delta', 2.0, above=0.)
        self.heating = False
    def temperature_update(self, read_time, temp, target_temp):
        heater_max_power = self.heater.get_max_power()
        if self.heating and temp >= target_temp+self.max_delta:
            self.heating = False
        elif not self.heating and temp <= target_temp-self.max_delta:
            self.heating = True
        if self.heating:
            self.heater.set_pwm(read_time, heater_max_power)
        else:
            self.heater.set_pwm(read_time, 0.)
    def check_busy(self, eventtime, smoothed_temp, target_temp):
        return smoothed_temp < target_temp-self.max_delta


######################################################################
# Proportional Integral Derivative (PID) control algo
######################################################################

PID_SETTLE_DELTA = 1.
PID_SETTLE_SLOPE = .1

class ControlPID:
    def __init__(self, heater, config):
        self.heater = heater
        self.Kp = config.getfloat('pid_Kp') / PID_PARAM_BASE
        self.Ki = config.getfloat('pid_Ki') / PID_PARAM_BASE
        self.Kd = config.getfloat('pid_Kd') / PID_PARAM_BASE
        self.min_deriv_time = heater.get_smooth_time()
        self.prev_temp = AMBIENT_TEMP
        self.prev_temp_time = 0.
        self.prev_temp_deriv = 0.
        self.prev_temp_integ = 0.
    def temperature_update(self, read_time, temp, target_temp):
        heater_max_power = self.heater.get_max_power()
        temp_integ_max = 0.
        if self.Ki:
            temp_integ_max = heater_max_power / self.Ki
        
        time_diff = read_time - self.prev_temp_time
        # Calculate change of temperature
        temp_diff = temp - self.prev_temp
        if time_diff >= self.min_deriv_time:
            temp_deriv = temp_diff / time_diff
        else:
            temp_deriv = (self.prev_temp_deriv * (self.min_deriv_time-time_diff)
                          + temp_diff) / self.min_deriv_time
        # Calculate accumulated temperature "error"
        temp_err = target_temp - temp
        temp_integ = self.prev_temp_integ + temp_err * time_diff
        temp_integ = max(0., min(temp_integ_max, temp_integ))
        # Calculate output
        co = self.Kp*temp_err + self.Ki*temp_integ - self.Kd*temp_deriv
        #logging.debug("pid: %f@%.3f -> diff=%f deriv=%f err=%f integ=%f co=%d",
        #    temp, read_time, temp_diff, temp_deriv, temp_err, temp_integ, co)
        bounded_co = max(0., min(heater_max_power, co))
        self.heater.set_pwm(read_time, bounded_co)
        # Store state for next measurement
        self.prev_temp = temp
        self.prev_temp_time = read_time
        self.prev_temp_deriv = temp_deriv
        if co == bounded_co:
            self.prev_temp_integ = temp_integ
    def check_busy(self, eventtime, smoothed_temp, target_temp):
        temp_diff = target_temp - smoothed_temp
        return (abs(temp_diff) > PID_SETTLE_DELTA
                or abs(self.prev_temp_deriv) > PID_SETTLE_SLOPE)

######################################################################
# Power manager
######################################################################

class PowerManager:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.limit_power = config.getfloat('limit_power', 0.5)
        self.max_power_size = config.getfloat('max_power_size', 2)
        self.limit_temperature = config.getfloat('limit_temperature', 170)
        self.max_temp_size = config.getfloat('max_temp_size', 2)
        self.heaters_power = {}     # name: power
        self.heaters_temp = {}      # name: temp
        self.priority = {}          # name: priority
        self.heaters = {}           # name: Heater()

        self.gcode.register_command("SET_HEATER_PRIORITY", self.cmd_SET_HEATER_PRIORITY, desc=self.cmd_SET_HEATER_PRIORITY_help)

    def add_heater(self, name, heater):
        if name in self.heaters_power:
            raise config.error("PowerManager: %s already registered !" % (name))
        self.heaters_power[name] = 0.0
        self.heaters_temp[name] = 0
        self.priority[name] = 0
        self.heaters[name] = heater

        # if name == "heater_bed":
        #     self.priority[name] = 1

    # level: 0，1
    def set_priority(self, name, level):
        self.priority[name] = level

    cmd_SET_HEATER_PRIORITY_help = "Set the priority of the heater."
    def cmd_SET_HEATER_PRIORITY(self, gcmd):
        heater_name = gcmd.get("HEATER", None)
        level = gcmd.get_int("LEVEL", 0)

        if heater_name == "ALL":
            for name in self.priority.keys():
                self.priority[name] = level
            return
        if heater_name is None:
            gcmd.respond_info("A heater needs to be specified !")
        elif heater_name not in self.heaters_power:
            gcmd.respond_info("Non-existent Heater !")
        else:
            self.set_priority(heater_name, level)

    def compare_power(self, max_names):
        max_num = 0
        for name, power in self.heaters_power.items():
            if power > self.limit_power:
                max_num += 1
                max_names.append(name)
        return max_num

    def compare_temp(self, max_names):
        max_num = 0
        for name, temp in self.heaters_temp.items():
            if temp > self.limit_temperature:
                max_num += 1
                max_names.append(name)
        return max_num

    def get_low_priority(self, max_names, name):
        low_name = name
        for max_name in max_names:
            if self.priority[max_name] < self.priority[low_name]:
                low_name = max_name
        return None if low_name == name else low_name

    # Input the desired power to be set, and return the power that should be set.
    def check_power(self, name, power):
        if name not in self.heaters_power:
            raise config.error("PowerManager: %s not register !" % (name))
        max_names = []
        if self.heaters_power[name] > self.limit_power or power <= self.limit_power or self.compare_power(max_names) < self.max_power_size:
            self.heaters_power[name] = power
        else:
            replace_name = self.get_low_priority(max_names, name)
            if replace_name is not None:
                self.heaters_power[replace_name] = self.limit_power
                self.heaters_power[name] = power
                self.heaters[replace_name].force_update_pwm()
            else:
                self.heaters_power[name] = self.limit_power
        return self.heaters_power[name]

    # Input the desired temperature to be set, and return the temperature that should be set.
    def check_temperature(self, name, temp):
        max_names = []
        if self.heaters_temp[name] >= temp or self.heaters_temp[name] > self.limit_temperature or temp <= self.limit_temperature or self.compare_temp(max_names) < self.max_temp_size: 
            self.heaters_temp[name] = temp
        else:
            replace_name = self.get_low_priority(max_names, name)
            if replace_name is not None:
                self.heaters_temp[replace_name] = self.limit_temperature
                self.heaters_temp[name] = temp
                self.heaters[replace_name].set_temp(self.limit_temperature)
            else:
                self.heaters_temp[name] = self.limit_temperature
                # self.gcode.respond_info("There are at most %d heaters operating above %d degrees Celsius." % (self.max_temp_size, self.limit_temperature))
        return self.heaters_temp[name]

######################################################################
# Sensor and heater lookup
######################################################################

class PrinterHeaters:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.sensor_factories = {}
        self.heaters = {}
        self.gcode_id_to_sensor = {}
        self.available_heaters = []
        self.available_sensors = []
        self.available_monitors = []
        self.power_manager = PowerManager(config)
        self.has_started = self.have_load_sensors = False
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("gcode:request_restart",
                                            self.turn_off_all_heaters)
        # Register commands
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command("TURN_OFF_HEATERS", self.cmd_TURN_OFF_HEATERS,
                               desc=self.cmd_TURN_OFF_HEATERS_help)
        gcode.register_command("M105", self.cmd_M105, when_not_ready=True)
        gcode.register_command("TEMPERATURE_WAIT", self.cmd_TEMPERATURE_WAIT,
                               desc=self.cmd_TEMPERATURE_WAIT_help)
    def load_config(self, config):
        self.have_load_sensors = True
        # Load default temperature sensors
        pconfig = self.printer.lookup_object('configfile')
        dir_name = os.path.dirname(__file__)
        filename = os.path.join(dir_name, 'temperature_sensors.cfg')
        try:
            dconfig = pconfig.read_config(filename)
        except Exception:
            logging.exception("Unable to load temperature_sensors.cfg")
            raise config.error("Cannot load config '%s'" % (filename,))
        for c in dconfig.get_prefix_sections(''):
            self.printer.load_object(dconfig, c.get_name())
    def add_sensor_factory(self, sensor_type, sensor_factory):
        self.sensor_factories[sensor_type] = sensor_factory
    def setup_heater(self, config, gcode_id=None):
        heater_name = config.get_name().split()[-1]
        if heater_name in self.heaters:
            raise config.error("Heater %s already registered" % (heater_name,))
        # Setup sensor
        sensor = self.setup_sensor(config)
        # Create heater
        self.heaters[heater_name] = heater = Heater(config, sensor, self.power_manager)
        self.power_manager.add_heater(heater_name, heater)
        self.register_sensor(config, heater, gcode_id)
        self.available_heaters.append(config.get_name())
        return heater
    def get_all_heaters(self):
        return self.available_heaters
    def get_heater(self, heater_name):
        if heater_name in self.heaters:
            return self.heaters[heater_name]
        else:
            return None
    def lookup_heater(self, heater_name):
        if heater_name not in self.heaters:
            raise self.printer.config_error(
                "Unknown heater '%s'" % (heater_name,))
        return self.heaters[heater_name]
    def setup_sensor(self, config):
        if not self.have_load_sensors:
            self.load_config(config)
        sensor_type = config.get('sensor_type')
        if sensor_type not in self.sensor_factories:
            raise self.printer.config_error(
                "Unknown temperature sensor '%s'" % (sensor_type,))
        return self.sensor_factories[sensor_type](config)
    def register_sensor(self, psensor, gcode_id=None):
        if gcode_id is None:
            return
        if gcode_id in self.gcode_id_to_sensor:
            raise self.printer.config_error(
                "G-Code sensor id %s already registered" % (gcode_id,))
        self.gcode_id_to_sensor[gcode_id] = psensor
    def register_sensor(self, config, psensor, gcode_id=None):
        self.available_sensors.append(config.get_name())
        if gcode_id is None:
            gcode_id = config.get('gcode_id', None)
            if gcode_id is None:
                return
        if gcode_id in self.gcode_id_to_sensor:
            raise self.printer.config_error(
                "G-Code sensor id %s already registered" % (gcode_id,))
        self.gcode_id_to_sensor[gcode_id] = psensor
    def unregister_sensor(self, gcode_id=None):
        if gcode_id is None:
            return
        if gcode_id in self.gcode_id_to_sensor:
            self.gcode_id_to_sensor.pop(gcode_id)
    def register_monitor(self, config):
        self.available_monitors.append(config.get_name())
    def get_status(self, eventtime):
        return {'available_heaters': self.available_heaters,
                'available_sensors': self.available_sensors,
                'available_monitors': self.available_monitors}
    def turn_off_all_heaters(self, print_time=0.):
        for heater in self.heaters.values():
            heater.set_temp(0.)
            if print_time:
                heater.force_update_pwm()
                heater.set_pwm(print_time, 0.)
    cmd_TURN_OFF_HEATERS_help = "Turn off all heaters"
    def cmd_TURN_OFF_HEATERS(self, gcmd):
        self.turn_off_all_heaters()
    # G-Code M105 temperature reporting
    def _handle_ready(self):
        self.has_started = True
    def _get_temp(self, eventtime):
        # Tn:XXX /YYY B:XXX /YYY
        out = []
        if self.has_started:
            for gcode_id, sensor in sorted(self.gcode_id_to_sensor.items()):
                cur, target = sensor.get_temp(eventtime)
                out.append("%s:%.1f /%.1f" % (gcode_id, cur, target))
        if not out:
            return "T:0"
        return " ".join(out)
    def cmd_M105(self, gcmd):
        # Get Extruder Temperature
        reactor = self.printer.get_reactor()
        msg = self._get_temp(reactor.monotonic())
        did_ack = gcmd.ack(msg)
        if not did_ack:
            gcmd.respond_raw(msg)
    def _wait_for_temperature(self, heater):
        # Helper to wait on heater.check_busy() and report M105 temperatures
        if self.printer.get_start_args().get('debugoutput') is not None:
            return
        toolhead = self.printer.lookup_object("toolhead")
        gcode = self.printer.lookup_object("gcode")
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        while not self.printer.is_shutdown() and heater.check_busy(eventtime):
            print_time = toolhead.get_last_move_time()
            gcode.respond_raw(self._get_temp(eventtime))
            eventtime = reactor.pause(eventtime + 1.)
    def set_temperature(self, heater, temp, wait=False):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.register_lookahead_callback((lambda pt: None))
        heater.set_temp(temp)
        if wait and temp:
            self._wait_for_temperature(heater)
    cmd_TEMPERATURE_WAIT_help = "Wait for a temperature on a sensor"
    def cmd_TEMPERATURE_WAIT(self, gcmd):
        sensor_name = gcmd.get('SENSOR')
        if 'flexible_extruder' in sensor_name:
            _heater = self.printer.lookup_object(sensor_name).get_heater()
            if _heater is None:
                raise gcmd.error("'%s' no heater" % (sensor_name,))
            sensor_name = _heater.get_name()
        print(f'self.available_sensors:{self.available_sensors}')
        if sensor_name not in self.available_sensors:
            raise gcmd.error("Unknown sensor '%s'" % (sensor_name,))
        min_temp = gcmd.get_float('MINIMUM', float('-inf'))
        max_temp = gcmd.get_float('MAXIMUM', float('inf'), above=min_temp)
        if min_temp == float('-inf') and max_temp == float('inf'):
            raise gcmd.error(
                "Error on 'TEMPERATURE_WAIT': missing MINIMUM or MAXIMUM.")
        if self.printer.get_start_args().get('debugoutput') is not None:
            return
        if sensor_name in self.heaters:
            sensor = self.heaters[sensor_name]
        else:
            sensor = self.printer.lookup_object(sensor_name)
        toolhead = self.printer.lookup_object("toolhead")
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        while not self.printer.is_shutdown():
            temp, target = sensor.get_temp(eventtime)
            if temp >= min_temp and temp <= max_temp:
                return
            print_time = toolhead.get_last_move_time()
            gcmd.respond_raw(self._get_temp(eventtime))
            eventtime = reactor.pause(eventtime + 1.)

def load_config(config):
    return PrinterHeaters(config)
