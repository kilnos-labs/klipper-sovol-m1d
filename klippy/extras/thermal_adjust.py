# Thermal Adjust - Multi-Toolhead Support (7 Nozzles)

import logging

KELVIN_TO_CELSIUS = -273.15
THERMAL_FADE_START = 0.30
THERMAL_FADE_END = 0.50

class ThermalAdjuster:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.temp_coeff = config.getfloat('temp_coeff', minval=-1., maxval=1., default=0.)
        self.off_above_z = config.getfloat('z_adjust_off_above', 99999999.)
        self.max_z_adjust_mm = config.getfloat('max_z_adjustment', 99999999.)
        self.fade_start = THERMAL_FADE_START
        self.fade_end = THERMAL_FADE_END
        self.fade_dist = self.fade_end - self.fade_start
        self.fade_enabled = True
        self.smooth_time = config.getfloat('smooth_time', 2., above=0.)
        self.inv_smooth_time = 1. / self.smooth_time
        self.creep_rate = config.getfloat('creep_rate', 0., minval=0., maxval=1.)
        self.creep_threshold = config.getfloat('creep_threshold', 100., minval=0.)
        self.creep_max = config.getfloat('creep_max', 0.5, minval=0.)
        self.heater_names = [
            "extruder",
            "heater_generic Nozzle_1", "heater_generic Nozzle_2",
            "heater_generic Nozzle_3", "heater_generic Nozzle_4",
            "heater_generic Nozzle_5", "heater_generic Nozzle_6"
        ]
        self.heater_aliases = {}
        for name in self.heater_names:
            alias = name.split(' ', 1)[1] if ' ' in name else name
            self.heater_aliases[alias.lower()] = name
            self.heater_aliases[name.lower()] = name
        self.heater_data = {}
        self.heaters = {}
        for name in self.heater_names:
            self.heater_data[name] = {
                'smoothed_temp': 0.,
                'last_temp': 0.,
                'last_temp_time': 0.,
                'measured_min': 0.,
                'measured_max': 0.,
                'ref_temperature': 0.,
                'ref_temp_override': False,
                'thermal_offset': 0.,
                'last_raw_z_adjust_mm': 0.,
                'last_z_adjust_mm': 0.,
                'creep_accumulated_mm': 0.,
                'creep_active': False,
                'creep_start_monotonic': None,
            }
            self.heaters[name] = None
        self.active_heater = self.heater_names[0]
        self.active_heater_locked = False
        self.adjust_enable = False
        self.next_transform = None
        self._homing_move_ref = 0
        self.poll_interval = 2.0
        self.last_position = [0., 0., 0., 0.]
        self.z_step_dist = 0.
        self.reactor = None
        self.gcode_move = None
        self._last_detect_monotonic = 0.
        self._detect_interval = 0.5

        self.printer.register_event_handler("klippy:connect", self.handle_connect)
        self.printer.register_event_handler("homing:home_rails_end", self.handle_homing_move_end)
        self.printer.register_event_handler("homing:homing_move_begin", self._on_homing_move_begin)
        self.printer.register_event_handler("homing:homing_move_end", self._on_homing_move_end)
        self.gcode.register_command(
            'SET_THERMAL_ADJUST', self.cmd_SET_THERMAL_ADJUST,
            desc=self.cmd_SET_THERMAL_ADJUST_help)
        self.gcode.register_command(
            'ENABLE_THERMAL_ADJUST', self.cmd_ENABLE_THERMAL_ADJUST,
            desc='Enable Z thermal adjustment')
        self.gcode.register_command(
            'DISABLE_THERMAL_ADJUST', self.cmd_DISABLE_THERMAL_ADJUST,
            desc='Disable Z thermal adjustment')

    def get_position(self):
        phys_pos = self.next_transform.get_position()
        if self._homing_move_ref > 0 or not self.adjust_enable:
            return list(phys_pos)
        data = self.heater_data[self.active_heater]
        total_offset = data['last_z_adjust_mm']
        logic_pos = list(phys_pos)
        logic_pos[2] -= total_offset
        return logic_pos

    def move(self, newpos, speed):
        if self._homing_move_ref > 0 or not self.adjust_enable:
            self.next_transform.move(newpos, speed)
            self.last_position[:] = newpos
            return
        self._detect_and_update_active_heater()
        data = self.heater_data[self.active_heater]
        if newpos[0:2] == self.last_position[0:2]:
            # Keep temperature changes from being introduced by a Z-only
            # move, but still allow the height based fade to take effect.
            raw_offset = data['last_raw_z_adjust_mm']
        else:
            raw_offset = data['thermal_offset']
            data['last_raw_z_adjust_mm'] = raw_offset
        z_offset = raw_offset * self._get_fade_factor(newpos[2])
        data['last_z_adjust_mm'] = z_offset
        adjusted = list(newpos)
        adjusted[2] += z_offset
        self.next_transform.move(adjusted, speed)
        self.last_position[:] = newpos

    def _get_total_offset(self):
        data = self.heater_data[self.active_heater]
        return data['last_z_adjust_mm']

    def _get_active_data(self):
        return self.heater_data[self.active_heater]

    def _get_fade_factor(self, z_pos):
        if not self.fade_enabled:
            return 1.
        if z_pos >= self.fade_end:
            return 0.
        if z_pos >= self.fade_start:
            return (self.fade_end - z_pos) / self.fade_dist
        return 1.

    def _compute_thermal_offset(self, data, current_z):
        if not self.adjust_enable:
            return 0.
        if current_z > self.off_above_z:
            return data['thermal_offset']
        delta_t = data['smoothed_temp'] - data['ref_temperature']
        temp_adj = self.temp_coeff * delta_t
        creep_adj = data['creep_accumulated_mm']
        total = temp_adj + creep_adj
        total = max(-self.max_z_adjust_mm, min(self.max_z_adjust_mm, total))
        return total

    def _apply_deadband(self, data, new_offset):
        if self.z_step_dist > 0:
            if abs(new_offset - data['thermal_offset']) <= self.z_step_dist:
                return data['thermal_offset']
        return new_offset

    def _get_current_z(self):
        return self.last_position[2] if len(self.last_position) > 2 else 0.0

    def _detect_and_update_active_heater(self, force=False):
        if not force and self.active_heater_locked:
            return
        if not force:
            now = self.reactor.monotonic() if self.reactor is not None else 0.
            if now - self._last_detect_monotonic < self._detect_interval:
                return
            self._last_detect_monotonic = now
        new_active = self._detect_active_heater_from_source()
        if new_active is not None and new_active != self.active_heater:
            self.active_heater = new_active
            self._update_current_offset()

    def _detect_active_heater_from_source(self):
        if self.gcode_move is None:
            return None
        try:
            eventtime = self.reactor.monotonic() if self.reactor is not None else 0.
            status = self.gcode_move.get_status(eventtime)
            active_extruder = status.get('active_extruder', None)
        except Exception:
            return None
        if active_extruder is None:
            return None
        if active_extruder.lower() == 'extruder':
            return 'extruder'
        if active_extruder.lower() == 'flexible_extruder':
            try:
                nc = self.printer.lookup_object('nozzle_changer')
                nc_status = nc.get_status(0)
                current_id = nc_status.get('current_nozzle_id', 0)
                if current_id is not None and int(current_id) > 0:
                    candidate = "Nozzle_%d" % int(current_id)
                    resolved = self._resolve_heater_name(candidate)
                    if resolved and resolved in self.heater_data:
                        return resolved
            except Exception:
                pass
        return None

    def _resolve_heater_name(self, input_name):
        if input_name is None:
            return None
        key = input_name.strip().lower()
        if key in self.heater_aliases:
            return self.heater_aliases[key]
        for name in self.heater_names:
            if name.lower() == key:
                return name
        return None

    def _update_current_offset(self):
        data = self._get_active_data()
        current_z = self._get_current_z()
        raw_offset = self._compute_thermal_offset(data, current_z)
        data['thermal_offset'] = self._apply_deadband(data, raw_offset)

    def handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.gcode_move = self.printer.lookup_object('gcode_move')
        self.next_transform = self.gcode_move.set_move_transform(self, force=True)
        self.reactor = self.printer.get_reactor()
        try:
            kin = self.toolhead.get_kinematics()
            steppers = [s.get_name() for s in kin.get_steppers()]
            z_stepper = kin.get_steppers()[steppers.index("stepper_z")]
            self.z_step_dist = z_stepper.get_step_dist()
        except Exception:
            self.z_step_dist = 0.
        for name in self.heater_names:
            try:
                self.heaters[name] = self.printer.lookup_object(name)
            except Exception:
                self.heaters[name] = None
        start_t = self.reactor.monotonic() + self.poll_interval
        self.reactor.register_timer(self._timer_poll_temp, start_t)
        self.reactor.register_callback(
            self._initial_detect_callback,
            self.reactor.monotonic() + 0.5
        )

    def _initial_detect_callback(self, eventtime):
        self._detect_and_update_active_heater(force=True)

    def _timer_poll_temp(self, eventtime):
        current_z = self._get_current_z()
        for name in self.heater_names:
            obj = self.heaters[name]
            if obj is None:
                continue
            try:
                temp = self._read_temp(obj, eventtime)
                if temp is not None and temp > -100:
                    self._update_temp_for_heater(name, eventtime, temp)
                    data = self.heater_data[name]
                    if self.creep_rate > 0.:
                        is_hot = data['smoothed_temp'] >= self.creep_threshold
                        if is_hot:
                            if not data['creep_active']:
                                data['creep_active'] = True
                                data['creep_start_monotonic'] = eventtime
                            if data['creep_start_monotonic'] is None:
                                data['creep_start_monotonic'] = eventtime
                            elapsed_sec = eventtime - data['creep_start_monotonic']
                            elapsed_min = elapsed_sec / 60.0
                            raw_creep = self.creep_rate * elapsed_min
                            data['creep_accumulated_mm'] = min(raw_creep, self.creep_max)
                        else:
                            if data['creep_active']:
                                data['creep_active'] = False
                    raw_offset = self._compute_thermal_offset(data, current_z)
                    data['thermal_offset'] = self._apply_deadband(data, raw_offset)
            except Exception as e:
                logging.error("ThermalAdjust: Exception polling %s: %s", name, e)

        next_wake = eventtime + self.poll_interval
        now = self.reactor.monotonic()
        if next_wake < now:
            next_wake = now + 0.1
        return next_wake

    def _read_temp(self, obj, eventtime):
        try:
            if hasattr(obj, 'get_temp'):
                result = obj.get_temp(eventtime)
                if isinstance(result, (list, tuple)) and len(result) >= 1:
                    return float(result[0])
            if hasattr(obj, 'heater') and hasattr(obj.heater, 'get_temp'):
                temp, _ = obj.heater.get_temp(eventtime)
                return float(temp)
        except Exception:
            pass
        return None

    def _update_temp_for_heater(self, name, read_time, temp):
        data = self.heater_data[name]
        if data['last_temp_time'] == 0:
            data['last_temp_time'] = read_time
            data['smoothed_temp'] = temp
            data['last_temp'] = temp
            return
        time_diff = read_time - data['last_temp_time']
        data['last_temp'] = temp
        data['last_temp_time'] = read_time
        temp_diff = temp - data['smoothed_temp']
        adj_time = min(time_diff * self.inv_smooth_time, 1.)
        data['smoothed_temp'] += temp_diff * adj_time
        data['measured_min'] = min(data['measured_min'], data['smoothed_temp'])
        data['measured_max'] = max(data['measured_max'], data['smoothed_temp'])

    def _on_homing_move_begin(self, hmove):
        self._homing_move_ref += 1

    def _on_homing_move_end(self, hmove):
        self._homing_move_ref = max(0, self._homing_move_ref - 1)

    def handle_homing_move_end(self, homing_state, rails):
        if not self.adjust_enable:
            return
        try:
            if 2 not in homing_state.get_axes():
                return
        except Exception:
            return
        self.reactor.register_callback(
            self._post_home_z,
            self.reactor.monotonic() + 0.1
        )

    def _post_home_z(self, eventtime):
        if not self.adjust_enable:
            return
        for name, data in self.heater_data.items():
            data['ref_temperature'] = data['smoothed_temp']
            data['ref_temp_override'] = False
            data['thermal_offset'] = 0.
            data['last_raw_z_adjust_mm'] = 0.
            data['last_z_adjust_mm'] = 0.
            data['creep_accumulated_mm'] = 0.
            data['creep_active'] = False
            data['creep_start_monotonic'] = None

    def cmd_ENABLE_THERMAL_ADJUST(self, gcmd):
        self.adjust_enable = True
        self._update_current_offset()
        gcode_move = self.gcode_move or self.printer.lookup_object('gcode_move')
        gcode_move.reset_last_position()
        gcmd.respond_info("Thermal adjust enabled")

    def cmd_DISABLE_THERMAL_ADJUST(self, gcmd):
        self.adjust_enable = False
        data = self._get_active_data()
        data['thermal_offset'] = 0.
        data['last_raw_z_adjust_mm'] = 0.
        data['last_z_adjust_mm'] = 0.
        gcode_move = self.gcode_move or self.printer.lookup_object('gcode_move')
        gcode_move.reset_last_position()
        gcmd.respond_info("Thermal adjust disabled")

    cmd_SET_THERMAL_ADJUST_help = 'Set or query Z Thermal Adjust parameters.'

    def cmd_SET_THERMAL_ADJUST(self, gcmd):
        show_state = gcmd.get_int('SHOW_STATE', None, minval=0, maxval=1)
        enable = gcmd.get_int('ENABLE', None, minval=0, maxval=1)
        coeff = gcmd.get_float('TEMP_COEFF', None, minval=-1., maxval=1.)
        ref_temp = gcmd.get_float('REF_TEMP', None, minval=KELVIN_TO_CELSIUS)
        target_heater = gcmd.get('HEATER', None)
        creep_rate = gcmd.get_float('CREEP_RATE', None, minval=0., maxval=1.)
        creep_reset = gcmd.get_int('RESET_CREEP', None, minval=0, maxval=1)
        lock = gcmd.get_int('LOCK', None, minval=0, maxval=1)
        max_adj = gcmd.get_float('MAX_ADJUST', None, minval=0.)
        has_param = any(p is not None for p in [
            enable, coeff, ref_temp, target_heater,
            creep_rate, creep_reset, lock, max_adj
        ])
        if show_state is None and not has_param:
            show_state = 1
        if target_heater is not None:
            matched = self._resolve_heater_name(target_heater)
            if matched and matched in self.heater_data:
                self.active_heater = matched
                self.active_heater_locked = True
                self._update_current_offset()
            else:
                valid = list(self.heater_aliases.keys())
                gcmd.respond_info(
                    "ERROR: Heater '%s' not found. Valid: %s"
                    % (target_heater, ', '.join(valid))
                )
                return
        data = self._get_active_data()
        if enable is not None:
            self.adjust_enable = bool(enable)
            if self.adjust_enable:
                gcode_move = self.gcode_move or self.printer.lookup_object('gcode_move')
                gcode_move.reset_last_position()
        if coeff is not None:
            self.temp_coeff = coeff
        if ref_temp is not None:
            data['ref_temperature'] = ref_temp
            data['ref_temp_override'] = True
        if creep_rate is not None:
            self.creep_rate = creep_rate
        if max_adj is not None:
            self.max_z_adjust_mm = max_adj
        if creep_reset is not None and creep_reset:
            data['creep_accumulated_mm'] = 0.
            data['creep_active'] = False
            data['creep_start_monotonic'] = None
        if lock is not None:
            self.active_heater_locked = bool(lock)
        self._update_current_offset()
        if show_state:
            state = 'enabled' if self.adjust_enable else 'disabled'
            locked = ' [LOCKED]' if self.active_heater_locked else ''
            override = ' (manual)' if data['ref_temp_override'] else ''
            thermal = data['thermal_offset']
            creep = data['creep_accumulated_mm']
            current_z = self._get_current_z()
            fade_factor = self._get_fade_factor(current_z)
            fade_range = ('%.3f-%.3f mm' %
                          (self.fade_start, self.fade_end)
                          if self.fade_enabled else 'disabled')
            msg = (
                "Active Heater: %s%s\n"
                "enable: %s\n"
                "temp_coeff: %f mm/degC\n"
                "creep_rate: %f mm/min (max: %.3f mm)\n"
                "max_z_adjustment: %.4f mm\n"
                "fade: %s (factor: %.3f at Z=%.3f)\n"
                "ref_temp: %.2f degC%s\n"
                "-------------------\n"
                "Current Z temp: %.2f degC\n"
                "Thermal offset (delta T): %.4f mm\n"
                "Creep offset: %.4f mm\n"
                "Raw thermal+creep offset: %.4f mm\n"
                "Applied faded offset: %.4f mm\n"
                % (
                    self.active_heater, locked, state, self.temp_coeff,
                    self.creep_rate, self.creep_max,
                    self.max_z_adjust_mm,
                    fade_range, fade_factor, current_z,
                    data['ref_temperature'], override,
                    data['smoothed_temp'],
                    thermal - creep,
                    creep,
                    thermal,
                    self._get_total_offset()
                )
            )
            gcmd.respond_info(msg)

    def get_status(self, eventtime):
        data = self._get_active_data()
        current_z = self._get_current_z()
        return {
            'active_heater': self.active_heater,
            'temperature': round(data['smoothed_temp'], 2),
            'measured_min_temp': round(data['measured_min'], 2),
            'measured_max_temp': round(data['measured_max'], 2),
            'current_z_offset': round(data['thermal_offset'], 4),
            'applied_z_offset': round(data['last_z_adjust_mm'], 4),
            'fade_enabled': self.fade_enabled,
            'fade_start': self.fade_start,
            'fade_end': self.fade_end,
            'fade_factor': round(self._get_fade_factor(current_z), 4),
            'creep_compensation_mm': round(data['creep_accumulated_mm'], 4),
            'z_adjust_ref_temperature': round(data['ref_temperature'], 2),
            'enabled': self.adjust_enable,
            'total_offset': self._get_total_offset(),
            'all_heaters': {
                name: {
                    'temp': round(d['smoothed_temp'], 2),
                    'offset': round(d['thermal_offset'], 4),
                    'creep_mm': round(d['creep_accumulated_mm'], 4),
                } for name, d in self.heater_data.items()
            }
        }

    def stats(self, eventtime):
        data = self._get_active_data()
        return False, ('z_thermal_adjust(%s): temp=%.1f raw=%.4f '
                       'applied=%.4f') % (
            self.active_heater, data['smoothed_temp'],
            data['thermal_offset'], data['last_z_adjust_mm'])

def load_config(config):
    return ThermalAdjuster(config)
