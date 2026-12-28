# Nozzle changer support
#
# Copyright (C) 2026  sovol3d
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, shlex

NUM_NOZZLES = 6
MAX_RETRIES = 3
HEATER_NAMES = ['extruder'] + ['Nozzle_%d' % i for i in range(1, NUM_NOZZLES + 1)]
HOLD_TEMP = 40  
LOCK_STEP_MM = 0.3
LOCK_STEP_FEED = 3000
LOCK_STEP_MAX = 8

STATE_IDLE = "IDLE"
STATE_READY = "READY"
STATE_FAULT = "FAULT"

ERR_GRAB_FAILED = 1
ERR_PLACE_FAILED = 2
ERR_MULTIPLE_DROPPED = 3

ERROR_MSGS = {
    1: "Failed to grab nozzle T%d after retries",
    2: "Failed to place nozzle T%d after retries",
    3: "Multiple hotends dropped, please put all hotends back"
}

class NozzleChanger:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.has_nozzle_attached = False
        self.current_nozzle_id = -1
        self.sensor_states = {}
        self.state = STATE_IDLE
        self.plan_place_old = False
        self.plan_grab_target = False
        self.plan_target_id = -1
        self.max_retries = config.getint('max_retries', MAX_RETRIES, minval=1, maxval=10)
        self.place_max_retries = config.getint('place_max_retries', 3, minval=1, maxval=5)
        self.collision_lift_z = config.getfloat('collision_lift_z', 5.,
                                                minval=0., maxval=30.)
        self.collision_lift_speed = config.getfloat('collision_lift_speed', 10.,
                                                    above=0.)
        self.grab_home_count = 0
        self.place_home_count = 0
        self.total_home_count = 0
        self._prev_print_state = None
        self._home_count_timer = None
        self.pheaters = None
        self._resume_can_resume = True
        self._resume_has_filament = False
        self._collision_processing = False
        self._collision_saved_mode = 'PRIMARY'
        self._collision_saved_extruder = 'extruder'
        self._collision_saved_tool_number = -1
        self._collision_saved_speed = 0.
        commands = [
            ('NOZZLE_PLAN', self.cmd_NOZZLE_PLAN),
            ('NOZZLE_CHECK_THERMISTOR', self.cmd_NOZZLE_CHECK_THERMISTOR),
            ('QUERY_NOZZLE_STATUS', self.cmd_QUERY_NOZZLE_STATUS),
            ('NOZZLE_GRAB', self.cmd_NOZZLE_GRAB),
            ('NOZZLE_PLACE', self.cmd_NOZZLE_PLACE),
            ('NOZZLE_RESET_FAULT', self.cmd_NOZZLE_RESET_FAULT),
            ('NOZZLE_CLEAR_FAULT', self.cmd_NOZZLE_CLEAR_FAULT),
            ('NOZZLE_SET_FAULT', self.cmd_NOZZLE_SET_FAULT),
            ('NOZZLE_CHANGE_ABORT', self.cmd_NOZZLE_CHANGE_ABORT),
            ('NC_RESTORE_AXIS_LIMIT', self.cmd_NC_RESTORE_AXIS_LIMIT),
            ('NOZZLE_LOCK_STEPS', self.cmd_NOZZLE_LOCK_STEPS),
            ('NOZZLE_HEATER_SAVE', self.cmd_NOZZLE_HEATER_SAVE),
            ('NOZZLE_HEATER_RESTORE', self.cmd_NOZZLE_HEATER_RESTORE),
            ('NOZZLE_HEATER_MOVE', self.cmd_NOZZLE_HEATER_MOVE)
        ]
        for cmd_name, cmd_func in commands:
            self.gcode.register_command(cmd_name, cmd_func)
        self._init_sensors(config)
        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)

    def _respond_prompt(self, msg):
        self.printer.lookup_object('gcode_macro')._action_respond_prompt(msg)

    def _restore_toolchange_speed(self):
        try:
            self.gcode.run_script_from_command("_T_SPEED_RESTORE")
        except Exception:
            logging.exception("Failed to restore feedrate after tool-change error")

    def cmd_NOZZLE_CHANGE_ABORT(self, gcmd):
        message = gcmd.get('MESSAGE', 'Tool change aborted')
        soft = gcmd.get_int('SOFT', 0, minval=0, maxval=1)
        self._restore_toolchange_speed()
        if soft and self._is_printer_busy():
            self._respond_prompt("%s; print remains paused" % message)
            gcmd.respond_info(
                "Recoverable tool-change abort: %s" % message)
            return
        raise gcmd.error(message)

    def _get_active_nozzles(self):
        sv = self.printer.lookup_object('save_variables', None)
        default = [1] * (NUM_NOZZLES + 1)
        if not sv:
            return default
        try:
            current_vars = sv.get_status(None).get('variables', {})
            active = list(current_vars.get('active_nozzles', default))
            if len(active) < (NUM_NOZZLES + 1):
                active.extend([1] * ((NUM_NOZZLES + 1) - len(active)))
            return active
        except Exception:
            return default

    def get_current_nozzle_id(self):
        _, current_id, _ = self._compute_logical_state()
        return current_id

    def _init_sensors(self, config):
        buttons = self.printer.load_object(config, 'buttons')
        def make_callback(key):
            return lambda eventtime, state: self.sensor_states.update({key: 1 if state else 0})
        for i in range(1, NUM_NOZZLES + 1):
            pin_name = config.get('nozzle_%d_pin' % i, None)
            if pin_name:
                self.sensor_states[i] = 0
                buttons.register_debounce_button(pin_name, make_callback(i), config)
        ac_pin = config.get('anticollision_pin', None)
        if ac_pin:
            self.sensor_states['lock'] = 0
            buttons.register_debounce_button(ac_pin, make_callback('lock'), config)
        ca_pin = config.get('collision_avoidance_pin', None)
        if ca_pin:
            self.sensor_states['collision'] = 0
            buttons.register_debounce_button(ca_pin, self._collision_button_callback, config)

    def _collision_button_callback(self, eventtime, state):
        self.sensor_states['collision'] = 1 if state else 0
        if not state:
            
            return
        if self._collision_processing:
            return
        self._collision_processing = True
        reactor = self.printer.get_reactor()
        reactor.register_timer(self._collision_event_handler, reactor.monotonic() + 0.2)

    def _collision_save_state(self):
        now = self.printer.get_reactor().monotonic()
        mode = 'PRIMARY'
        try:
            dcs = self.printer.lookup_object('dual_carriage')
            status = dcs.get_status(now)
            mode = status.get('mode', 'PRIMARY')
            if mode not in ('COPY', 'MIRROR'):
                for key in ('carriage_1', 'carriage_2'):
                    if status.get(key) in ('COPY', 'MIRROR'):
                        mode = status[key]
                        break
        except Exception:
            pass
        extruder = 'extruder'
        try:
            extruder = self.printer.lookup_object('toolhead').get_extruder().get_name()
        except Exception:
            pass
        tool_number = -1
        try:
            tc = self.printer.lookup_object('toolchanger', None)
            if tc is not None:
                tool_number = tc.get_status(now).get('tool_number', -1)
        except Exception:
            pass
        speed = 25.
        try:
            speed = float(self.printer.lookup_object('gcode_move')
                          .get_status(now).get('speed', 25.))
        except Exception:
            pass
        self._collision_saved_mode = mode
        self._collision_saved_extruder = extruder
        self._collision_saved_tool_number = tool_number
        self._collision_saved_speed = speed
        self.gcode.respond_info(
            "Collision avoidance: saved mode=%s extruder=%s tool_number=%d speed=%.1fmm/s"
            % (mode, extruder, tool_number, speed))
        return mode, extruder

    def _build_collision_lift(self):
        toolhead = self.printer.lookup_object('toolhead')
        now = self.printer.get_reactor().monotonic()
        lift_mm = self.collision_lift_z
        if lift_mm <= 0.:
            return '', None
        try:
            status = toolhead.get_status(now)
        except Exception:
            status = {}
        if 'z' not in status.get('homed_axes', ''):
            self.gcode.respond_info(
                "Collision avoidance: Z not homed, skip Z lift")
            return '', None
        pos = toolhead.get_position()
        z_cur = pos[2]
        try:
            z_max = status.get('axis_maximum', (0., 0., 0.))[2]
        except Exception:
            z_max = 0.
        if z_max > 0.:
            lift_mm = max(0., min(lift_mm, z_max - z_cur))
        if lift_mm <= 0.:
            self.gcode.respond_info(
                "Collision avoidance: no Z headroom (z=%.2f max=%.2f), skip Z lift"
                % (z_cur, z_max))
            return '', None
        feed = max(1, int(self.collision_lift_speed * 60.))
        script = ("M400\nG91\nG1 Z%.3f F%d\nG90\nM400\n" % (lift_mm, feed))
        self.gcode.respond_info(
            "Collision avoidance: lift Z +%.2fmm relative (z=%.2f)"
            % (lift_mm, z_cur))
        return script, z_cur

    def _collision_event_handler(self, eventtime):
        try:
            if self.state == STATE_FAULT:
                self.gcode.respond_info("Collision avoidance ignored: nozzle_changer FAULT")
                return self.printer.get_reactor().NEVER
            if not self._is_actually_printing():
                self.gcode.respond_info("Collision avoidance ignored: not printing")
                return self.printer.get_reactor().NEVER
            try:
                tc = self.printer.lookup_object('toolchanger', None)
                tc_status = tc.get_status(eventtime).get('status', '') if tc else ''
            except Exception:
                tc_status = ''
            if tc_status in ('changing', 'initializing', 'uninitialized'):
                self.gcode.respond_info(
                    "Collision avoidance ignored: toolchanger status=%s" % tc_status)
                return self.printer.get_reactor().NEVER
            mode, extruder = self._collision_save_state()
            lift_script, z_back = self._build_collision_lift()
            script = "M400\n"
            script += lift_script
            if mode in ('COPY', 'MIRROR'):
                script += "PRIMARY_PRINT\nM400\n"
            script += "SAFE_XY_HOME\nM400\n"
            if z_back is not None:
                # Back to the original layer height so the print continues
                # at the correct Z (slicer keeps sending absolute Z later).
                script += ("G90\nG1 Z%.3f F%d\nM400\n"
                           % (z_back, max(1, int(self.collision_lift_speed * 60.))))
            if mode == 'COPY':
                script += "COPY_PRINT\n"
            elif mode == 'MIRROR':
                script += "MIRROR_PRINT\n"
            elif extruder == 'flexible_extruder':
                script += ("SET_STEPPER_ENABLE STEPPER=dual_carriage ENABLE=1\n"
                           "ACTIVATE_EXTRUDER EXTRUDER=flexible_extruder\n"
                           "SET_DUAL_CARRIAGE CARRIAGE=1\n")
            else:
                script += ("ACTIVATE_EXTRUDER EXTRUDER=extruder\n"
                           "SET_DUAL_CARRIAGE CARRIAGE=0\n")
            # Restore speed modal value: SAFE_XY_HOME (G1 E3.5 F300) and PARK_T0
            # (RESTORE_GCODE_STATE) leave speed at F300 (5mm/s), which would
            # make subsequent slicer commands without F run extremely slow.
            saved_speed = getattr(self, '_collision_saved_speed', 0.)
            if saved_speed > 0.:
                script += "G1 F%d\n" % max(1, int(saved_speed * 60.))
            self.gcode.run_script(script)
            self.gcode.respond_info(
                "Collision avoidance done: mode=%s extruder=%s restored, print continues"
                % (mode, extruder))
        except self.printer.command_error as e:
            logging.exception("Collision avoidance handling failed")
            try:
                self.gcode.respond_info("Collision avoidance failed: %s" % (str(e),))
            except Exception:
                pass
        except Exception:
            logging.exception("Collision avoidance unexpected error")
        finally:
            self._collision_processing = False
        return self.printer.get_reactor().NEVER

    def _handle_connect(self):
        self.pheaters = self.printer.lookup_object('heaters')
        self._compute_logical_state()

    def _get_nozzle_temperature(self, nozzle_id):
        if self.pheaters is None:
            return None
        try:
            heater = self.pheaters.lookup_heater('Nozzle_%d' % nozzle_id)
            if heater is None:
                return None
            eventtime = self.printer.get_reactor().monotonic()
            return heater.get_status(eventtime).get('temperature', None)
        except Exception:
            return None

    def _check_thermistor_ok(self, nozzle_id):
        temp = self._get_nozzle_temperature(nozzle_id)
        if temp is None:
            return True
        return 0.0 <= temp <= 300.0

    def cmd_NOZZLE_CHECK_THERMISTOR(self, gcmd):
        target_id = gcmd.get_int('TARGET', minval=1, maxval=NUM_NOZZLES)
        if not self._check_thermistor_ok(target_id):
            temp = self._get_nozzle_temperature(target_id)
            temp_str = "%.1f" % temp if temp is not None else "N/A"
            self.plan_target_id = -1
            self.plan_grab_target = False
            self.plan_place_old = False
            self._restore_toolchange_speed()
            raise self.gcode.error("T%d thermistor fault: temperature=%s, tool change rejected"
                                   % (target_id, temp_str))
        self.plan_target_id = target_id
        self.plan_grab_target = False
        self.plan_place_old = False

    def _get_pause_macro(self):
        try:
            return self.printer.lookup_object('gcode_macro PAUSE')
        except Exception:
            return None

    def cmd_NOZZLE_HEATER_SAVE(self, gcmd):
        if self.pheaters is None:
            gcmd.respond_info("NOZZLE_HEATER_SAVE: heaters not ready")
            return
        try:
            eventtime = self.printer.get_reactor().monotonic()
        except Exception:
            eventtime = 0.
        saved = {}
        try:
            all_names = self.pheaters.get_all_heaters()
            for cfg_name in all_names:
                short = cfg_name.split()[-1]
                if short not in HEATER_NAMES:
                    continue
                heater = self.pheaters.lookup_heater(short)
                if heater is None:
                    continue
                target = heater.get_status(eventtime).get('target', 0.)
                if target > HOLD_TEMP:
                    saved[short] = target
                    self.gcode.run_script_from_command(
                        "SET_HEATER_TEMPERATURE HEATER=%s TARGET=%.1f"
                        % (short, float(HOLD_TEMP)))
        except Exception as e:
            gcmd.respond_info("NOZZLE_HEATER_SAVE error: %s" % str(e))
            return
        macro = self._get_pause_macro()
        if macro is not None:
            v = dict(macro.variables)
            v['saved_heater_temps'] = saved
            macro.variables = v

    def cmd_NOZZLE_HEATER_RESTORE(self, gcmd):
        macro = self._get_pause_macro()
        if macro is None:
            gcmd.respond_info("NOZZLE_HEATER_RESTORE: PAUSE macro not found")
            return
        try:
            temps = dict(macro.variables.get('saved_heater_temps') or {})
        except Exception:
            temps = {}
        if not temps:
            gcmd.respond_info("NOZZLE_HEATER_RESTORE: no saved heater temps")
            return
        try:
            for short, temp in temps.items():
                self.gcode.run_script_from_command(
                    "SET_HEATER_TEMPERATURE HEATER=%s TARGET=%.1f" % (short, temp))
            for short, temp in temps.items():
                if short == 'extruder':
                    sensor = 'extruder'
                else:
                    sensor = 'heater_generic ' + short
                self.gcode.run_script_from_command(
                    'TEMPERATURE_WAIT SENSOR="%s" MINIMUM=%.1f MAXIMUM=%.1f'
                    % (sensor, temp - 5., temp + 5.))
        except Exception as e:
            gcmd.respond_info("NOZZLE_HEATER_RESTORE error: %s" % str(e))
            return
        v = dict(macro.variables)
        v['saved_heater_temps'] = {}
        macro.variables = v

    def cmd_NOZZLE_HEATER_MOVE(self, gcmd):
        src = gcmd.get('FROM', 'extruder')
        dst = gcmd.get('TO', None)
        if src not in HEATER_NAMES:
            raise gcmd.error("NOZZLE_HEATER_MOVE: invalid FROM '%s'" % src)
        if dst is None or dst not in HEATER_NAMES:
            raise gcmd.error("NOZZLE_HEATER_MOVE: invalid TO '%s'" % dst)
        macro = self._get_pause_macro()
        if macro is None:
            return
        v = dict(macro.variables)
        temps = dict(v.get('saved_heater_temps') or {})
        temp = temps.pop(src, None)
        if temp is not None:
            temps[dst] = temp
        v['saved_heater_temps'] = temps
        macro.variables = v

    def _get_sensor_state(self, key):
        return self.sensor_states.get(key, 0)

    def _get_filament_sensor_state(self, sensor_name):
        try:
            button = self.printer.lookup_object('gcode_button ' + sensor_name)
            return button.get_status(None).get('state') == 'PRESSED'
        except Exception:
            return False

    @staticmethod
    def _next_macro_param(next_macro):
        # NEXT_MACRO may itself contain a complete command with parameters.
        # Quote it every time it is forwarded through another extended G-Code
        # command so shlex does not promote nested parameters to the outer one.
        return "NEXT_MACRO=%s" % shlex.quote(next_macro or '')

    def _get_all_states(self):
        states = {}
        active_nozzles = self._get_active_nozzles()
        for i in range(1, NUM_NOZZLES + 1):
            if active_nozzles[i] == 0:
                states[i] = 1
            else:
                states[i] = self.sensor_states.get(i, 0)
        return states

    def _compute_logical_state(self, current_states=None):
        if current_states is None:
            current_states = self._get_all_states()
        empty_slots = [i for i, state in current_states.items() if state == 0]
        if len(empty_slots) == 1 and self._get_sensor_state('lock') == 1:
            return True, empty_slots[0], None
        else:
            return False, -1, None

    def _check_grab_success(self, target_id):
        slot_val = self._get_sensor_state(target_id)
        slot_ok = slot_val == 0
        lock_ok = self._get_sensor_state('lock') == 1
        is_printing = self._is_actually_printing()
        filament_ok = True
        if is_printing:
            filament_ok = self._get_filament_sensor_state('nozzle_filament_1')
        return slot_ok and lock_ok and filament_ok

    def _finish_grab_success(self, gcmd, target_id, is_printing, next_macro):
        self.state = STATE_IDLE
        y300 = "G90\nG1 Y300.0 F18000\nM400"
        if next_macro:
            self.gcode.run_script_from_command(y300 + "\n" + next_macro)
        else:
            self.gcode.run_script_from_command(y300)

    def get_status(self, eventtime):
        lock_state = self._get_sensor_state('lock')
        current_states = self._get_all_states()
        self.has_nozzle_attached, self.current_nozzle_id, _ = self._compute_logical_state(current_states)
        res = {
            'has_nozzle_attached': self.has_nozzle_attached,
            'current_nozzle_id': self.current_nozzle_id,
            'plan_place_old': self.plan_place_old,
            'plan_grab_target': self.plan_grab_target,
            'plan_target_id': self.plan_target_id,
            'lock_status': 'OPEN' if lock_state == 0 else 'LOCKED',
            'system_state': self.state
        }
        for i in range(1, NUM_NOZZLES + 1):
            res['nozzle_%d_state' % i] = current_states[i]
        return res

    def _update_and_check_status(self, gcmd=None):
        if self.state == STATE_FAULT:
            if gcmd:
                is_busy = self._is_printer_busy()
                if is_busy:
                    self._respond_prompt("System in FAULT state, operation blocked")
                    self.gcode.run_script_from_command(
                        self._build_pause_with_y300())
                else:
                    gcmd.respond_info("System in FAULT state, operation blocked")
            return False
        has_nozzle, current_id, err_code = self._compute_logical_state()
        self.has_nozzle_attached = has_nozzle
        self.current_nozzle_id = current_id
        if err_code:
            msg = ERROR_MSGS.get(err_code, "Unknown error")
            logging.error("E%d: %s", err_code, msg)
            if gcmd:
                is_busy = self._is_printer_busy()
                self._handle_error_state(gcmd, err_code, is_critical=is_busy, enter_fault=is_busy, fault_code=err_code)
            else:
                self._respond_prompt("E%d %s" % (err_code, msg))
            return False
        return True

    def cmd_NOZZLE_RESET_FAULT(self, gcmd):
        sv = self.printer.lookup_object('save_variables', None)
        if not sv:
            return
        current_vars = sv.get_status(None).get('variables', {})
        fault_code = int(current_vars.get('nozzle_changer_fault_code', 0))
        fault_target = int(current_vars.get('nozzle_changer_fault_target', 0))
        fault_origin_target = int(current_vars.get('nozzle_changer_fault_origin_target', 0))
        if fault_code == 0:
            return
        if fault_code == ERR_MULTIPLE_DROPPED:
            self.cmd_NOZZLE_CLEAR_FAULT(gcmd)
            return
        current_states = self._get_all_states()
        empty_slots = [i for i, state in current_states.items() if state == 0]
        if len(empty_slots) > 1:
            self._respond_prompt("Multiple hotends dropped, please put hotend back first: T%s" % ", T".join(str(s) for s in empty_slots))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_code", "VALUE": ERR_MULTIPLE_DROPPED}))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_target", "VALUE": empty_slots[0]}))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_origin_target", "VALUE": len(empty_slots)}))
            self.state = STATE_FAULT
            self.plan_target_id = empty_slots[0]
            return
        sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": "nozzle_changer_fault_code", "VALUE": 0}))
        sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": "nozzle_changer_fault_target", "VALUE": 0}))
        sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": "nozzle_changer_fault_origin_target", "VALUE": 0}))
        self.state = STATE_IDLE
        self.has_nozzle_attached, self.current_nozzle_id, _ = self._compute_logical_state()
        gcmd.respond_info("NOZZLE_RESET_FAULT: fault cleared, state=IDLE")

    def cmd_NOZZLE_CLEAR_FAULT(self, gcmd):
        sv = self.printer.lookup_object('save_variables', None)
        if not sv:
            return
        force = gcmd.get_int('FORCE', 0)
        if force:
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_code", "VALUE": 0}))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_target", "VALUE": 0}))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_origin_target", "VALUE": 0}))
            self.state = STATE_IDLE
            self.plan_place_old = False
            self.plan_grab_target = False
            self.plan_target_id = -1
            self.has_nozzle_attached, self.current_nozzle_id, _ = self._compute_logical_state()
            gcmd.respond_info("Nozzle changer fully reset (FORCE, all state cleared)")
            return
        current_vars = sv.get_status(None).get('variables', {})
        fault_code = int(current_vars.get('nozzle_changer_fault_code', 0))
        if fault_code == ERR_MULTIPLE_DROPPED:
            current_states = self._get_all_states()
            has_nozzle, current_id, _ = self._compute_logical_state(current_states)
            empty_slots = [i for i, state in current_states.items() if state == 0]
            if not has_nozzle:
                if len(empty_slots) > 1:
                    self._respond_prompt("Multiple hotends still dropped, please put hotend back first: T%s" % ", T".join(str(s) for s in empty_slots))
                else:
                    self._respond_prompt("Nozzle state abnormal, expected nozzle T%d on hotend but slot is occupied" % current_id if current_id > 0 else "No empty slot, system state abnormal")
                return
            if current_id <= 0:
                self._respond_prompt("Nozzle state abnormal, please check the system")
                return
        sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": "nozzle_changer_fault_code", "VALUE": 0}))
        sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": "nozzle_changer_fault_target", "VALUE": 0}))
        sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": "nozzle_changer_fault_origin_target", "VALUE": 0}))
        self.state = STATE_IDLE
        gcmd.respond_info("Nozzle changer fault cleared successfully")

    def cmd_NOZZLE_SET_FAULT(self, gcmd):
        code = gcmd.get_int('CODE', minval=1, maxval=3)
        target = gcmd.get_int('TARGET', minval=1, maxval=NUM_NOZZLES)
        origin = gcmd.get_int('ORIGIN', target)
        self.state = STATE_FAULT
        self.plan_target_id = target
        sv = self.printer.lookup_object('save_variables', None)
        if sv:
            save_code = code
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_code", "VALUE": save_code}))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_target", "VALUE": target}))
            sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                {"VARIABLE": "nozzle_changer_fault_origin_target", "VALUE": origin}))
        gcmd.respond_info("NOZZLE_SET_FAULT: state=FAULT code=%d target=T%d origin=T%d" % (code, target, origin))

    def cmd_NOZZLE_PLAN(self, gcmd):
        if self.state == STATE_FAULT:
            gcmd.respond_info("Nozzle changer in FAULT state - run NOZZLE_RESET_FAULT first")
            return
        target_id = gcmd.get_int('TARGET', minval=1, maxval=NUM_NOZZLES)
        if not self._update_and_check_status(gcmd):
            self.plan_target_id = target_id
            self.plan_grab_target = False
            self.plan_place_old = False
            return
        self.plan_target_id = target_id
        self.plan_place_old = False
        self.plan_grab_target = False
        if self.has_nozzle_attached:
            if self.current_nozzle_id != target_id:
                self.plan_place_old = True
                self.plan_grab_target = True
                self.state = STATE_READY
            else:
                if self._is_actually_printing() and not self._check_grab_success(target_id):
                    gcmd.respond_info(
                        "NOZZLE_PLAN T%d: nozzle inferred on hotend but grab success condition not met, will PLACE+GRAB" % target_id)
                    self.plan_place_old = True
                    self.plan_grab_target = True
                    self.state = STATE_READY
                else:
                    self.state = STATE_IDLE
        else:
            self.plan_grab_target = True
            self.state = STATE_READY

    def cmd_QUERY_NOZZLE_STATUS(self, gcmd):
        self._update_and_check_status(gcmd)
        lock_state = self._get_sensor_state('lock')
        status_msg = "State:%s Attached:%s(ID:%d) Lock:%s(AC:%d)" % (
            self.state, self.has_nozzle_attached, self.current_nozzle_id,
            'OPEN' if lock_state == 0 else 'LOCKED', lock_state)
        for i in range(1, NUM_NOZZLES + 1):
            state = self._get_sensor_state(i)
            status_msg += " S%d:%d" % (i, state)
        gcmd.respond_info(status_msg)

    def _build_pause_with_y300(self):
        toolhead = self.printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        try:
            active_extruder = toolhead.get_extruder().get_name()
        except Exception:
            active_extruder = ''
        current_guard = ''
        if active_extruder == 'flexible_extruder':
            current_guard = (
                "_SET_NOZZLE_CHANGE_EXTRUDER_CURRENT CURRENT=1.35\n"
                "G91\nG1 E3.5 F300\nG90\nM400\n"
                "_SET_NOZZLE_CHANGE_EXTRUDER_CURRENT\n")
        if pos[1] > 300.0:
            return current_guard + "G90\nG1 Y300.0 F18000\nPAUSE"
        return current_guard + "PAUSE"

    def _is_actually_printing(self):
        now = self.printer.get_reactor().monotonic()
        try:
            print_stats = self.printer.lookup_object('print_stats', None)
            if print_stats is not None:
                return print_stats.get_status(now).get('state', '') == 'printing'
        except Exception:
            pass
        try:
            idle_timeout = self.printer.lookup_object("idle_timeout")
            return idle_timeout.get_status(now)["state"] == "Printing"
        except Exception:
            return False

    def _is_printer_busy(self):
        try:
            now = self.printer.get_reactor().monotonic()
            print_stats = self.printer.lookup_object('print_stats', None)
            if print_stats is not None:
                return print_stats.get_status(now).get('state', '') in ('printing', 'paused')
        except Exception:
            pass
        return False

    def _get_print_state(self):
        try:
            print_stats = self.printer.lookup_object('print_stats', None)
            if print_stats is not None:
                now = self.printer.get_reactor().monotonic()
                return print_stats.get_status(now).get('state', '')
        except Exception:
            pass
        return ''

    def _handle_ready(self):
        self._prev_print_state = self._get_print_state()
        reactor = self.printer.get_reactor()
        self._home_count_timer = reactor.register_timer(
            self._check_print_state_timer, reactor.monotonic() + 2.0)

    def _check_print_state_timer(self, eventtime):
        cur_state = self._get_print_state()
        if self._prev_print_state == 'printing' and cur_state != 'printing':
            self._report_and_clear_home_counts()
        self._prev_print_state = cur_state
        return eventtime + 2.0

    def _increment_home_count(self, mode):
        if self._is_actually_printing():
            if mode == 'grab':
                self.grab_home_count += 1
            elif mode == 'place':
                self.place_home_count += 1
            self.total_home_count += 1

    def _report_and_clear_home_counts(self):
        total = self.total_home_count
        if total > 0:
            msg = "Nozzle Change SAFE_HOME Stats: GRAB=%d PLACE=%d TOTAL=%d" % (
                self.grab_home_count, self.place_home_count, total)
            self.gcode.respond_info(msg)
            self.grab_home_count = 0
            self.place_home_count = 0
            self.total_home_count = 0

    def _handle_error_state(self, gcmd, error_code, is_critical=True, enter_fault=False, fault_code=0, fault_target=0, fault_origin_target=0, custom_msg=None):
        self._restore_toolchange_speed()
        if self.state == STATE_FAULT and enter_fault:
            gcmd.respond_info("System already in FAULT state, skipping error handling")
            return
        if enter_fault:
            self.state = STATE_FAULT
            if fault_target > 0:
                self.plan_target_id = fault_target
        is_busy = self._is_printer_busy()
        if custom_msg:
            err_msg = custom_msg
        else:
            err_msg = ERROR_MSGS.get(error_code, "")
            if fault_target > 0:
                err_msg = err_msg % fault_target
        if is_busy or enter_fault:
            sv = self.printer.lookup_object('save_variables', None)
            if sv:
                save_code = fault_code if fault_code else error_code
                sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                    {"VARIABLE": "nozzle_changer_fault_code", "VALUE": save_code}))
                sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                    {"VARIABLE": "nozzle_changer_fault_target", "VALUE": fault_target}))
                sv.cmd_SAVE_VARIABLE(self.gcode.create_gcode_command("SAVE_VARIABLE", "SAVE_VARIABLE",
                    {"VARIABLE": "nozzle_changer_fault_origin_target", "VALUE": fault_origin_target}))
        pause_macro = self._get_pause_macro()
        was_paused = bool(pause_macro is not None
                          and pause_macro.variables.get('is_paused', False))
        if is_busy:
            self._respond_prompt("E%d %s" % (error_code, err_msg))
            if not was_paused:
                self.gcode.run_script_from_command(
                    self._build_pause_with_y300())
            else:
                # PAUSE is intentionally a no-op while the custom PAUSE macro
                # is active.  Raising prevents a failed tool change invoked by
                # RESUME from falling through to RESUME_BASE.
                try:
                    self.gcode.run_script_from_command(
                        "SET_GCODE_VARIABLE MACRO=_global_var "
                        "VARIABLE=continuation_shooting VALUE=False")
                except Exception:
                    pass
                raise gcmd.error("E%d %s; resume aborted" %
                                 (error_code, err_msg))
        else:
            self._respond_prompt("E%d %s" % (error_code, err_msg))

    def _check_all_slots_occupied(self, gcmd, target_id, retry_num, next_macro):
        states = self._get_all_states()
        empty_slots = [i for i, state in states.items() if state == 0]
        if not empty_slots:
            return True
        if len(empty_slots) == 1:
            stray_id = empty_slots[0]
            self._place_stray_then_regrab(gcmd, target_id, stray_id, retry_num, next_macro)
            return False
        state_str = " ".join("S%d:%d" % (i, states[i]) for i in range(1, NUM_NOZZLES + 1))
        msg = "TOGGLE blocked: multiple slots empty (%s)" % state_str
        self._respond_prompt(msg)
        self._handle_error_state(gcmd, ERR_MULTIPLE_DROPPED, is_critical=True, enter_fault=True,
                                 fault_code=ERR_MULTIPLE_DROPPED, fault_target=target_id,
                                 fault_origin_target=target_id, custom_msg=msg)
        return False

    def cmd_NOZZLE_LOCK_STEPS(self, gcmd):
        mode = gcmd.get('MODE').strip().lower()
        if mode not in ('lock', 'unlock'):
            self._restore_toolchange_speed()
            raise gcmd.error("NOZZLE_LOCK_STEPS: MODE must be lock or unlock")
        self.gcode.run_script_from_command(
            "_PREPARE_NOZZLE_CHANGE_MOTION")
        max_steps = gcmd.get_int('MAX', LOCK_STEP_MAX, minval=1, maxval=50)
        verbose = gcmd.get_int('VERBOSE', 0, minval=0, maxval=1)
        want_locked = 1 if mode == 'lock' else 0
        sign = '' if mode == 'lock' else '-'
        step_script = "G91\nG1 E%s%.4g F%d\nG90\nM400" % (
            sign, LOCK_STEP_MM, LOCK_STEP_FEED)
        acted = 0
        for _ in range(max_steps):
            if self._get_sensor_state('lock') == want_locked:
                break
            self.gcode.run_script_from_command(step_script)
            acted += 1
        lock_state = self._get_sensor_state('lock')
        logging.debug("NOZZLE_LOCK_STEPS MODE=%s lock=%d acted=%d/%d",
                      mode, lock_state, acted, max_steps)
        if verbose:
            gcmd.respond_info("NOZZLE_LOCK_STEPS MODE=%s acted=%d/%d lock=%d"
                              % (mode, acted, max_steps, lock_state))

    def cmd_NOZZLE_GRAB(self, gcmd):
        target_id = gcmd.get_int('TARGET_ID', minval=1, maxval=NUM_NOZZLES)
        phase = gcmd.get_int('PHASE', 0)
        retry_num = gcmd.get_int('RETRY_NUM', 0)
        last_attempt = gcmd.get_int('LAST_ATTEMPT', 0)
        next_macro = gcmd.get('NEXT_MACRO', '')
        if self.state == STATE_FAULT:
            gcmd.respond_info("NOZZLE_GRAB T%d: system is FAULT, skipping" % target_id)
            return
        self._update_and_check_status(gcmd)

        if phase == 0:
            if retry_num == 0 and self._get_sensor_state(target_id) == 0:
                self._respond_prompt("GRAB T%d: slot already empty, cannot grab" % target_id)
                if self._is_printer_busy():
                    self._handle_error_state(gcmd, ERR_GRAB_FAILED, is_critical=False, enter_fault=True,
                                             fault_code=ERR_GRAB_FAILED, fault_target=target_id,
                                             fault_origin_target=target_id,
                                             custom_msg="GRAB T%d: slot already empty, cannot grab" % target_id)
                return
            if self._get_sensor_state(target_id) == 0:
                self._place_then_regrab(gcmd, target_id, retry_num, next_macro)
                return
            if not self._check_all_slots_occupied(
                    gcmd, target_id, retry_num, next_macro):
                return
            nxt = "NOZZLE_GRAB PHASE=4 TARGET_ID=%d RETRY_NUM=%d %s" % (
                target_id, retry_num, self._next_macro_param(next_macro))
            if self._get_sensor_state('lock') == 0:
                self.gcode.run_script_from_command(nxt)
            else:
                self.gcode.run_script_from_command(
                    "_TOGGLE_SWITCH_ONCE\n" +
                    "NOZZLE_GRAB PHASE=1 TARGET_ID=%d RETRY_NUM=%d %s" % (
                        target_id, retry_num, self._next_macro_param(next_macro)))

        elif phase in (1, 2, 3):
            if self._get_sensor_state(target_id) == 0:
                self._place_then_regrab(gcmd, target_id, retry_num, next_macro)
                return
            if not self._check_all_slots_occupied(
                    gcmd, target_id, retry_num, next_macro):
                return
            if self._get_sensor_state('lock') == 0:
                self.gcode.run_script_from_command(
                    "NOZZLE_GRAB PHASE=4 TARGET_ID=%d RETRY_NUM=%d %s" % (
                        target_id, retry_num, self._next_macro_param(next_macro)))
            elif phase >= 3:
                self._grab_fault(gcmd, target_id)
            else:
                self._increment_home_count('grab')
                self.gcode.run_script_from_command(
                    "SAFE_XY_HOME MODE=grab\n"
                    "M400\nACTIVATE_EXTRUDER EXTRUDER=flexible_extruder\n"
                    "SET_DUAL_CARRIAGE CARRIAGE=1")
                if self._get_sensor_state(target_id) == 0:
                    self._place_then_regrab(gcmd, target_id, retry_num, next_macro)
                    return
                if self._get_sensor_state('lock') == 1:
                    self.gcode.run_script_from_command("_TOGGLE_SWITCH_ONCE")
                self.gcode.run_script_from_command(
                    "NOZZLE_GRAB PHASE=%d TARGET_ID=%d RETRY_NUM=%d %s"
                    % (phase + 1, target_id, retry_num,
                       self._next_macro_param(next_macro)))

        elif phase == 4:
            self.gcode.run_script_from_command(
                "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                "_GRAB_NOZZLE NOZZLE_N=%d\nM400\n"
                "NOZZLE_GRAB PHASE=5 TARGET_ID=%d RETRY_NUM=%d %s"
                % (target_id, target_id, retry_num,
                   self._next_macro_param(next_macro)))

        elif phase == 5:
            slot_val = self._get_sensor_state(target_id)
            lock_val = self._get_sensor_state('lock')
            is_printing = self._is_actually_printing()
            filament_ok = True
            if is_printing:
                filament_ok = self._get_filament_sensor_state('nozzle_filament_1')
            success = slot_val == 0 and lock_val == 1 and filament_ok
            if success:
                self._finish_grab_success(gcmd, target_id, is_printing, next_macro)
            else:
                fail_reasons = []
                if slot_val != 0:
                    fail_reasons.append("slot%d=%d(need 0)" % (target_id, slot_val))
                if lock_val != 1:
                    fail_reasons.append("lock=%d(need 1)" % lock_val)
                if not filament_ok:
                    fail_reasons.append("filament=NOT_DETECTED")
                gcmd.respond_info("GRAB T%d verify FAILED: %s (slot=%d lock=%d%s)" % (
                    target_id, ", ".join(fail_reasons), slot_val, lock_val,
                    " filament=%s" % ("YES" if filament_ok else "NO") if is_printing else ""))
                self._grab_retry(gcmd, target_id, retry_num, next_macro, slot_val, filament_ok)

        elif phase == 6:
            slot_val = self._get_sensor_state(target_id)
            lock_val = self._get_sensor_state('lock')
            is_printing = self._is_actually_printing()
            if slot_val == 0:
                if lock_val == 1:
                    filament_ok = True
                    if is_printing:
                        filament_ok = self._get_filament_sensor_state('nozzle_filament_1')
                    if filament_ok:
                        self._finish_grab_success(gcmd, target_id, is_printing, next_macro)
                    else:
                        gcmd.respond_info("GRAB T%d retry: slot empty but not verified, place back then re-grab" % target_id)
                        grab_chain = ("NOZZLE_GRAB PHASE=0 TARGET_ID=%d RETRY_NUM=%d %s") % (
                            target_id, retry_num,
                            self._next_macro_param(next_macro))
                        self.gcode.run_script_from_command(
                            "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                            "_PLACE_NOZZLE_RETRY NOZZLE_N=%d\nM400\n"
                            "NOZZLE_PLACE PHASE=1 PLACE_ID=%d RETRY_NUM=0 PURGE_STEP=0 %s"
                            % (target_id, target_id,
                               self._next_macro_param(grab_chain)))
                else:
                    gcmd.respond_info("GRAB T%d retry (slot=%d lock=%d need 1) -> re-grab directly" % (
                        target_id, slot_val, lock_val))
                    self.gcode.run_script_from_command(
                        "NOZZLE_GRAB PHASE=0 TARGET_ID=%d RETRY_NUM=%d %s"
                        % (target_id, retry_num,
                           self._next_macro_param(next_macro)))
            else:
                gcmd.respond_info("GRAB T%d retry (slot=%d) -> re-grab directly" % (target_id, slot_val))
                self.gcode.run_script_from_command(
                    "NOZZLE_GRAB PHASE=0 TARGET_ID=%d RETRY_NUM=%d %s"
                    % (target_id, retry_num,
                       self._next_macro_param(next_macro)))

    def _place_then_regrab(self, gcmd, target_id, retry_num, next_macro):
        new_retry = retry_num + 1
        if new_retry >= self.max_retries:
            self._grab_fault(gcmd, target_id)
            return
        gcmd.respond_info("GRAB T%d retry %d/%d: slot empty, place back then re-grab" % (
            target_id, new_retry, self.max_retries))
        self._increment_home_count('grab')
        regrab = "_NOZZLE_REGRAB TARGET_ID=%d RETRY_NUM=%d %s" % (
            target_id, new_retry, self._next_macro_param(next_macro))
        self.gcode.run_script_from_command(
            "_PREPARE_NOZZLE_CHANGE_MOTION\n"
            "_PLACE_NOZZLE_RETRY NOZZLE_N=%d\nM400\n"
            "NOZZLE_PLACE PHASE=1 PLACE_ID=%d RETRY_NUM=0 PURGE_STEP=0 "
            "%s"
            % (target_id, target_id, self._next_macro_param(regrab)))

    def _place_stray_then_regrab(self, gcmd, target_id, stray_id, retry_num, next_macro):
        gcmd.respond_info(
            "GRAB T%d: slot%d empty (stray nozzle on hotend), place back T%d then re-grab"
            % (target_id, stray_id, stray_id))
        self._increment_home_count('grab')
        regrab = "_NOZZLE_REGRAB TARGET_ID=%d RETRY_NUM=%d %s" % (
            target_id, retry_num, self._next_macro_param(next_macro))
        self.gcode.run_script_from_command(
            "_PREPARE_NOZZLE_CHANGE_MOTION\n"
            "_PLACE_NOZZLE_RETRY NOZZLE_N=%d\nM400\n"
            "NOZZLE_PLACE PHASE=1 PLACE_ID=%d RETRY_NUM=0 PURGE_STEP=0 "
            "%s"
            % (stray_id, stray_id, self._next_macro_param(regrab)))

    def _grab_retry(self, gcmd, target_id, retry_num, next_macro, slot_val, filament_ok):
        new_retry = retry_num + 1
        if new_retry >= self.max_retries:
            if slot_val == 0 and not filament_ok:
                gcmd.respond_info("Filament not detected for T%d, please insert filament and resume" % target_id)
                self._handle_error_state(gcmd, ERR_GRAB_FAILED, is_critical=False, enter_fault=True,
                                         fault_code=ERR_GRAB_FAILED, fault_target=target_id,
                                         fault_origin_target=target_id,
                                         custom_msg="Filament not detected for T%d, please insert filament and resume" % target_id)
            else:
                self._grab_fault(gcmd, target_id)
            return

        gcmd.respond_info("GRAB T%d retry %d/%d (slot=%d) -> SAFE_XY_HOME, re-check slot" % (
            target_id, new_retry, self.max_retries, slot_val))
        self._increment_home_count('grab')
        self.gcode.run_script_from_command(
            ("SAFE_XY_HOME MODE=grab\nM400\nACTIVATE_EXTRUDER EXTRUDER=flexible_extruder\n"
             "SET_DUAL_CARRIAGE CARRIAGE=1\n"
             "NOZZLE_GRAB PHASE=6 TARGET_ID=%d RETRY_NUM=%d %s")
            % (target_id, new_retry, self._next_macro_param(next_macro)))

    def _grab_fault(self, gcmd, target_id):
        is_busy = self._is_printer_busy()
        if is_busy:
            self._handle_error_state(gcmd, ERR_GRAB_FAILED, is_critical=False, enter_fault=True,
                                     fault_code=ERR_GRAB_FAILED, fault_target=target_id, fault_origin_target=target_id)
        else:
            self.gcode.run_script_from_command(
                "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                "G90\nG1 Y300.0 F18000\nM400\nG1 X370.0 F18000\nM400")
            self._restore_toolchange_speed()
            raise self.printer.command_error(
                "E%d GRAB T%d failed: no retries left, tool change aborted" % (ERR_GRAB_FAILED, target_id))

    def cmd_NOZZLE_PLACE(self, gcmd):
        place_id = gcmd.get_int('PLACE_ID', minval=1, maxval=NUM_NOZZLES)
        phase = gcmd.get_int('PHASE', 0)
        retry_num = gcmd.get_int('RETRY_NUM', 0)
        purge_step = gcmd.get_int('PURGE_STEP', 0)
        next_macro = gcmd.get('NEXT_MACRO', '')
        if self.state == STATE_FAULT:
            gcmd.respond_info("NOZZLE_PLACE T%d: system is FAULT, skipping" % place_id)
            return
        self._update_and_check_status(gcmd)

        if phase == 0:
            states = self._get_all_states()
            empty_slots_num = sum(1 for s in states.values() if s == 0)
            if empty_slots_num == 0:
                self.current_nozzle_id = -1
                self.has_nozzle_attached = False
                if self._get_sensor_state('lock') == 1:
                    self.gcode.run_script_from_command("_TOGGLE_SWITCH_ONCE")
                if self._get_sensor_state('lock') != 0:
                    self._handle_error_state(
                        gcmd, ERR_PLACE_FAILED, is_critical=False,
                        enter_fault=True, fault_code=ERR_PLACE_FAILED,
                        fault_target=(self.plan_target_id
                                      if self.plan_target_id > 0 else place_id),
                        fault_origin_target=place_id,
                        custom_msg=("PLACE T%d: all slots full but nozzle "
                                    "lock did not open" % place_id))
                    return
                self.state = STATE_IDLE
                gcmd.respond_info("PLACE T%d: all slots full, no nozzle on hotend, direct place success" % place_id)
                y300 = "G90\nG1 Y300.0 F18000\nM400"
                if next_macro:
                    self.gcode.run_script_from_command(y300 + "\n" + next_macro)
                else:
                    self.gcode.run_script_from_command(y300)
                return
            if retry_num == 0 and self._get_sensor_state(place_id) == 1:
                self._respond_prompt("PLACE T%d: slot already occupied, cannot place" % place_id)
                if self._is_printer_busy():
                    self._handle_error_state(gcmd, ERR_PLACE_FAILED, is_critical=False, enter_fault=True,
                                             fault_code=ERR_PLACE_FAILED,
                                             fault_target=self.plan_target_id if self.plan_target_id > 0 else place_id,
                                             fault_origin_target=place_id,
                                             custom_msg="PLACE T%d: slot already occupied, cannot place" % place_id)
                return
            if self.current_nozzle_id <= 0:
                self._respond_prompt("PLACE T%d: no reliably attached nozzle, cannot place" % place_id)
                if self._is_printer_busy():
                    self._handle_error_state(gcmd, ERR_MULTIPLE_DROPPED, is_critical=False, enter_fault=True,
                                             fault_code=ERR_MULTIPLE_DROPPED,
                                             fault_target=self.plan_target_id if self.plan_target_id > 0 else place_id,
                                             fault_origin_target=place_id,
                                             custom_msg="PLACE T%d: no reliably attached nozzle, cannot place" % place_id)
                return
            self.gcode.run_script_from_command(
                "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                "_PLACE_NOZZLE NOZZLE_N=%d\nM400\n"
                "NOZZLE_PLACE PHASE=1 PLACE_ID=%d RETRY_NUM=%d PURGE_STEP=0 %s"
                % (place_id, place_id, retry_num,
                   self._next_macro_param(next_macro)))

        elif phase == 1:
            slot_val = self._get_sensor_state(place_id)
            lock_val = self._get_sensor_state('lock')
            slot_ok = slot_val == 1
            lock_ok = lock_val == 0
            success = slot_ok and lock_ok
            if success:
                self.state = STATE_IDLE
                y300 = "G90\nG1 Y300.0 F18000\nM400"
                if next_macro:
                    self.gcode.run_script_from_command(y300 + "\n" + next_macro)
                else:
                    self.gcode.run_script_from_command(y300)
            else:
                fail_reasons = []
                if not slot_ok:
                    fail_reasons.append("slot%d=%d(need 1)" % (place_id, slot_val))
                if not lock_ok:
                    fail_reasons.append("lock=%d(need 0)" % lock_val)
                gcmd.respond_info("PLACE T%d verify FAILED: %s (slot=%d lock=%d) -> Phase2 purge=%d" % (
                    place_id, ", ".join(fail_reasons), slot_val, lock_val, purge_step))
                self.gcode.run_script_from_command(
                    "NOZZLE_PLACE PHASE=2 PLACE_ID=%d RETRY_NUM=%d PURGE_STEP=%d %s"
                    % (place_id, retry_num, purge_step,
                       self._next_macro_param(next_macro)))

        elif phase == 2:
            if purge_step >= 3:
                gcmd.respond_info("PLACE T%d: 3 purges exhausted -> Phase3 SAFE_XY_HOME" % place_id)
                self.gcode.run_script_from_command(
                    "NOZZLE_PLACE PHASE=3 PLACE_ID=%d RETRY_NUM=%d PURGE_STEP=0 %s"
                    % (place_id, retry_num,
                       self._next_macro_param(next_macro)))
            else:
                gcmd.respond_info("PLACE T%d purge %d/3 -> re-verify" % (place_id, purge_step + 1))
                self.gcode.run_script_from_command(
                    "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                    "_PLACE_NOZZLE_PURGE NOZZLE_N=%d\nM400\n"
                    "NOZZLE_PLACE PHASE=1 PLACE_ID=%d RETRY_NUM=%d PURGE_STEP=%d %s"
                    % (place_id, place_id, retry_num, purge_step + 1,
                       self._next_macro_param(next_macro)))

        elif phase == 3:
           
            new_retry = retry_num + 1
            if new_retry >= self.place_max_retries:
                gcmd.respond_info("PLACE T%d: ALL RETRIES exhausted -> FAULT" % place_id)
                self._place_fault_handler(gcmd, place_id)
                return
            gcmd.respond_info("PLACE T%d retry %d/%d: SAFE_XY_HOME -> re-place" % (
                place_id, new_retry, self.place_max_retries))
            self._increment_home_count('place')
            self.gcode.run_script_from_command(
                "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                "G90\nG1 Y357.25 F1200\nM400\n"
                "_SET_NOZZLE_CHANGE_EXTRUDER_CURRENT CURRENT=1.35\n"
                "G91\nG1 E3.5 F300\nG90\nM400\n"
                "_SET_NOZZLE_CHANGE_EXTRUDER_CURRENT\n"
                "SAFE_XY_HOME MODE=place\nM400\nACTIVATE_EXTRUDER EXTRUDER=flexible_extruder\n"
                "SET_DUAL_CARRIAGE CARRIAGE=1\n"
                "NOZZLE_PLACE PHASE=0 PLACE_ID=%d RETRY_NUM=%d PURGE_STEP=0 %s"
                % (place_id, new_retry,
                   self._next_macro_param(next_macro)))

    def _place_fault_handler(self, gcmd, place_id):
        is_busy = self._is_printer_busy()
        if is_busy:
            self._handle_error_state(gcmd, ERR_PLACE_FAILED, is_critical=False, enter_fault=True,
                                     fault_code=ERR_PLACE_FAILED,
                                     fault_target=self.plan_target_id if self.plan_target_id > 0 else place_id,
                                     fault_origin_target=place_id,
                                     custom_msg="Failed to place nozzle T%d after retries" % place_id)
        else:
            self.gcode.run_script_from_command(
                "_PREPARE_NOZZLE_CHANGE_MOTION\n"
                "G90\nG1 Y300.0 F18000\nM400\nG1 X370.0 F18000\nM400")
            self._restore_toolchange_speed()
            raise self.printer.command_error(
                "E%d PLACE T%d failed: no retries left, tool change aborted" % (ERR_PLACE_FAILED, place_id))

    def cmd_NC_RESTORE_AXIS_LIMIT(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        y_pos = pos[1]
        if y_pos > 305:
            return
        self.gcode.run_script_from_command("RESTORE_AXIS_LIMIT")

def load_config(config):
    return NozzleChanger(config)
