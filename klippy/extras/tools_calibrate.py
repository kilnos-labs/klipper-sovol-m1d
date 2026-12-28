# Nozzle zoffset calibration
#
# This module has been adapted from code written by Zarins <viesturz@gmail.com>
# Sourced from https://github.com/viesturz/klipper-toolchanger/blob/main/klipper/extras/tools_calibrate.py

import logging

HINT_TIMEOUT = """
If the probe did not move far enough to trigger, then
consider reducing/increasing axis minimum/maximum position so the probe can travel further.
"""

class ToolsCalibrate:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.gcode_move = self.printer.load_object(config, "gcode_move")
        self.samples = config.getint('samples', 5, minval=1)
        self.samples_tolerance = config.getfloat(
            'samples_tolerance', 0.05, minval=0.0)
        self.samples_tolerance_retries = config.getint(
            'samples_tolerance_retries', 3, minval=0)
        self.sample_retract_dist = config.getfloat(
            'sample_retract_dist', 2.0, above=0.)

        self.probe_multi_axis = PrinterProbeMultiAxis(
            config, ProbeEndstopWrapper(config, 'z'),
            samples=self.samples,
            samples_tolerance=self.samples_tolerance,
            samples_tolerance_retries=self.samples_tolerance_retries,
            sample_retract_dist=self.sample_retract_dist)

        self.probe_name = config.get('probe', 'probe')
        self.lift_speed = self.probe_multi_axis.lift_speed
        self.final_lift_z = config.getfloat('final_lift_z', 4.0)
        self.sensor_z = None
        self.last_z_result = 0.0
        self.last_probe_offset = 0.0

        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command(
            'TOOL_LOCATE_SENSOR', self.cmd_TOOL_LOCATE_SENSOR,
            desc="Locate sensor Z only")
        self.gcode.register_command(
            'TOOL_CALIBRATE_TOOL_OFFSET', self.cmd_TOOL_CALIBRATE_TOOL_OFFSET,
            desc="Calibrate Z tool offset")
        self.gcode.register_command(
            'TOOL_CALIBRATE_SAVE_TOOL_OFFSET',
            self.cmd_TOOL_CALIBRATE_SAVE_TOOL_OFFSET,
            desc="Save tool offsets")
        self.gcode.register_command(
            'TOOL_CALIBRATE_PROBE_OFFSET',
            self.cmd_TOOL_CALIBRATE_PROBE_OFFSET,
            desc="Calibrate probe Z offset")
        self.gcode.register_command(
            'TOOL_CALIBRATE_QUERY_PROBE',
            self.cmd_TOOL_CALIBRATE_QUERY_PROBE,
            desc="Query probe state")
        self.gcode.register_command(
            'TOOL_LOCATE_Z', self.cmd_TOOL_LOCATE_Z, desc="Locate Z only")

    def cmd_TOOL_LOCATE_Z(self, gcmd):
        down_pos = self.probe_multi_axis.run_probe("z-", gcmd)
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.manual_move(
            [None, None, down_pos[2] + self.final_lift_z], self.lift_speed)

    def locate_sensor_z(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        z_result = self.probe_multi_axis.run_probe("z-", gcmd)[2]
        pos[2] = z_result + self.final_lift_z
        toolhead.manual_move([None, None, pos[2]], self.lift_speed)
        toolhead.set_position(pos)
        return z_result

    def cmd_TOOL_LOCATE_SENSOR(self, gcmd):
        self.sensor_z = self.locate_sensor_z(gcmd)
        self.last_z_result = round(self.sensor_z, 3)
        self.gcode.respond_info("Sensor Z = %.3f" % self.last_z_result)

    def cmd_TOOL_CALIBRATE_TOOL_OFFSET(self, gcmd):
        if self.sensor_z is None:
            raise gcmd.error("Run TOOL_LOCATE_SENSOR first")
        current_z = self.locate_sensor_z(gcmd)
        z_offset = current_z - self.sensor_z
        self.last_z_result = round(z_offset, 3)
        self.gcode.respond_info("Tool Z offset = %.3f" % self.last_z_result)

    def cmd_TOOL_CALIBRATE_SAVE_TOOL_OFFSET(self, gcmd):
        section = gcmd.get("SECTION")
        attr = gcmd.get("ATTRIBUTE").strip()
        runtime_only = gcmd.get_int("RUNTIME_ONLY", 0) == 1
        tool = None
        if attr in ('gcode_x_offset', 'gcode_y_offset', 'gcode_z_offset'):
            tool = self.printer.lookup_object(section, default=None)
            if tool is None or not hasattr(tool, attr):
                raise gcmd.error("Tool section '%s' not found" % (section,))
        if not runtime_only:
            configfile = self.printer.lookup_object('configfile')
            configfile.set(section, attr, f"{self.last_z_result:.3f}")
        if tool is not None:
            setattr(tool, attr, float(self.last_z_result))
            toolchanger = self.printer.lookup_object(
                'toolchanger', default=None)
            if toolchanger is not None:
                toolchanger.refresh_tool_offset_transform(tool)
        action = "Updated runtime" if runtime_only else "Saved"
        self.gcode.respond_info(
            f"{action} {section} {attr} = {self.last_z_result:.3f}")

    def cmd_TOOL_CALIBRATE_PROBE_OFFSET(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        start_pos = list(toolhead.get_position())
        nozzle_z = self.probe_multi_axis.run_probe("z-", gcmd)[2]
        safe_z = nozzle_z + self.final_lift_z
        toolhead.manual_move([None, None, safe_z], self.lift_speed)
        probe = self.printer.lookup_object(self.probe_name)
        session = probe.start_probe_session(gcmd)
        try:
            session.run_probe(gcmd)
            probe_results = session.pull_probed_results()
        finally:
            session.end_probe_session()

        if not probe_results:
            raise gcmd.error("Probe did not return any results")
        probe_z = probe_results[0][2]

        z_off = probe_z - nozzle_z
        self.last_probe_offset = round(z_off, 3)
        self.last_z_result = self.last_probe_offset
        self.gcode.respond_info(
            f"Probe Z offset: {self.last_probe_offset:.3f}")

        # Restore original position
        toolhead.move(start_pos, self.probe_multi_axis.speed)
        toolhead.set_position(start_pos)

    def cmd_TOOL_CALIBRATE_QUERY_PROBE(self, gcmd):
        th = self.printer.lookup_object('toolhead')
        state = self.probe_multi_axis.mcu_probe.query_endstop(
            th.get_last_move_time())
        gcmd.respond_info("Probe: %s" % ("TRIGGERED" if state else "open"))

    def get_status(self, eventtime):
        return {
            'last_z_result': self.last_z_result,
            'sensor_z': self.sensor_z,
        }

class PrinterProbeMultiAxis:
    def __init__(self, config, mcu_probe_z, samples=5,
                 samples_tolerance=0.05, samples_tolerance_retries=3,
                 sample_retract_dist=2.0):
        self.printer = config.get_printer()
        self.mcu_probe = mcu_probe_z
        self.speed = config.getfloat('speed', 5.0, above=0.)
        self.lift_speed = config.getfloat('lift_speed', self.speed, above=0.)
        self.sample_retract_dist = sample_retract_dist
        self.samples = samples
        self.samples_tolerance = samples_tolerance
        self.samples_tolerance_retries = samples_tolerance_retries
        self.gcode = self.printer.lookup_object('gcode')

    def _probe(self, speed, max_dist=30):
        phoming = self.printer.lookup_object('homing')
        th = self.printer.lookup_object('toolhead')
        kin = th.get_kinematics().get_status(
            self.printer.get_reactor().monotonic())
        pos = th.get_position()
        pos[2] = max(pos[2] - max_dist, kin['axis_minimum'][2])
        try:
            return phoming.probing_move(self.mcu_probe, pos, speed)
        except Exception:
            raise self.printer.command_error(
                "Z probe timeout. Check axis limits. " + HINT_TIMEOUT)

    def run_probe(self, direction, gcmd, speed_ratio=1.0, max_distance=30):
        speed = self.speed * speed_ratio
        th = self.printer.lookup_object('toolhead')

        positions = []
        attempt = 0
        last_range = 0.0

        while attempt <= self.samples_tolerance_retries:
            positions = []
            for _ in range(self.samples):
                p = self._probe(speed, max_distance)
                positions.append(p[2])
                cur = th.get_position()
                cur[2] += self.sample_retract_dist
                th.manual_move(cur, self.lift_speed)

            if self.samples <= 1:
                break

            p_min = min(positions)
            p_max = max(positions)
            last_range = p_max - p_min
            if last_range <= self.samples_tolerance:
                break

            attempt += 1
            if attempt > self.samples_tolerance_retries:
                self.gcode.run_script_from_command("TURN_OFF_HEATERS")
                self.gcode.run_script_from_command("M84")
                self.gcode.run_script_from_command("_ALL_FAN_OFF")
                raise self.printer.command_error(
                    f"Probe samples exceed tolerance after "
                    f"{attempt} attempts!\n"
                    f"Range: {last_range:.3f} > Limit: "
                    f"{self.samples_tolerance:.3f}\n"
                    f"Samples: {[round(x, 3) for x in positions]}"
                )
            gcmd.respond_info(
                f"Probe samples exceed tolerance "
                f"(range {last_range:.3f} > "
                f"{self.samples_tolerance:.3f}), retry "
                f"{attempt}/{self.samples_tolerance_retries}")

        positions_sorted = sorted(positions)
        mid_idx = len(positions_sorted) // 2
        z_final = round(positions_sorted[mid_idx], 3)
        return [0, 0, z_final]

class ProbeEndstopWrapper:
    def __init__(self, config, axis):
        self.printer = config.get_printer()
        ppins = self.printer.lookup_object('pins')
        pin = config.get('pin')
        ppins.allow_multi_use_pin(pin.replace('^', '').replace('!', ''))
        pin_params = ppins.lookup_pin(pin, can_invert=True, can_pullup=True)
        self.mcu_endstop = pin_params['chip'].setup_pin('endstop', pin_params)
        self.printer.register_event_handler(
            'klippy:mcu_identify', self._handle_mcu_identify)
        self.get_mcu = self.mcu_endstop.get_mcu
        self.add_stepper = self.mcu_endstop.add_stepper
        self.get_steppers = self.mcu_endstop.get_steppers
        self.home_start = self.mcu_endstop.home_start
        self.home_wait = self.mcu_endstop.home_wait
        self.query_endstop = self.mcu_endstop.query_endstop

    def _handle_mcu_identify(self):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for s in kin.get_steppers():
            if s.is_active_axis('z'):
                self.add_stepper(s)

def load_config(config):
    return ToolsCalibrate(config)
