# Support for reading frequency samples from ldc1612
#
# Copyright (C) 2024-2025 Sovol3d <info@sovol3d.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import random
import re
from . import probe, probe_eddy_current, manual_probe
import math
import configparser

class ZoffsetCalibration:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.config = config
        base_endstop_x, base_endstop_y = config.getfloatlist("endstop_xy_position", count=2)
        base_center_x, base_center_y = config.getfloatlist("center_xy_position", count=2)      
        self.endstop_x_pos = base_endstop_x + random.uniform(-10, 10)
        self.endstop_y_pos = base_endstop_y + random.uniform(-10, 10)
        self.center_x_pos = base_center_x + random.uniform(-10, 10)
        self.center_y_pos = base_center_y + random.uniform(-10, 10)
        self.z_hop = config.getfloat("z_hop", default=2.0)
        self.z_hop_speed = config.getfloat('z_hop_speed', 5., above=0.)
        self.probe_calibration_retries = config.getint(
            'probe_calibration_retries', 1, minval=0, maxval=3)
        self.probe_retry_lift = config.getfloat(
            'probe_retry_lift', 10., above=0.)
        self.zconfig = config.getsection('stepper_z')
        self.endstop_pin = self.zconfig.get('endstop_pin')
        self.speed = config.getfloat('speed', 180.0, above=0.)
        self.base_internal_endstop_offset = config.getfloat('internal_endstop_offset', -0.18)
        self.temp_comp_max_delta = 0.08
        self.temp_comp_start_temp = 60.0
        self.temp_comp_end_temp = 100.0

        self.gcode = self.printer.lookup_object('gcode')
        self.gcode_move = self.printer.lookup_object('gcode_move')
        self.gcode.register_command("Z_OFFSET_CALIBRATION", self.cmd_Z_OFFSET_CALIBRATION, desc=self.cmd_Z_OFFSET_CALIBRATION_help)
        self.last_toolhead_pos = self.last_kinematics_pos = None
        self.non_contact_probe_name = config.get('non_contact_probe', None)
        self.contact_probe_name = config.get('contact_probe', None)
        contact_probe = self.printer.lookup_object(self.contact_probe_name)
        self.x_offset, self.y_offset, self.z_offset = contact_probe.get_offsets()       
        if self.x_offset == 0 and self.y_offset == 0:
            raise config.error("ZoffsetCalibration: Check the x and y offset from [%s] - "
                               "it seems both are 0 and the Probe can't be at the same position as the nozzle :-)" 
                               % self.contact_probe_name)
    def _call_macro(self, macro):
        self.gcode.run_script_from_command(macro)
    def _get_temp_compensated_offset(self, bed_temp):
        if bed_temp <= self.temp_comp_start_temp:
            return self.base_internal_endstop_offset
        elif bed_temp >= self.temp_comp_end_temp:
            return self.base_internal_endstop_offset - self.temp_comp_max_delta
        else:
            # Linear interpolation
            ratio = (bed_temp - self.temp_comp_start_temp) / (self.temp_comp_end_temp - self.temp_comp_start_temp)
            current_delta = ratio * self.temp_comp_max_delta
            return self.base_internal_endstop_offset - current_delta

    def _is_retryable_eddy_error(self, error):
        reason = str(error)
        return any(message in reason for message in (
            "Unable to obtain probe_eddy_current sensor readings",
            "Eddy current sensor error",
            "probe_eddy_current sensor not in valid range",
            "probe_eddy_current sensor outage",
            "LDC1612 I2C bus busy or timeout error",
            "LDC1612 I2C bus error",
            "Failed calibration - incomplete sensor data",
            "Failed calibration - frequency not increasing each step",
        ))

    def _lift_after_failed_probe(self):
        # Rebase to a known, in-range logical Z before making the same 10mm
        # physical safety lift used by the previous terminal-error path.
        pos = self.toolhead.get_position()
        pos[2] = 10.0
        self.toolhead.set_position(pos)
        self.toolhead.manual_move(
            [None, None, pos[2] + self.probe_retry_lift], 5.)

    def _run_contact_probe_cycle(self, contact_probe, gcmd,
                                 z_max_position):
        # Recreate the same starting state on every attempt so a retry is
        # equivalent to issuing the calibration command again.
        pos = self.toolhead.get_position()
        pos[2] = z_max_position + 15
        self.toolhead.set_position(pos, homing_axes=('x', 'y', 'z'))
        self.set_z_offset(offset=0.)
        self.toolhead.manual_move(
            [self.endstop_x_pos, self.endstop_y_pos], self.speed)

        gcmd.respond_info("ZoffsetCalibration: Toolhead probing ...")
        zendstop_p = contact_probe.run_contact_probe(gcmd)
        pos = self.toolhead.get_position()
        pos[2] = z_max_position - self.z_hop
        self.toolhead.set_position(pos, homing_axes=('x', 'y', 'z'))

        # The initial probe plus these nine verification probes retain the
        # original ten-probe limit.
        for reprobe_cnt in range(1, 10):
            if self.z_hop:
                pos[2] = self.toolhead.get_position()[2] + self.z_hop
                if pos[2] > z_max_position:
                    pos[2] = z_max_position
                self.toolhead.manual_move([None, None, pos[2]], 5)
            gcmd.respond_info(
                "ZoffsetCalibration: Toolhead verifying the difference "
                "between before and after %d/10." % (reprobe_cnt))
            zendstop_p1 = contact_probe.run_contact_probe(gcmd)
            diff_z = abs(zendstop_p1[2] - zendstop_p[2])
            zendstop_p = zendstop_p1
            if diff_z <= 0.02:
                gcmd.respond_info(
                    "ZoffsetCalibration: Toolhead check success.")
                return True
        return False

    def cmd_Z_OFFSET_CALIBRATION(self, gcmd):
        self.toolhead = self.printer.lookup_object('toolhead')
        try:
            _non_contact_probe = self.printer.lookup_object(self.non_contact_probe_name)
            _contact_probe = self.printer.lookup_object(self.contact_probe_name)
        except:
            raise gcmd.error('ZoffsetCalibration: Failed to get object.')
        if hasattr(_non_contact_probe, 'run_non_contact_calibrate') is False:
            raise gcmd.error('ZoffsetCalibration: The [run_non_contact_calibrate] in the [non_contact_probe] object is not defined.')
        if hasattr(_contact_probe, 'run_contact_probe') is False:
            raise gcmd.error('ZoffsetCalibration: The [run_contact_probe] in the [contact_probe] object is not defined.')
        if _non_contact_probe.calibration.is_calibrated() == True and gcmd.get("METHOD", "default") == 'default':
            gcmd.respond_info("ZoffsetCalibration: Eddy data already exists")
            return
        if self.config.has_section('homing_override'):
            phoming = self.printer.lookup_object('homing_override')
        else:
            phoming = self.printer.lookup_object('homing')
        z_max_position = self.zconfig.getfloat('position_max')
        bed_temp = gcmd.get_float('BED_TEMP', default=65.0)
        extruder_temp = gcmd.get_float('EXTRUDER_TEMP', default=130.0)
        # wait for heating
        self.gcode.run_script_from_command("M190 S%.1f" % bed_temp)
        self.gcode.run_script_from_command("M109 S%.1f" % extruder_temp) 
        # Home xy
        curtime = self.printer.get_reactor().monotonic()
        current_pos = self.toolhead.get_position()
        if 'xy' not in self.toolhead.get_status(curtime)['homed_axes'] or current_pos[2] < 5:
            gcmd_G28 = self.gcode.create_gcode_command("G28", "G28", {'Y': 0, 'X': 0})
            phoming.cmd_G28(gcmd_G28)
        # Move to probe position
        gcmd.respond_info("ZoffsetCalibration: Toolhead move ...")
        attempts = self.probe_calibration_retries + 1
        for attempt in range(attempts):
            try:
                is_stable = self._run_contact_probe_cycle(
                    _contact_probe, gcmd, z_max_position)
            except self.printer.command_error as e:
                if not self._is_retryable_eddy_error(e):
                    raise
                self._lift_after_failed_probe()
                if attempt + 1 >= attempts:
                    raise
                _contact_probe.reinitialize_sensor()
                logging.warning(
                    "ZoffsetCalibration: transient eddy probe failure; "
                    "retrying calibration: %s", e)
                gcmd.respond_info(
                    "ZoffsetCalibration: Eddy probe failed (%s). "
                    "Retrying calibration..." % (e,))
                continue
            if not is_stable:
                self._lift_after_failed_probe()
                if attempt + 1 >= attempts:
                    raise gcmd.error(
                        'ZoffsetCalibration: Toolhead probe more than ten times.')
                _contact_probe.reinitialize_sensor()
                logging.warning(
                    "ZoffsetCalibration: probe stability check failed ten "
                    "times; retrying calibration")
                gcmd.respond_info(
                    "ZoffsetCalibration: Probe stability check failed ten "
                    "times. Retrying calibration...")
                continue

            final_internal_offset = self._get_temp_compensated_offset(
                bed_temp)
            try:
                _non_contact_probe.run_non_contact_calibrate(
                    gcmd, final_internal_offset, self.z_hop_speed)
                self._update_eddy_temperature_drift(
                    _non_contact_probe, gcmd)
            except self.printer.command_error as e:
                if not self._is_retryable_eddy_error(e):
                    raise
                self._lift_after_failed_probe()
                if attempt + 1 >= attempts:
                    raise
                _non_contact_probe.reinitialize_sensor()
                logging.warning(
                    "ZoffsetCalibration: transient non-contact eddy "
                    "calibration failure; restarting complete calibration: "
                    "%s", e)
                gcmd.respond_info(
                    "ZoffsetCalibration: Eddy calibration failed (%s). "
                    "Reinitializing sensor and restarting complete "
                    "calibration..." % (e,))
                continue
            break
        self.gcode.run_script_from_command("M104 S0")

    def _read_eddy_temperature_drift(self, filename):
        with open(filename, "r") as f:
            contents = f.read()

        # Accept both the raw file format and lines copied from SAVE_CONFIG.
        section_match = re.search(
            r"(?ms)^\s*(?:#\*#\s*)?\[temperature_probe\s+eddy\]\s*"
            r"(.*?)(?=^\s*(?:#\*#\s*)?\[|\Z)",
            contents)
        section = section_match.group(1) if section_match else contents
        drift_match = re.search(
            r"(?ms)^\s*(?:#\*#\s*)?drift_calibration\s*=\s*(.*?)(?="
            r"^\s*(?:#\*#\s*)?drift_calibration_min_temp\s*=|\Z)",
            section)
        if drift_match is None:
            raise ValueError("drift_calibration is missing")

        polynomials = []
        for line in drift_match.group(1).splitlines():
            line = re.sub(r"^\s*#\*#\s*", "", line).strip()
            if not line:
                continue
            match = re.match(
                r"^([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)\s*,"
                r"\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)\s*,"
                r"\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
                line)
            if match:
                polynomials.append(tuple(float(v) for v in match.groups()))

        if len(polynomials) != 9:
            raise ValueError(
                "expected 9 drift polynomials, got %d" % len(polynomials))

        min_temp_match = re.search(
            r"(?m)^\s*(?:#\*#\s*)?drift_calibration_min_temp\s*=\s*"
            r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
            section)
        min_temp = (float(min_temp_match.group(1))
                    if min_temp_match else 0.)
        return polynomials, min_temp

    def _update_eddy_temperature_drift(self, eddy_probe, gcmd):
        filename = "/home/sovol/patch/.temperature_probe"
        try:
            source_polynomials, min_temp = self._read_eddy_temperature_drift(
                filename)
            calibration = eddy_probe.calibration
            if not calibration.is_calibrated():
                raise ValueError("eddy calibration did not produce enough data")

            # EddyCalibration stores frequencies in ascending order.
            actual_min_freq = calibration.cal_freqs[0]
            actual_max_freq = calibration.cal_freqs[-1]
            source_max_freq = source_polynomials[0][0]
            source_min_freq = source_polynomials[-1][0]
            source_range = source_max_freq - source_min_freq
            actual_range = actual_max_freq - actual_min_freq
            if source_range <= 0. or actual_range <= 0.:
                raise ValueError("invalid eddy frequency range")

            scale = actual_range / source_range
            offset = actual_max_freq - scale * source_max_freq
            polynomials = [
                (scale * a + offset, b, c)
                for a, b, c in source_polynomials
            ]
            drift_comp = calibration.drift_comp
            if not hasattr(drift_comp, "apply_drift_calibration"):
                raise ValueError(
                    "eddy drift compensation cannot be updated at runtime")
            drift_comp.apply_drift_calibration(polynomials, min_temp)

            configfile = self.printer.lookup_object('configfile')
            coef_cfg = "\n" + "\n".join(
                "%.6f, %.6f, %.6f" % coefs for coefs in polynomials)
            configfile.set("temperature_probe eddy",
                           "drift_calibration", coef_cfg)
            configfile.set("temperature_probe eddy",
                           "drift_calibration_min_temp", "%.6f" % min_temp)
            gcmd.respond_info(
                "ZoffsetCalibration: Applied and staged eddy temperature "
                "drift calibration from %s "
                "(freq %.3f..%.3f -> %.3f..%.3f)."
                % (filename, source_min_freq, source_max_freq,
                   actual_min_freq, actual_max_freq))
        except (OSError, ValueError) as e:
            logging.exception("ZoffsetCalibration: failed to update eddy "
                              "temperature drift calibration")
            raise gcmd.error(
                "ZoffsetCalibration: failed to update eddy temperature "
                "drift calibration: %s" % e)
    def set_z_offset(self, offset):
        # reset pssible existing offset to zero
        gcmd_offset = self.gcode.create_gcode_command("SET_GCODE_OFFSET",
                                                      "SET_GCODE_OFFSET",
                                                      {'Z': 0})
        self.gcode_move.cmd_SET_GCODE_OFFSET(gcmd_offset)
        # set new offset
        gcmd_offset = self.gcode.create_gcode_command("SET_GCODE_OFFSET",
                                                      "SET_GCODE_OFFSET",
                                                      {'Z': offset})
        self.gcode_move.cmd_SET_GCODE_OFFSET(gcmd_offset)
    cmd_Z_OFFSET_CALIBRATION_help = "Test endstop and bed surface to calcualte g-code offset for Z"
    
def load_config(config):
    return ZoffsetCalibration(config)
