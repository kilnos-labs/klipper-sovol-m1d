# Runtime helpers for x-axis rotation_distance updates
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import os


SAVED_VARIABLES_PATH = "/home/sovol/printer_data/config/saved_variables.cfg"


class XRotationDistanceRuntime:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.config_primary = config.getsection('stepper_x')
        self.config_dual = config.getsection('dual_carriage')
        self.primary_config_rotation_distance = self.config_primary.getfloat(
            'rotation_distance', above=0.)
        self.dual_config_rotation_distance = self.config_dual.getfloat(
            'rotation_distance', above=0.)
        self.pending_primary_rotation_distance = None
        self.pending_dual_rotation_distance = None
        self.gcode.register_command(
            'SET_X_ROTATION_DISTANCE_RUNTIME',
            self.cmd_SET_X_ROTATION_DISTANCE_RUNTIME,
            desc=self.cmd_SET_X_ROTATION_DISTANCE_RUNTIME_help)
        self.gcode.register_command(
            'SAVE_X_ROTATION_DISTANCE_CONFIG',
            self.cmd_SAVE_X_ROTATION_DISTANCE_CONFIG,
            desc=self.cmd_SAVE_X_ROTATION_DISTANCE_CONFIG_help)
        self.gcode.register_command(
            'GET_X_ROTATION_DISTANCE_STATE',
            self.cmd_GET_X_ROTATION_DISTANCE_STATE,
            desc=self.cmd_GET_X_ROTATION_DISTANCE_STATE_help)

    def _get_requested_rotation_distances(self, gcmd):
        primary = gcmd.get_float('PRIMARY', None, above=0.)
        dual = gcmd.get_float('DUAL', None, above=0.)
        if primary is None or dual is None:
            raise gcmd.error("Both PRIMARY and DUAL must be specified")
        return primary, dual

    def _read_saved_rotation_distances(self):
        if not os.path.exists(SAVED_VARIABLES_PATH):
            raise self.printer.command_error(
                "XRotationDistanceRuntime: saved variables file not found: %s"
                % (SAVED_VARIABLES_PATH,))

        in_variables = False
        values = {}
        with open(SAVED_VARIABLES_PATH, "r", encoding="utf-8") as f:
            for raw_line in f:
                line = raw_line.strip()
                if not line or line.startswith("#") or line.startswith(";"):
                    continue
                if line.startswith("[") and line.endswith("]"):
                    in_variables = (line == "[Variables]")
                    continue
                if not in_variables or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                values[key.strip()] = value.strip()

        try:
            primary = float(values["x_rot_calc_result_primary"])
            dual = float(values["x_rot_calc_result_dual"])
        except KeyError as exc:
            raise self.printer.command_error(
                "XRotationDistanceRuntime: missing saved variable '%s' in %s"
                % (exc.args[0], SAVED_VARIABLES_PATH))
        except ValueError as exc:
            raise self.printer.command_error(
                "XRotationDistanceRuntime: invalid saved rotation_distance value: %s"
                % (str(exc),))
        if primary <= 0. or dual <= 0.:
            raise self.printer.command_error(
                "XRotationDistanceRuntime: saved rotation_distance must be positive")
        return primary, dual

    def _resolve_rotation_distances_for_runtime(self, gcmd):
        primary = gcmd.get_float('PRIMARY', None, above=0.)
        dual = gcmd.get_float('DUAL', None, above=0.)
        if primary is None and dual is None:
            store = self.printer.lookup_object("x_rot_calc_store", None)
            if (store is not None and store.primary_result is not None
                and store.dual_result is not None):
                return (float(store.primary_result), float(store.dual_result),
                        "x_rot_calc_store")
            primary, dual = self._read_saved_rotation_distances()
            return primary, dual, "saved_variables.cfg"
        if primary is None or dual is None:
            raise gcmd.error("Both PRIMARY and DUAL must be specified")
        return primary, dual, "gcode parameters"

    def _resolve_rotation_distances_for_save(self, gcmd):
        primary = gcmd.get_float('PRIMARY', None, above=0.)
        dual = gcmd.get_float('DUAL', None, above=0.)
        if primary is not None or dual is not None:
            if primary is None or dual is None:
                raise gcmd.error("Both PRIMARY and DUAL must be specified")
            return primary, dual, "gcode parameters"
        if (self.pending_primary_rotation_distance is not None
            and self.pending_dual_rotation_distance is not None):
            return (self.pending_primary_rotation_distance,
                    self.pending_dual_rotation_distance,
                    "pending runtime values")
        store = self.printer.lookup_object("x_rot_calc_store", None)
        if (store is not None and store.primary_result is not None
            and store.dual_result is not None):
            return (float(store.primary_result), float(store.dual_result),
                    "x_rot_calc_store")
        primary, dual = self._read_saved_rotation_distances()
        return primary, dual, "saved_variables.cfg"

    def _get_x_rails(self):
        toolhead = self.printer.lookup_object('toolhead')
        kin = toolhead.get_kinematics()
        rails = getattr(kin, 'rails', None)
        if rails is None or len(rails) < 4:
            raise self.printer.command_error(
                "XRotationDistanceRuntime: dual_carriage rails not available")
        primary_rail = rails[0]
        dual_rail = rails[3]
        if primary_rail.get_name() != 'stepper_x':
            raise self.printer.command_error(
                "XRotationDistanceRuntime: unexpected primary X rail")
        if dual_rail.get_name() != 'dual_carriage':
            raise self.printer.command_error(
                "XRotationDistanceRuntime: unexpected dual carriage rail")
        return toolhead, primary_rail, dual_rail

    def _apply_runtime_rotation_distance(self, primary, dual):
        toolhead, primary_rail, dual_rail = self._get_x_rails()
        toolhead.flush_step_generation()
        for stepper in primary_rail.get_steppers():
            stepper.set_rotation_distance(primary)
        for stepper in dual_rail.get_steppers():
            stepper.set_rotation_distance(dual)

    def _get_rail_rotation_distance(self, rail):
        steppers = rail.get_steppers()
        if not steppers:
            raise self.printer.command_error(
                "XRotationDistanceRuntime: rail '%s' has no steppers"
                % (rail.get_name(),))
        rotation_distance, _spr = steppers[0].get_rotation_distance()
        return rotation_distance

    def _get_runtime_rotation_distance_state(self):
        _toolhead, primary_rail, dual_rail = self._get_x_rails()
        primary_runtime = self._get_rail_rotation_distance(primary_rail)
        dual_runtime = self._get_rail_rotation_distance(dual_rail)
        return {
            'primary_config': self.primary_config_rotation_distance,
            'dual_config': self.dual_config_rotation_distance,
            'primary_runtime': primary_runtime,
            'dual_runtime': dual_runtime,
            'pending_primary': self.pending_primary_rotation_distance,
            'pending_dual': self.pending_dual_rotation_distance,
        }

    def get_status(self, eventtime):
        return self._get_runtime_rotation_distance_state()

    def apply_save_config_overrides(self, configfile):
        if (self.pending_primary_rotation_distance is None
            or self.pending_dual_rotation_distance is None):
            return
        configfile.set('stepper_x', 'rotation_distance',
                       "%.9f" % (self.pending_primary_rotation_distance,))
        configfile.set('dual_carriage', 'rotation_distance',
                       "%.9f" % (self.pending_dual_rotation_distance,))

    cmd_SET_X_ROTATION_DISTANCE_RUNTIME_help = (
        "Apply primary and dual X rotation_distance for the current session")
    def cmd_SET_X_ROTATION_DISTANCE_RUNTIME(self, gcmd):
        primary, dual, source = self._resolve_rotation_distances_for_runtime(gcmd)
        self._apply_runtime_rotation_distance(primary, dual)
        self.pending_primary_rotation_distance = primary
        self.pending_dual_rotation_distance = dual
        gcmd.respond_info(
            "Applied runtime X rotation_distance:"
            "\n  [stepper_x] %.9f"
            "\n  [dual_carriage] %.9f"
            "\n  source=%s"
            "\nPending SAVE_CONFIG sync is active."
            % (primary, dual, source))

    cmd_SAVE_X_ROTATION_DISTANCE_CONFIG_help = (
        "Save primary and dual X rotation_distance to config and restart")
    def cmd_SAVE_X_ROTATION_DISTANCE_CONFIG(self, gcmd):
        primary, dual, source = self._resolve_rotation_distances_for_save(gcmd)
        self.pending_primary_rotation_distance = primary
        self.pending_dual_rotation_distance = dual
        configfile = self.printer.lookup_object('configfile')
        gcmd.respond_info(
            "Saving X rotation_distance to config:"
            "\n  [stepper_x] %.9f"
            "\n  [dual_carriage] %.9f"
            "\n  source=%s"
            "\nRunning SAVE_CONFIG ..."
            % (primary, dual, source))
        self.gcode.run_script_from_command("SAVE_CONFIG")
        self.pending_primary_rotation_distance = None
        self.pending_dual_rotation_distance = None

    cmd_GET_X_ROTATION_DISTANCE_STATE_help = (
        "Show configured and runtime X rotation_distance values")
    def cmd_GET_X_ROTATION_DISTANCE_STATE(self, gcmd):
        state = self._get_runtime_rotation_distance_state()
        pending_primary = abs(state['primary_runtime']
                              - state['primary_config']) > 1.0e-12
        pending_dual = abs(state['dual_runtime']
                           - state['dual_config']) > 1.0e-12
        pending_save = (state['pending_primary'] is not None
                        and state['pending_dual'] is not None)
        if pending_primary or pending_dual:
            status = "Runtime differs from config"
        else:
            status = "Runtime matches config"
        gcmd.respond_info(
            "X rotation_distance state:"
            "\n  [stepper_x] config=%.9f runtime=%.9f"
            "\n  [dual_carriage] config=%.9f runtime=%.9f"
            "\n  pending_save=%s"
            "\n  status=%s"
            % (state['primary_config'], state['primary_runtime'],
               state['dual_config'], state['dual_runtime'],
               ["False", "True"][pending_save], status))


def load_config(config):
    return XRotationDistanceRuntime(config)
