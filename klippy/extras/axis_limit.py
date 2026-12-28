# Dynamic axis position limits modification
#
# This module allows dynamically modifying axis position_min and position_max
# via G-code commands during printing
#
class AxisLimit:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        
        # Register G-code commands
        self.gcode.register_command(
            'SET_AXIS_LIMIT',
            self.cmd_SET_AXIS_LIMIT,
            desc=self.cmd_SET_AXIS_LIMIT_help
        )
        self.gcode.register_command(
            'RESTORE_AXIS_LIMIT',
            self.cmd_RESTORE_AXIS_LIMIT,
            desc=self.cmd_RESTORE_AXIS_LIMIT_help
        )

        # Store original limits (read from config file)
        self.original_limits = {}
        self.first_extended_limits = {}
        
        # Register event handlers
        self.printer.register_event_handler('klippy:connect', self._handle_connect)
    
    def _handle_connect(self):
        # Get kinematics object
        self.toolhead = self.printer.lookup_object('toolhead')
        self.kin = self.toolhead.get_kinematics()
        
        # Save original limits
        for i, axis in enumerate('XYZ'):
            rail = self._get_rail_for_axis(i)
            if rail is not None:
                self.original_limits[i] = rail.get_range()
    
    def _get_rail_for_axis(self, axis_idx):
        try:
            if hasattr(self.kin, 'rails'):
                # Standard cartesian kinematics
                return self.kin.rails[axis_idx]
            elif hasattr(self.kin, 'carriages'):
                # GenericCartesianKinematics
                for carriage in self.kin.carriages.values():
                    if carriage.get_axis() == axis_idx:
                        return carriage.get_rail()
        except:
            pass
        return None
    
    cmd_SET_AXIS_LIMIT_help = "Dynamically set axis position limits"
    
    def cmd_SET_AXIS_LIMIT(self, gcmd):
        axis_name = gcmd.get('AXIS').upper()
        if axis_name not in 'XYZ':
            raise gcmd.error("AXIS must be X, Y or Z")

        axis_idx = 'XYZ'.index(axis_name)

        # Get current limits
        current_limits = self.kin.limits[axis_idx]
        current_min, current_max = current_limits

        # Axis must be homed before modifying limits
        if current_min > current_max:
            raise gcmd.error("Axis %s must be homed before modifying limits" % axis_name)

        # Parse parameters
        new_min = gcmd.get_float('MIN', current_min)
        new_max = gcmd.get_float('MAX', current_max)

        # Validate parameters
        if new_min >= new_max:
            raise gcmd.error("MIN must be less than MAX")

        if axis_idx in self.first_extended_limits:
            ext_min, ext_max = self.first_extended_limits[axis_idx]
            if (ext_min, ext_max) != (new_min, new_max):
                gcmd.respond_info(
                    "Axis %s already extended to MIN=%s MAX=%s. "
                    "RESTORE_AXIS_LIMIT must be called before applying new values."
                    % (axis_name, ext_min, ext_max)
                )
            self._update_axis_limit(axis_idx, ext_min, ext_max, gcmd)
            return

        self.first_extended_limits[axis_idx] = (new_min, new_max)
        self._update_axis_limit(axis_idx, new_min, new_max, gcmd)
    
    def _update_axis_limit(self, axis_idx, new_min, new_max, gcmd):
        # Ensure toolhead move queue is processed
        self.toolhead.flush_step_generation()
        
        # Update limits
        self.kin.update_limits(axis_idx, (new_min, new_max))
    
    cmd_RESTORE_AXIS_LIMIT_help = "Restore original axis limits"

    def cmd_RESTORE_AXIS_LIMIT(self, gcmd):
        if not self.first_extended_limits:
            return

        # Ensure toolhead move queue is processed
        self.toolhead.flush_step_generation()

        for axis_idx in self.first_extended_limits:
            if axis_idx in self.original_limits:
                orig_min, orig_max = self.original_limits[axis_idx]
                self.kin.update_limits(axis_idx, (orig_min, orig_max))

        self.first_extended_limits = {}
    
    def get_status(self, eventtime):
        if not hasattr(self, 'kin'):
            return {}
        
        status = {}
        for i, axis in enumerate('XYZ'):
            lim = self.kin.limits[i]
            if lim[0] <= lim[1]:  # Axis is homed
                status[axis + '_min'] = lim[0]
                status[axis + '_max'] = lim[1]
                # Check if modified from original
                if i in self.original_limits:
                    orig = self.original_limits[i]
                    if lim != orig:
                        status[axis + '_modified'] = True
        return status

def load_config(config):
    return AxisLimit(config)
