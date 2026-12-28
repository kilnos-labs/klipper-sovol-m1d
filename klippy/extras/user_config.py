import configparser
import os


class UserConfig:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.filepath = config.get('file', '/usr/local/etc/user_config.ini')
        self.min_temp = {}
        self._file_mtime = None
        self._load()
        self.gcode.register_command(
            'USER_CONFIG_RELOAD', self.cmd_USER_CONFIG_RELOAD)
        self.printer.register_event_handler("klippy:connect", self._load)

    def _maybe_reload(self):
        try:
            mtime = os.stat(self.filepath).st_mtime
        except OSError:
            return
        if mtime == self._file_mtime:
            return
        self._file_mtime = mtime
        self._load()

    def _load(self, eventtime=None):
        self.min_temp = {}
        try:
            with open(self.filepath, 'r', encoding='utf-8-sig') as f:
                varfile = configparser.RawConfigParser(
                    interpolation=None, strict=False)
                varfile.read_file(f)
        except (OSError, configparser.Error):
            return
        for section in varfile.sections():
            if not section.startswith('printer_head_'):
                continue
            noz = section[len('printer_head_'):]
            try:
                val = float(varfile.get(section, 'temperature_min'))
            except (ValueError, configparser.NoOptionError):
                continue
            try:
                idx = int(noz)
            except ValueError:
                continue
            self.min_temp[idx] = val

    def cmd_USER_CONFIG_RELOAD(self, gcmd):
        self._load()
        gcmd.respond_info("User config reloaded: %d heads" % len(self.min_temp))

    def get_status(self, eventtime):
        self._maybe_reload()
        return {'head_min_temp': self.min_temp}


def load_config(config):
    return UserConfig(config)