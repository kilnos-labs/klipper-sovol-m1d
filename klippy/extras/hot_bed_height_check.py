import json
import os
from pathlib import Path
BASE_DIR = Path(__file__).resolve().parent.parent.parent
RESULT_PATH = BASE_DIR/"scripts"/"hot_bed_check"/"out"/"height_result.json"
CAPTURE_PATH = BASE_DIR/"scripts"/"hot_bed_check"/"out"/"capture.jpg"
DEFAULT_HEIGHT = 60.0 #mm

class HotBedHeightCheckResultHandle:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command("HOT_BED_HEIGHT_CHECK_RESULT_HANDLE", self.cmd_HOT_BED_HEIGHT_CHECK_RESULT_HANDLE)

    def cmd_HOT_BED_HEIGHT_CHECK_RESULT_HANDLE(self, gcmd):
        if not os.path.exists(CAPTURE_PATH):
            raise self.printer.command_error("cmd_HOT_BED_HEIGHT_CHECK_RESULT_HANDLE:camera not connected,please connect the camera")

        if not os.path.exists(RESULT_PATH):
            raise self.printer.command_error("cmd_HOT_BED_HEIGHT_CHECK_RESULT_HANDLE:height_result.json not found,failure in predicting the height of the hot bed")

        try:
            with open(RESULT_PATH, "r", encoding="utf-8") as f:
                result = json.load(f)
        except Exception as e:
            raise self.printer.command_error(f"cmd_HOT_BED_HEIGHT_CHECK_RESULT_HANDLE:read result error: {e}")       
       
        height = float(result.get("height_mm", DEFAULT_HEIGHT))
        
        macro = self.printer.lookup_object("gcode_macro HOT_BED_HEIGHT_CHECK")
        macro.variables["z_height"] = float(height)
 
def load_config(config):
    return HotBedHeightCheckResultHandle(config)        