import json
import os
from pathlib import Path
BASE_DIR = Path(__file__).resolve().parent.parent.parent
RESULT_PATH = BASE_DIR/"scripts"/"hot_bed_check"/"out"/"result.json"
CAPTURE_PATH = BASE_DIR/"scripts"/"hot_bed_check"/"out"/"capture.jpg"

class HotBedCheckResultHandle:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command("HOT_BED_CHECK_RESULT_HANDLE", self.cmd_HOT_BED_CHECK_RESULT_HANDLE)

    def cmd_HOT_BED_CHECK_RESULT_HANDLE(self, gcmd):
        if not os.path.exists(CAPTURE_PATH):
            raise self.printer.command_error("cmd_HOT_BED_CHECK_RESULT_HANDLE:camera not connected,please connect the camera")

        if not os.path.exists(RESULT_PATH):
            raise self.printer.command_error("cmd_HOT_BED_CHECK_RESULT_HANDLE:result.json not found,foreign object detection failed")

        try:
            with open(RESULT_PATH, "r", encoding="utf-8") as f:
                result = json.load(f)
        except Exception as e:
            raise self.printer.command_error(f"cmd_HOT_BED_CHECK_RESULT_HANDLE:read result error: {e}")
        type = result.get("type", "")
        if type == "segmentation": 
            raise self.printer.command_error("cmd_HOT_BED_CHECK_RESULT_HANDLE:no hot bed,please put the hot bed in place")

        has_foreign_object = result.get("has_foreign_object", False)
        if has_foreign_object:
            raise self.printer.command_error("cmd_HOT_BED_CHECK_RESULT_HANDLE:foreign object detected,please take away the foreign object")
        else:
            gcmd.respond_info("cmd_HOT_BED_CHECK_RESULT_HANDLE: the hot bed is clean")
        

def load_config(config):
    return HotBedCheckResultHandle(config)        