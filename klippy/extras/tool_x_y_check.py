import os
import sys
import time
import json
import cv2
import numpy as np
from pathlib import Path
BASE_DIR = Path(__file__).resolve().parent.parent.parent
IMG_DIR = BASE_DIR / "imgs"
IMG_DEBUG_DIR = IMG_DIR / "debug_calc"
DEFAULT_PIXEL_PER_MM = 90.0
NOZZEL_CENTER_OFFSET = 0.06 #纯opencv计算出来的喷嘴中心和Ai识别出来的喷嘴中心偏移量 mm
REFERENCE_T0_OFFSET = 1.4 #参考工具头和T0拍照位置误差1.4 mm
OFFSET_LIMIT_EPSILON = 1.e-9
T6_T1_OFFSET = 0.6 #T1到T6各喷头之间误差 0.6 mm
T6_T1_Z_RETRY_OFFSET = 0.2 #相对其余喷头的Z轴偏差超过0.2 mm时重试一次
T6_T1_Z_ERROR_OFFSET = 0.4 #T1到T6任意两喷头的Z轴偏差超过0.4 mm时报错
CENTER_DEADBAND_MM = 0.04
TEMP_NOZZLE_RESULT_DIR = IMG_DIR / "temp_nozzle_result.json"

class ToolXYCheck:
    cmd_TOOL_X_Y_CHECK_HANDLE_HELP = "Perform tool X/Y calibration"
    cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE_HELP = "Tool pixel per mm"
    cmd_TOOL_CAL_X_Y_OFFSET_HANDLE_HELP = "Calculate the xy offset"
    cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE_HELP = "Calculate Nozzle center offset"
    cmd_TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE_HELP = "XY offset average calculation"
    cmd_NOZZLE_CHECK_HANDLE_HELP = "Calculate the nozzle 1 nozzle 6 offset"
    cmd_TOOL_Z_OFFSET_CHECK_RETRY_HELP = (
        "Check T1-T6 Z offsets and regrab/recalibrate XYZ outliers once")
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command(
                                    "TOOL_X_Y_CHECK_HANDLE",
                                    self.cmd_TOOL_X_Y_CHECK_HANDLE,
                                    desc=self.cmd_TOOL_X_Y_CHECK_HANDLE_HELP
                                    )
        self.gcode.register_command(
                                    "TOOL_X_Y_PIXEL_PER_MM_HANDLE",
                                    self.cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE,
                                    desc=self.cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE_HELP
                                    )
        self.gcode.register_command(
                                    "TOOL_CAL_X_Y_OFFSET_HANDLE",
                                    self.cmd_TOOL_CAL_X_Y_OFFSET_HANDLE,
                                    desc=self.cmd_TOOL_CAL_X_Y_OFFSET_HANDLE_HELP
                                    )
        self.gcode.register_command(
                                    "TOOL_NOZZLE_CENTER_OFFSET_HANDLE",
                                    self.cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE,
                                    desc=self.cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE_HELP
                                    )
        self.gcode.register_command(
                                    "TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE",
                                    self.cmd_TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE,
                                    desc=self.cmd_TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE_HELP
                                   )
        self.gcode.register_command(
                                    "NOZZLE_CHECK_HANDLE",
                                    self.cmd_NOZZLE_CHECK_HANDLE,
                                    desc=self.cmd_NOZZLE_CHECK_HANDLE_HELP
                                    )
        self.gcode.register_command(
                                    "TOOL_Z_OFFSET_CHECK_RETRY",
                                    self.cmd_TOOL_Z_OFFSET_CHECK_RETRY,
                                    desc=self.cmd_TOOL_Z_OFFSET_CHECK_RETRY_HELP
                                    )
        IMG_DIR.mkdir(parents=True, exist_ok=True)
        IMG_DEBUG_DIR.mkdir(parents=True, exist_ok=True)
        self.conf_threshold = 0.5

    def _get_active_nozzles(self):
        default = [1] * 7
        try:
            save_vars = self.printer.lookup_object("save_variables")
            variables = save_vars.get_status(None).get('variables', {})
            raw_active_nozzles = variables.get('active_nozzles', default)
            if not isinstance(raw_active_nozzles, (list, tuple)):
                raise ValueError("active_nozzles is not a list")
            active_nozzles = list(raw_active_nozzles)
            if len(active_nozzles) != 7:
                raise ValueError("active_nozzles must contain 7 entries")
            if any(value not in (0, 1, False, True)
                   for value in active_nozzles):
                raise ValueError("active_nozzles entries must be 0 or 1")
        except Exception as e:
            raise self.printer.command_error(
                "Failed to read active_nozzles: %s" % (e,))
        return [1 if bool(value) else 0 for value in active_nozzles[:7]]

    def cmd_TOOL_X_Y_CHECK_HANDLE(self, gcmd):
        active_nozzles = self._get_active_nozzles()
        if not active_nozzles[0]:
            self.error("cmd_TOOL_X_Y_CHECK_HANDLE:T0 must be active")
        flexible_nozzles = [i for i in range(1, 7) if active_nozzles[i]]
        if not flexible_nozzles:
            self.error("cmd_TOOL_X_Y_CHECK_HANDLE:no active flexible nozzle")
        reference_nozzle = 6 if active_nozzles[6] else flexible_nozzles[0]
        #1. 默认参数设置
        default_x = 300.0 #300.0
        default_y = 342.0 #342.0

        #2.发送初始命令
        self.gcode.run_script_from_command("RUN_SHELL_COMMAND CMD=ARCHIVE_CALIB_RUN")
        self.gcode.run_script_from_command("BED_MESH_CLEAR")
        self.gcode.run_script_from_command("G28")
        # 检查并执行龙门调平
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        qgl = self.printer.lookup_object("quad_gantry_level", None)
        if qgl is not None:
            applied = qgl.get_status(eventtime)["applied"]
            if not applied:
                self.gcode.run_script_from_command("QUAD_GANTRY_LEVEL")
                self.gcode.run_script_from_command("G28 Z") 
        self.gcode.run_script_from_command("STOP_CROWSNEST")
        self.gcode.run_script_from_command("SET_VELOCITY_LIMIT ACCEL=2000 ACCEL_TO_DECEL=500")
        #3. 先抓柔性喷头参考喷嘴（优先T6）
        self.gcode.run_script_from_command(
            f"_T_INNER T={reference_nozzle} MAP=0")
        self.gcode.run_script_from_command("G91\nG1 E2 F300\nG90")
        self.gcode.run_script_from_command("SET_GCODE_OFFSET X=0.0 Y=0.0 MOVE=1")
        self.gcode.run_script_from_command("SET_AXIS_LIMIT AXIS=Y MAX=375")
        self.gcode.run_script_from_command(
            f"X_Y_MOVE_CAPTRUE X={default_x} Y={default_y} SPEED=6000 INDEX={reference_nozzle}")
        self.gcode.run_script_from_command("G4 P500")
        target_x, target_y, found = self.getNozzleCenter(
            gcmd, reference_nozzle, default_x, default_y)
        if not found:
            self.error(
                f"cmd_TOOL_X_Y_CHECK_HANDLE:The nozzle{reference_nozzle} is too dirty!")
        self.gcode.run_script_from_command(
            f'RESPOND MSG="cmd_TOOL_X_Y_CHECK_HANDLE:index:{reference_nozzle},flex_target_x:{target_x},flex_target_y:{target_y}"'
        )
        self.gcode.run_script_from_command("G1 Y300 F6000")
        self.gcode.run_script_from_command("M400")
        self.gcode.run_script_from_command("NC_RESTORE_AXIS_LIMIT")
        # 4. 处理T0
        self.gcode.run_script_from_command("_T_INNER T=0 MAP=0")
        self.gcode.run_script_from_command("SET_AXIS_LIMIT AXIS=Y MAX=375.0")
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command(f"X_Y_MOVE_CAPTRUE X={default_x} Y={default_y} SPEED=6000 INDEX=0")
        self.gcode.run_script_from_command("G4 P500")
        # 获取喷嘴中心坐标
        t0_target_x, t0_target_y, found = self.getNozzleCenter(
            gcmd, 0, default_x, default_y)
        if not found:
           self.error("cmd_TOOL_X_Y_CHECK_HANDLE:The nozzle0 is too dirty!")
        self.gcode.run_script_from_command(
            f'RESPOND MSG="cmd_TOOL_X_Y_CHECK_HANDLE:index:0,t0_target_x:{t0_target_x},t0_target_y:{t0_target_y}"'
        )
        self.gcode.run_script_from_command("G4 P500")
        self.gcode.run_script_from_command("G1 Y300 F6000")
        self.gcode.run_script_from_command("M400")
        self.gcode.run_script_from_command("NC_RESTORE_AXIS_LIMIT")
        if (abs(target_x - t0_target_x) >
                REFERENCE_T0_OFFSET + OFFSET_LIMIT_EPSILON):
            self.error(
                f"cmd_TOOL_X_Y_CHECK_HANDLE:The t{reference_nozzle}-t0 "
                f"x-axis photo position offset exceeds "
                f"{REFERENCE_T0_OFFSET}mm. Please wipe nozzle and "
                "recalibrate.")
        if (abs(target_y - t0_target_y) >
                REFERENCE_T0_OFFSET + OFFSET_LIMIT_EPSILON):
            self.error(
                f"cmd_TOOL_X_Y_CHECK_HANDLE:The t{reference_nozzle}-t0 "
                f"y-axis photo position offset exceeds "
                f"{REFERENCE_T0_OFFSET}mm. Please wipe nozzle and "
                "recalibrate.")
        macro = self.printer.lookup_object("gcode_macro _TOOL_LOCATE_XYZ")
        macro.variables["t0_x"] = float(t0_target_x)
        macro.variables["t0_y"] = float(t0_target_y)
        macro.variables["t6_x"] = float(target_x)
        macro.variables["t6_y"] = float(target_y)

    def writeJsonToFile(self,file_path,data):
        path = str(file_path)
        try:
             # 文件存在就先删除
            if os.path.exists(path):
               os.remove(path)
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.error(f"writeJsonToFile:write data error: {e},file_path:{path}")

    def readJsonFromFile(self,file_path):
        path = str(file_path)
        try:
            with open(path, "r", encoding="utf-8") as f:
                result = json.load(f)
        except Exception as e:
            self.error(f"readJsonFromFile:read data error: {e},file_path:{path}")
        return result

    def getNozzleCenter(self,gcmd,nozzel_index,x,y):
        target_x = x
        target_y = y
        found = False
        retry_index = 0
        for i in range(0, 6):
            if i == 0:
                img_path = IMG_DIR / f"nozzle_{nozzel_index}.jpg"
            else:
                img_path = IMG_DIR / f"nozzle_{nozzel_index}_{retry_index}.jpg"
            offset_x, offset_y, ai_nozzel_center = self.getImgCenterOffsetForAi(gcmd, i, img_path)
            offset_x_cv, offset_y_cv, cv_nozzle_center = self.getImgCenterOffsetForCv(gcmd, i, img_path)
            ai_cv_dx_mm = abs(float(ai_nozzel_center[0]) - float(cv_nozzle_center[0])) / DEFAULT_PIXEL_PER_MM
            ai_cv_dy_mm = abs(float(ai_nozzel_center[1]) - float(cv_nozzle_center[1])) / DEFAULT_PIXEL_PER_MM
            gcmd.respond_info(
                                f"getNozzleCenter:ai_cv_center_dx_mm:{ai_cv_dx_mm},"
                                f"ai_cv_center_dy_mm:{ai_cv_dy_mm},"
                                f"ai_center:{ai_nozzel_center},cv_center:{cv_nozzle_center},"
                                f"ai_offset=({offset_x},{offset_y}),cv_offset=({offset_x_cv},{offset_y_cv})"
                             )
            self.debugTempImg(
                                img_path,
                                nozzel_index,
                                ai_nozzel_center,
                                cv_nozzle_center,
                                IMG_DIR / f"t6_t0_debug_{nozzel_index}_ai_{retry_index}_temp.jpg"
                             )
            if i > 0 and (ai_cv_dx_mm > NOZZEL_CENTER_OFFSET or ai_cv_dy_mm > NOZZEL_CENTER_OFFSET):
                self.error(
                            f"getNozzleCenter: AI/CV nozzle center offset over {NOZZEL_CENTER_OFFSET} mm, Please wipe T{nozzel_index} nozzle"
                            f"dx={ai_cv_dx_mm:.6f}, dy={ai_cv_dy_mm:.6f}, "
                            f"index={nozzel_index}, retry={i}"
                           )
            correction_x = (float(offset_x) + float(offset_x_cv)) / 2.0
            correction_y = (float(offset_y) + float(offset_y_cv)) / 2.0
            if (abs(correction_x) > CENTER_DEADBAND_MM or
                    abs(correction_y) > CENTER_DEADBAND_MM):
                retry_index = i + 1
                target_x += correction_x
                target_y += correction_y
                self.gcode.run_script_from_command(
                                                    f"X_Y_MOVE_CAPTRUE X={target_x} Y={target_y} SPEED=6000 INDEX={nozzel_index} SUFFIX=\"_\"{retry_index}"
                                                  )
                self.gcode.run_script_from_command("G4 P500")
            else:
                found = True
                break

        return target_x, target_y, found

    def exeNozzleCenterCmd(self,i,nozzle_img_path,type):
        self.gcode.run_script_from_command(f"GET_NOZZLE_CENTER NOZZLE_INDEX={i} NOZZLE_IMAGE_PATH={nozzle_img_path} TYPE={type}")
        self.gcode.run_script_from_command("G4 P500")
    
    def getImgCenterOffsetForAi(self,gcmd,i,nozzle_img_path):
        return self.getImgCenterResult(gcmd,i,nozzle_img_path,0,"getImgCenterOffsetForAi")

    def getImgCenterOffsetForCv(self,gcmd,i,nozzle_img_path):
        return self.getImgCenterResult(gcmd,i,nozzle_img_path,1,"getImgCenterOffsetForCv")

    def getImgCenterResult(self,gcmd,i,nozzle_img_path,type,function_info):
        img_path = str(nozzle_img_path)
        if not os.path.exists(img_path):
            self.error(f"{function_info}:{img_path} not found")
        self.exeNozzleCenterCmd(i,img_path,type)
        nozzle_result_path = str(TEMP_NOZZLE_RESULT_DIR)
        if not os.path.exists(nozzle_result_path):
            self.error(f"{function_info}:{nozzle_result_path} not found")
        nozzle_result = self.readJsonFromFile(TEMP_NOZZLE_RESULT_DIR)
        if nozzle_result is None or nozzle_result == "":
            self.error(f"{function_info}:nozzle_result is None")
        ok = nozzle_result.get("ok",False)
        error = nozzle_result.get("error","")
        if ok == False:
            self.error(f"{function_info}:{error}")
        offset_x_mm = nozzle_result.get("offset_x",0.0)
        offset_y_mm = nozzle_result.get("offset_y",0.0)
        nozzle_center = nozzle_result.get("nozzle_center",[])
        score = nozzle_result.get("score",0.0)
        gcmd.respond_info(f"{function_info}:offset_x_mm:{offset_x_mm},offset_y_mm:{offset_y_mm},score:{score}")
        return offset_x_mm,offset_y_mm,nozzle_center
    
    def infer_image(self,i,image):
        img_path = str(image)
        if not os.path.exists(img_path):
            self.error(f"infer_image:{img_path} not found")
        self.exeNozzleCenterCmd(i,img_path,2)
        nozzle_result_path = str(TEMP_NOZZLE_RESULT_DIR)
        if not os.path.exists(nozzle_result_path):
            self.error(f"infer_image:{nozzle_result_path} not found")
        nozzle_result = self.readJsonFromFile(TEMP_NOZZLE_RESULT_DIR)
        if nozzle_result is None or nozzle_result == "":
            self.error(f"infer_image:nozzle_result is None")
        ok = nozzle_result.get("ok",False)
        error = nozzle_result.get("error","")
        if ok == False:
            self.error(f"infer_image:{error}")
        nozzle_box = nozzle_result.get("nozzle_box",[])
        nozzle_center = nozzle_result.get("nozzle_center",[])
        score = nozzle_result.get("score",0.0)
        return nozzle_box,nozzle_center,score
    
    def packJsonItem( self, nozzle, img_path, ti_base_nozzle_box, ti_base_nozzle_center,ti_base_score):
        result = {
                "ok": True,
                "nozzle": nozzle,
                "threshold": float(self.conf_threshold),
                "score": float(ti_base_score),
                "img_path":str(img_path),
                "nozzle_center": [
                                float(ti_base_nozzle_center[0]),
                                float(ti_base_nozzle_center[1])
                ],
                "nozzle_box":[
                                int(ti_base_nozzle_box[0]),
                                int(ti_base_nozzle_box[1]),
                                int(ti_base_nozzle_box[2]),
                                int(ti_base_nozzle_box[3]),
                ],
                }
        return result
    
    def debugImg(self,img_path,nozzle_index,nozzle_box, nozzle_center,score,offset,out_path):
        if isinstance(img_path, (str, Path)):
            path = str(img_path)
            img = cv2.imread(path)
            if img is None:
                self.error(f"debugImg: {path} not found")
        elif isinstance(img_path, np.ndarray):
            img = img_path
        else:
            self.error(
                f"Unsupported img_path type: {type(img_path)}"
             )
        temp_img = img.copy()
        # --- 绘制粗定位标记 ---
        #cv2.rectangle(temp_img, (nozzle_box[0], nozzle_box[1]), (nozzle_box[2], nozzle_box[3]), (0, 255, 0), 2)
        cv2.putText(temp_img, f"index:T{nozzle_index}", (10, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.putText(temp_img, f"nozzle score:{score:.2f}", (10, 70),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.putText(temp_img, f"offset_x:{offset[0]:.4f} mm", (10, 110),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.putText(temp_img, f"offset_y:{offset[1]:.4f} mm", (10, 140),
                                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2, cv2.LINE_AA)
        if nozzle_center is not None:
            nc_x, nc_y = nozzle_center
            nc_x = int(round(float(nc_x)))
            nc_y = int(round(float(nc_y)))
            cv2.circle(temp_img, (nc_x, nc_y), radius=3, color=(0, 255, 0), thickness=-1)
            cv2.circle(temp_img, (nc_x, nc_y), radius=12, color=(0, 255, 0), thickness=2)
            cv2.line(temp_img, (nc_x - 15, nc_y), (nc_x + 15, nc_y), (0, 255, 0), 1)
            cv2.line(temp_img, (nc_x, nc_y - 15), (nc_x, nc_y + 15), (0, 255, 0), 1)
            cv2.putText(temp_img, f"center:(x:{nozzle_center[0]:.4f},y:{nozzle_center[1]:.4f})", (10, 170),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2, cv2.LINE_AA)
            # 4) 绘制外圆
            cv2.circle(
                temp_img,
                (nc_x, nc_y),
                radius=min((nozzle_box[2] - nozzle_box[0]) // 2, (nozzle_box[3] - nozzle_box[1]) // 2),
                color=(0, 0, 255),
                thickness=2,
            )
        cv2.imwrite(str(out_path[0]),temp_img)
        # roi
        h, w = temp_img.shape[:2]
        x1 = max(0, nozzle_box[0] - 60)
        y1 = max(0, nozzle_box[1] - 60)
        x2 = min(w, nozzle_box[2] + 60)
        y2 = min(h, nozzle_box[3] + 60)
        roi = temp_img[y1:y2, x1:x2]
        cv2.imwrite(str(out_path[1]), roi)

    def debugTempImg(self,img_path,nozzle_index,ai_nozzle_center,cv_nozzle_center,out_path):
        if isinstance(img_path, (str, Path)):
            path = str(img_path)
            img = cv2.imread(path)
            if img is None:
                self.error(f"debugImg: {path} not found")
        elif isinstance(img_path, np.ndarray):
            img = img_path
        else:
            self.error(
                f"Unsupported img_path type: {type(img_path)}"
                )
        temp_img = img.copy()
        cv2.putText(temp_img, f"index:T{nozzle_index}", (10, 40),
                                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.putText(temp_img, f"ai_nozzle_center:(x:{ai_nozzle_center[0]},y:{ai_nozzle_center[1]})", (10, 70),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(temp_img, f"cv_nozzle_center:(x:{cv_nozzle_center[0]},y:{cv_nozzle_center[1]})", (10, 110),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.circle(temp_img, (int(round(ai_nozzle_center[0])), int(round(ai_nozzle_center[1]))), radius=1, color=(255, 0, 0), thickness=-1)
        cv2.circle(temp_img, (int(round(cv_nozzle_center[0])), int(round(cv_nozzle_center[1]))), radius=1, color=(0, 0, 255), thickness=-1)
        cv2.imwrite(str(out_path), temp_img)
            
    def cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE(self,gcmd):
        nozzle = gcmd.get_int("NOZZLE")
        type = gcmd.get_int("TYPE")
        IMG_DEBUG_DIR.mkdir(parents=True, exist_ok=True)
        x_or_y = 0
        mm_per_ = ""
        if type == 0: # x
            img_path = IMG_DIR / f"nozzle_{nozzle}_A.jpg"
            result_path = IMG_DIR / f"mm_per_px_calib_result_{nozzle}_ai.json"
            mm_per_="mm_per_px" 
        else:
            img_path = IMG_DIR / f"nozzle_{nozzle}_B.jpg"
            result_path = IMG_DIR / f"mm_per_px_calib_y_result_{nozzle}_ai.json"
            x_or_y = 1
            mm_per_="mm_per_py" 
        if not img_path.exists():
            self.error(f"cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE:{img_path} not found")
        ti_base_img_path = IMG_DIR / f"nozzle_{nozzle}.jpg"
        ti_base_nozzle_box, ti_base_nozzle_center,ti_base_score = self.infer_image(nozzle,ti_base_img_path)
        ti_nozzle_box, ti_nozzle_center,ti_score = self.infer_image(nozzle,img_path)
        if ti_base_score < self.conf_threshold:
            self.error(f"cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE:nozzle{nozzle} base center not found")
        if ti_score < self.conf_threshold:
            self.error(f"cmd_TOOL_X_Y_PIXEL_PER_MM_HANDLE:nozzle{nozzle} center not found")
        mm_per_pixel = 1.0 / abs(ti_nozzle_center[x_or_y] - ti_base_nozzle_center[x_or_y])
        ti_base_json = self.packJsonItem(nozzle,ti_base_img_path,ti_base_nozzle_box,ti_base_nozzle_center,ti_base_score)
        ti_json =  self.packJsonItem(nozzle,img_path,ti_nozzle_box,ti_nozzle_center,ti_score)
        result = {
                "ti_base": ti_base_json,
                "ti":ti_json,
                f"{mm_per_}": float(mm_per_pixel),
        }
        self.writeJsonToFile(result_path,result)
        if nozzle == 0 and type == 0:# debug img
            out_path = IMG_DEBUG_DIR / f"A_debug_1_ai.jpg"
            out_path_roi = IMG_DEBUG_DIR / f"A_roi_edge_1_ai.jpg"
            self.debugImg(ti_base_img_path,nozzle,ti_base_nozzle_box,ti_base_nozzle_center,ti_base_score,[0.0,0.0],[out_path,out_path_roi])

    def calOffsetAverage(self,gcmd,offset_ai,offset_cv,result,cal_path):
        path = str(cal_path)
        if not os.path.exists(path):
            self.error(f"calOffsetAverage:{path} not found")
        if offset_ai is None:
            self.error(f"calOffsetAverage:offset_ai is none")
        if offset_cv is None:
            self.error(f"calOffsetAverage:offset_cv is none")

        if result is None or result == "":
            self.error(f"calOffsetAverage:result is null")
        
        average_offset_x = (offset_ai[0]+offset_cv[0]) / 2.0
        average_offset_y = (offset_ai[1]+offset_cv[1]) / 2.0
        gcmd.respond_info(f"calOffsetAverage:average_offset_x:{average_offset_x},average_offset_y:{average_offset_y}")
        result["x_mm"] = average_offset_x
        result["y_mm"] = average_offset_y
        self.writeJsonToFile(cal_path,result)

    def error(self,info,cmd = "M84"):
        try:
            raise self.printer.command_error(info)
        finally:
           try:
                self.gcode.run_script_from_command(cmd)
                self.gcode.respond_info(
                                f"ERROR: execute {cmd} suc"
                            )
           except Exception as e:
                self.gcode.respond_info(
                    f"error:{cmd} failed: {repr(e)}"
                )

    def cmd_TOOL_CAL_X_Y_OFFSET_HANDLE(self,gcmd):
        nozzle = gcmd.get_int("NOZZLE")
        type = gcmd.get_int("TYPE")
        debug = gcmd.get_int("DEBUG")
        IMG_DEBUG_DIR.mkdir(parents=True, exist_ok=True)
        t0_result_path = IMG_DIR / f"mm_per_px_calib_result_0_ai.json"
        t0_y_result_path = IMG_DIR / "mm_per_px_calib_y_result_0_ai.json"
        ti_result_path = IMG_DIR / f"mm_per_px_calib_result_{nozzle}_ai.json"
        result_path = IMG_DIR / f"tool_offset_result_{nozzle}_ai.json"
        if not t0_result_path.exists():
            self.error("cmd_TOOL_CAL_X_Y_OFFSET_HANDLE:mm_per_px_calib_result_0_ai.json not found")
        if not ti_result_path.exists():
            self.error(f"cmd_TOOL_CAL_X_Y_OFFSET_HANDLE:mm_per_px_calib_result_{nozzle}_ai.json not found")
        if not t0_y_result_path.exists():
            self.error("cmd_TOOL_CAL_X_Y_OFFSET_HANDLE:mm_per_px_calib_y_result_0_ai.json not found")
        if type == 0:
            mm_per_ = "mm_per_px"
        else:
            mm_per_ = "mm_per_py"
        # t0
        t0_result = self.readJsonFromFile(t0_result_path)
        t0_center_x = float(t0_result["ti_base"]["nozzle_center"][0])
        t0_center_y = float(t0_result["ti_base"]["nozzle_center"][1])
        t0_score = float(t0_result["ti_base"]["score"])
        t0_mm_per_ = float(t0_result[f"{mm_per_}"])
        # ti
        ti_result = self.readJsonFromFile(ti_result_path)
        ti_center_x = float(ti_result["ti_base"]["nozzle_center"][0])
        ti_center_y = float(ti_result["ti_base"]["nozzle_center"][1])
        ti_score = float(ti_result["ti_base"]["score"])
        ti_mm_per_ = float(ti_result[f"{mm_per_}"])
        t0_y_result = self.readJsonFromFile(t0_y_result_path)
        t0_y_mm_per_ = float(t0_y_result["mm_per_py"])

        dx = ti_center_x - t0_center_x
        dy = ti_center_y - t0_center_y
        scale = ti_mm_per_ / t0_mm_per_
        offset_x = dx * ti_mm_per_
        offset_y = dy * t0_y_mm_per_
        result = {
            "ok": True,
            "nozzle": nozzle,
            "t0_path": str(t0_result_path),
            "ti_path": str(ti_result_path),
            "scoreA": float(t0_score),
            "scoreB": float(ti_score),
            "dx_px": float(dx),
            "dy_px": float(dy),
            "x_mm": float(offset_x),
            "y_mm": float(offset_y),
            "scale": float(scale),
        }
        self.writeJsonToFile(result_path,result)
        if debug != 0:
           img_path = IMG_DIR / f"nozzle_{nozzle}.jpg"
           ti_box = ti_result["ti_base"]["nozzle_box"]
           out_path = IMG_DEBUG_DIR / f"B_debug_{nozzle}_ai.jpg"
           out_path_roi = IMG_DEBUG_DIR / f"B_roi_edge_{nozzle}_ai.jpg"
           self.debugImg(img_path,nozzle,ti_box,[ti_center_x,ti_center_y],ti_score,[offset_x,offset_y],[out_path,out_path_roi])

    def cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE(self,gcmd):
        nozzle = gcmd.get_int("NOZZLE")
        type = gcmd.get_int("TYPE")
        ti_result_path_cv = IMG_DIR / f"mm_per_px_calib_result_{nozzle}.json"
        ti_result_path_ai = IMG_DIR / f"mm_per_px_calib_result_{nozzle}_ai.json"
        mm_per_ = "mm_per_px"
        debug_temp_path = IMG_DIR/f"nozzle_{nozzle}.jpg"
        debug_temp_b_path = IMG_DIR/f"nozzle_{nozzle}_A.jpg"
        if nozzle == 0:
            if type == 0:
               ti_result_path_cv = IMG_DIR / f"mm_per_px_calib_result.json"
            else:
               ti_result_path_cv = IMG_DIR / f"mm_per_px_calib_y_result.json"
               ti_result_path_ai = IMG_DIR / f"mm_per_px_calib_y_result_{nozzle}_ai.json"
               mm_per_ = "mm_per_py"
               debug_temp_b_path = IMG_DIR/f"nozzle_{nozzle}_B.jpg"
               
        if not ti_result_path_cv.exists():
            self.error(f"cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE:mm_per_px_calib_result_{nozzle}.json not found")
        if not ti_result_path_ai.exists():
            self.error(f"cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE:mm_per_px_calib_result_{nozzle}_ai.json not found")
       
        ti_result_cv = self.readJsonFromFile(ti_result_path_cv)
        ti_result_ai = self.readJsonFromFile(ti_result_path_ai)

        ti_mm_per_px = float(ti_result_ai[mm_per_])
        ti_a_ok = bool(ti_result_cv.get("ok", False))
        if not ti_a_ok:
            self.error(f"cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE:cv not found nozzle{nozzle}")
        ti_a_x_cv = float(ti_result_cv["A_fit_center"][0])
        ti_a_y_cv = float(ti_result_cv["A_fit_center"][1])
        ti_a_x_ai = float(ti_result_ai["ti_base"]["nozzle_center"][0])
        ti_a_y_ai = float(ti_result_ai["ti_base"]["nozzle_center"][1])
        self.debugTempImg(debug_temp_path,nozzle,[ti_a_x_ai,ti_a_y_ai],[ti_a_x_cv,ti_a_y_cv],IMG_DEBUG_DIR / f"A_debug_{nozzle}_ai_temp.jpg")
        if abs(ti_a_x_ai - ti_a_x_cv)*ti_mm_per_px > NOZZEL_CENTER_OFFSET or abs(ti_a_y_ai - ti_a_y_cv)*ti_mm_per_px > NOZZEL_CENTER_OFFSET:
            self.error(f"cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE:t{nozzle}_a_x_ai:{ti_a_x_ai},t{nozzle}_a_x_cv:{ti_a_x_cv},t{nozzle}_a_y_ai:{ti_a_y_ai},t{nozzle}_a_y_cv:{ti_a_y_cv},T{nozzle}_A x y nozzle center offset over {NOZZEL_CENTER_OFFSET}mm,Please wipe T{nozzle} nozzle")
       
        ti_b_x_cv = float(ti_result_cv["B_fit_center"][0])
        ti_b_y_cv = float(ti_result_cv["B_fit_center"][1])
        ti_b_x_ai = float(ti_result_ai["ti"]["nozzle_center"][0])
        ti_b_y_ai = float(ti_result_ai["ti"]["nozzle_center"][1])
        self.debugTempImg(debug_temp_b_path,nozzle,[ti_b_x_ai,ti_b_y_ai],[ti_b_x_cv,ti_b_y_cv],IMG_DEBUG_DIR / f"B_debug_{nozzle}_ai_temp.jpg")
        if abs(ti_b_x_ai - ti_b_x_cv)*ti_mm_per_px > NOZZEL_CENTER_OFFSET or abs(ti_b_y_ai - ti_b_y_cv)*ti_mm_per_px > NOZZEL_CENTER_OFFSET:
            self.error(f"cmd_TOOL_NOZZLE_CENTER_OFFSET_HANDLE:t{nozzle}_b_x_ai:{ti_b_x_ai},t{nozzle}_b_x_cv:{ti_b_x_cv},t{nozzle}_b_y_ai:{ti_b_y_ai},t{nozzle}_b_y_cv:{ti_b_y_cv},T{nozzle}_B x y nozzle center offset over {NOZZEL_CENTER_OFFSET}mm,Please wipe T{nozzle} nozzle")
            
    def cmd_TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE(self,gcmd):
        nozzle = gcmd.get_int("NOZZLE")
        
        ti_result_path_cv = IMG_DIR / f"tool_offset_result_{nozzle}.json"
        ti_result_path_ai = IMG_DIR / f"tool_offset_result_{nozzle}_ai.json"
        if not ti_result_path_cv.exists():
            self.error(f"TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE:{ti_result_path_cv} not found")
        if not ti_result_path_ai.exists():
            self.error(f"TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE:{ti_result_path_ai} not found")
        result_cv = self.readJsonFromFile(ti_result_path_cv)
        result_ai = self.readJsonFromFile(ti_result_path_ai)

        result_offset_cv = [float(result_cv.get("x_mm",0.0)),float(result_cv.get("y_mm",0.0))]
        result_offset_ai = [float(result_ai.get("x_mm",0.0)),float(result_ai.get("y_mm",0.0))]

        self.calOffsetAverage(gcmd,result_offset_ai,result_offset_cv,result_cv,ti_result_path_cv)

    def cmd_NOZZLE_CHECK_HANDLE(self,gcmd):
        nozzle = gcmd.get_int("NOZZLE")
        active_nozzles = self._get_active_nozzles()
        ti_result_path_cv = IMG_DIR / f"mm_per_px_calib_result_{nozzle}.json"
        if not ti_result_path_cv.exists():
            self.error(f"cmd_NOZZLE_CHECK_HANDLE:mm_per_px_calib_result_{nozzle}.json not found")
        ti_result_cv = self.readJsonFromFile(ti_result_path_cv)
        ti_a_ok = bool(ti_result_cv.get("ok", False))
        if not ti_a_ok:
            self.error(f"cmd_NOZZLE_CHECK_HANDLE:cv not found nozzle T{nozzle}")
        ti_a_x_cv = float(ti_result_cv["A_fit_center"][0])
        ti_a_y_cv = float(ti_result_cv["A_fit_center"][1])
       
        for i in range(1,nozzle):
            if not active_nozzles[i]:
                continue
            temp_path = IMG_DIR / f"mm_per_px_calib_result_{i}.json"
            if not temp_path.exists():
                self.error(f"cmd_NOZZLE_CHECK_HANDLE:{temp_path} not found")
            temp_result = self.readJsonFromFile(temp_path)
            temp_a_ok = bool(temp_result.get("ok", False))
            if not temp_a_ok:
                self.error(f"cmd_NOZZLE_CHECK_HANDLE:cv not found nozzle T{i}")
            temp_x_cv = float(temp_result["A_fit_center"][0])
            temp_y_cv = float(temp_result["A_fit_center"][1])
            if abs((ti_a_x_cv - temp_x_cv)/DEFAULT_PIXEL_PER_MM ) > T6_T1_OFFSET or abs((ti_a_y_cv - temp_y_cv)/DEFAULT_PIXEL_PER_MM) > T6_T1_OFFSET:
               self.error(f"cmd_NOZZLE_CHECK_HANDLE:t{nozzle}_a_x_cv:{ti_a_x_cv},t{i}_a_x_cv:{temp_x_cv},t{nozzle}_a_y_cv:{ti_a_y_cv},t{i}_a_y_ai:{temp_y_cv},T{i} T{nozzle} x y nozzle center offset over {T6_T1_OFFSET}mm,Please correct the nozzle structure and recalibrate.")

    def _get_active_tool_z_offsets(self):
        active_nozzles = self._get_active_nozzles()
        offsets = {}
        for nozzle in range(1, 7):
            if not active_nozzles[nozzle]:
                continue
            tool = self.printer.lookup_object(
                f"tool T{nozzle}", default=None)
            if tool is None or not hasattr(tool, "gcode_z_offset"):
                self.error(
                    f"TOOL_Z_OFFSET_CHECK_RETRY:tool T{nozzle} "
                    "Z offset not found")
            offsets[nozzle] = float(tool.gcode_z_offset or 0.0)
        return offsets

    def _find_z_retry_nozzles(self, offsets):
        if len(offsets) < 2:
            return []
        retry_nozzles = []
        for nozzle, z_offset in sorted(offsets.items()):
            other_offsets = [
                value for other_nozzle, value in offsets.items()
                if other_nozzle != nozzle]
            other_mean = sum(other_offsets) / len(other_offsets)
            deviation = abs(z_offset - other_mean)
            if deviation > T6_T1_Z_RETRY_OFFSET + OFFSET_LIMIT_EPSILON:
                retry_nozzles.append((nozzle, deviation, other_mean))
        return retry_nozzles

    def _check_z_error_limit(self, offsets):
        if len(offsets) < 2:
            return
        min_nozzle, min_offset = min(
            offsets.items(), key=lambda item: item[1])
        max_nozzle, max_offset = max(
            offsets.items(), key=lambda item: item[1])
        span = max_offset - min_offset
        if span > T6_T1_Z_ERROR_OFFSET + OFFSET_LIMIT_EPSILON:
            self.error(
                f"TOOL_Z_OFFSET_CHECK_RETRY:T{min_nozzle} "
                f"({min_offset:.3f}) and T{max_nozzle} ({max_offset:.3f}) "
                f"Z offset difference {span:.3f}mm exceeds "
                f"{T6_T1_Z_ERROR_OFFSET}mm. Please clean the nozzle or "
                "check whether it is securely grabbed, then recalibrate.")

    def _retry_tool_xyz_calibration(self, nozzle):
        macro = self.printer.lookup_object("gcode_macro _TOOL_LOCATE_XYZ")
        cal_x = float(macro.variables["cal_x"])
        cal_y = float(macro.variables["cal_y"])
        cal_z = float(macro.variables["cal_z"])
        t0_x = float(macro.variables["t0_x"])
        t0_y = float(macro.variables["t0_y"])
        t6_x = float(macro.variables["t6_x"])
        t6_y = float(macro.variables["t6_y"])
        final_offset_x = t6_x - t0_x
        final_offset_y = t6_y - t0_y
        self.gcode.run_script_from_command(
            # Select the target first, then force PLACE+GRAB.  _T_INNER alone
            # skips the mechanical action when this is already the active
            # tool, which would leave a bad grab untouched.
            f"_T_INNER T={nozzle} MAP=0\n"
            "M400\n"
            f"PLACE_NOZZLE NOZZLE_N={nozzle}\n"
            "M400\n"
            f"GRAB_NOZZLE NOZZLE_N={nozzle}\n"
            "M400\n"
            "G91\n"
            "G1 E3 F60\n"
            "G90\n"
            "M400\n"
            "SET_AXIS_LIMIT AXIS=Y MAX=375.0\n"
            f"X_Y_MOVE_CAPTRUE X={t6_x} Y={t6_y} SPEED=6000 "
            f"INDEX={nozzle}\n"
            "G4 P500\n"
            f"X_Y_MOVE_CAPTRUE X={t6_x + 1.0} Y={t6_y} SPEED=100 "
            f"INDEX={nozzle} SUFFIX=\"_A\"\n"
            "G4 P500\n"
            "RUN_SHELL_COMMAND CMD=CALIB_MM_PER_PX "
            f"PARAMS=\"--img-a nozzle_{nozzle}.jpg "
            f"--img-b nozzle_{nozzle}_A.jpg --nozzle {nozzle} "
            f"--out-json /home/sovol/klipper/imgs/"
            f"mm_per_px_calib_result_{nozzle}.json "
            "--debug-dir /home/sovol/klipper/imgs/debug_mm_per_px\"\n"
            "G4 P500\n"
            f"TOOL_X_Y_PIXEL_PER_MM_HANDLE NOZZLE={nozzle} TYPE=0\n"
            "G4 P500\n"
            f"TOOL_NOZZLE_CENTER_OFFSET_HANDLE NOZZLE={nozzle} TYPE=0\n"
            "G4 P500\n"
            "RUN_SHELL_COMMAND CMD=CALC_TOOL_OFFSET "
            f"PARAMS=\"--nozzle {nozzle} --use-scale-T0 "
            "--T0-json /home/sovol/klipper/imgs/"
            "mm_per_px_calib_result.json "
            f"--Ti-json /home/sovol/klipper/imgs/"
            f"mm_per_px_calib_result_{nozzle}.json\"\n"
            "G4 P500\n"
            f"TOOL_CAL_X_Y_OFFSET_HANDLE NOZZLE={nozzle} TYPE=0 DEBUG=1\n"
            "G4 P500\n"
            f"TOOL_CAL_X_Y_OFFSET_AVERAGE_HANDLE NOZZLE={nozzle}\n"
            "G4 P500\n"
            f"LOAD_TOOL_OFFSET_RESULT NOZZLE={nozzle} "
            f"OFFSET_X={final_offset_x} OFFSET_Y={final_offset_y}\n"
            "SYNC_ACTIVE_TOOL_OFFSET_RUNTIME AXES=XY\n"
            "M400\n"
            f"MOVE_TO_MACHINE_POSITION Z={cal_z} F=6000\n"
            "G90\n"
            f"G1 X{cal_x} Y300 F6000\n"
            f"G1 Y{cal_y} F9000\n"
            "G4 P500\n"
            "TOOL_CALIBRATE_TOOL_OFFSET\n"
            "M400\n"
            f"TOOL_CALIBRATE_SAVE_TOOL_OFFSET SECTION=\"tool T{nozzle}\" "
            "ATTRIBUTE=\"gcode_z_offset\" RUNTIME_ONLY=1\n"
            "M400\n"
            "MOVE_TO_MACHINE_POSITION Y=300 F=6000\n"
            "M400\n"
            "NC_RESTORE_AXIS_LIMIT")

    def cmd_TOOL_Z_OFFSET_CHECK_RETRY(self, gcmd):
        offsets = self._get_active_tool_z_offsets()
        if len(offsets) < 2:
            gcmd.respond_info(
                "Z offset comparison skipped: fewer than two active "
                "flexible tools")
            return

        # The 0.4mm pairwise limit remains a hard error.  The retry decision
        # uses Z only, but a selected tool is regrabbed and recalibrated in
        # X, Y, and Z once.
        self._check_z_error_limit(offsets)
        retry_nozzles = self._find_z_retry_nozzles(offsets)
        if not retry_nozzles:
            gcmd.respond_info("T1-T6 Z offsets passed; no retry required")
            return

        for nozzle, deviation, other_mean in retry_nozzles:
            gcmd.respond_info(
                f"T{nozzle} Z offset {offsets[nozzle]:.3f}mm differs "
                f"from the other-tool mean {other_mean:.3f}mm by "
                f"{deviation:.3f}mm; regrabbing T{nozzle} and retrying "
                "XYZ calibration once")
            self._retry_tool_xyz_calibration(nozzle)

        final_offsets = self._get_active_tool_z_offsets()
        self._check_z_error_limit(final_offsets)
        remaining = self._find_z_retry_nozzles(final_offsets)
        if remaining:
            details = ", ".join(
                f"T{nozzle}={final_offsets[nozzle]:.3f}mm"
                for nozzle, _deviation, _other_mean in remaining)
            gcmd.respond_info(
                "XYZ calibration retry completed; Z offsets still over the "
                f"0.2mm retry threshold (no second retry): {details}")
        else:
            gcmd.respond_info("XYZ calibration retry completed successfully")

def load_config(config):
    return ToolXYCheck(config)
