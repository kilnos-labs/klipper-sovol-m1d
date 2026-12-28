# /home/sovol/klipper/klippy/extras/chess_step_calc.py
# -*- coding: utf-8 -*-

import os
import math
import numpy as np

try:
    import cv2
except Exception:
    cv2 = None


def _parse_pair_int(s, default=(11, 8)):
    if not s:
        return default
    s = str(s).strip()
    if "," in s:
        a, b = s.split(",", 1)
    elif "x" in s.lower():
        a, b = s.lower().split("x", 1)
    else:
        return default
    return (int(a), int(b))


def _find_corners_sb(img, pattern):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
    if (not ok) or corners is None:
        raise RuntimeError("findChessboardCornersSB failed: no corners")
    return corners.reshape(-1, 2).astype(np.float32)


def _make_obj_points(pattern, square_mm):
    cols, rows = pattern
    obj = []
    for r in range(rows):
        for c in range(cols):
            obj.append([c * square_mm, r * square_mm])
    return np.array(obj, dtype=np.float32)


def _fit_homography(src_xy, dst_xy, ransac_th=2.0):
    H, mask = cv2.findHomography(src_xy, dst_xy, cv2.RANSAC, float(ransac_th))
    if H is None:
        raise RuntimeError("findHomography failed")
    return H.astype(np.float64)


def _ptrans_point(pt_xy, H):
    pt = np.array(pt_xy, dtype=np.float64).reshape(1, 1, 2)
    out = cv2.perspectiveTransform(pt, H).reshape(2)
    return out.astype(np.float64)


def _safe_float(v, default=None):
    try:
        return float(v)
    except Exception:
        return default


class ChessStepCalc:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")

        if cv2 is None:
            raise config.error("OpenCV(cv2) import failed.")

        self.gcode.register_command(
            "CHESS_STEP_CALC",
            self.cmd_CHESS_STEP_CALC,
            desc="Compute delta(mm) from chessboard corners and optionally store X rotation_distance result"
        )

    def _resolve_paths(self, gcmd):
        a_path = gcmd.get("A", None)
        b_path = gcmd.get("B", None)
        debug_out = gcmd.get("DEBUG_OUT", None)

        if a_path and b_path:
            return a_path, b_path, debug_out

        tool = gcmd.get_int("TOOL", None, minval=0)
        if tool is None:
            raise gcmd.error("Need A=... and B=... or TOOL=...")

        base = "/home/sovol/klipper/chess_imgs"
        a_path = os.path.join(base, "t%d_step_A.jpg" % tool)
        b_path = os.path.join(base, "t%d_step_B.jpg" % tool)
        if debug_out is None:
            debug_out = os.path.join(base, "t%d_step_debug.jpg" % tool)
        return a_path, b_path, debug_out

    def _store_result(self, gcmd, new_rot, result_to):
        if not result_to:
            return
        target = str(result_to).upper().strip()
        if target not in ("PRIMARY", "DUAL"):
            raise gcmd.error("RESULT_TO must be PRIMARY or DUAL")

        store = self.printer.lookup_object("x_rot_calc_store")
        if target == "PRIMARY":
            store.primary_result = float(new_rot)
        else:
            store.dual_result = float(new_rot)

        gcmd.respond_info(
            "Stored calculated rotation_distance:"
            "\n  TARGET=%s"
            "\n  VALUE=%.9f"
            % (target, float(new_rot))
        )

    def cmd_CHESS_STEP_CALC(self, gcmd):
        try:
            a_path, b_path, debug_out = self._resolve_paths(gcmd)

            if not os.path.exists(a_path):
                raise gcmd.error("File not found: A=%s" % a_path)
            if not os.path.exists(b_path):
                raise gcmd.error("File not found: B=%s" % b_path)

            idx = int(gcmd.get("IDX", 38))
            design_mm = _safe_float(gcmd.get("DESIGN_MM", 100.0), 100.0)
            cur_rot = _safe_float(gcmd.get("CUR_ROT", 39.0), 39.0)
            pattern = _parse_pair_int(gcmd.get("PATTERN", "11,8"), (11, 8))
            square_mm = _safe_float(gcmd.get("SQUARE_MM", 1.5), 1.5)
            ransac_th = _safe_float(gcmd.get("RANSAC_TH", 2.0), 2.0)

            axis = str(gcmd.get("AXIS", "X")).upper().strip()
            if axis not in ("X", "Y", "XY"):
                axis = "X"

            store_result = int(gcmd.get("STORE_RESULT", 0))
            result_to = gcmd.get("RESULT_TO", None)

            imgA = cv2.imread(a_path)
            imgB = cv2.imread(b_path)
            if imgA is None:
                raise gcmd.error("cv2.imread failed: A=%s" % a_path)
            if imgB is None:
                raise gcmd.error("cv2.imread failed: B=%s" % b_path)

            cA = _find_corners_sb(imgA, pattern)
            cB = _find_corners_sb(imgB, pattern)
            n = cA.shape[0]
            if idx < 0 or idx >= n:
                raise gcmd.error("IDX out of range. got %d, but corners=%d" % (idx, n))

            obj_mm = _make_obj_points(pattern, square_mm)

            H_A_img2mm = _fit_homography(cA, obj_mm, ransac_th=ransac_th)
            H_AB = _fit_homography(cA, cB, ransac_th=ransac_th)
            H_BA = np.linalg.inv(H_AB)

            a_px = cA[idx]
            b_px = cB[idx]
            a_prime_px = _ptrans_point(b_px, H_BA)

            a_mm = _ptrans_point(a_px, H_A_img2mm)
            a_prime_mm = _ptrans_point(a_prime_px, H_A_img2mm)

            d_px = a_prime_px - a_px
            d_mm = a_prime_mm - a_mm

            dx_px, dy_px = float(d_px[0]), float(d_px[1])
            dx_mm, dy_mm = float(d_mm[0]), float(d_mm[1])

            if axis == "X":
                measured = abs(dx_mm)
                signed_measured = dx_mm
            elif axis == "Y":
                measured = abs(dy_mm)
                signed_measured = dy_mm
            else:
                measured = float(math.hypot(dx_mm, dy_mm))
                signed_measured = measured

            new_rot = None
            if cur_rot is not None and design_mm and design_mm > 1e-9:
                new_rot = float(cur_rot * ((measured + float(design_mm)) / float(design_mm)))

            lines = []
            lines.append("=== CHESS_STEP_CALC ===")
            lines.append("A=%s" % a_path)
            lines.append("B=%s" % b_path)
            lines.append("PATTERN=%s  SQUARE_MM=%.6f  IDX=%d" % (str(pattern), float(square_mm), idx))
            lines.append("AXIS=%s  DESIGN_MM=%.6f  CUR_ROT=%s" % (axis, float(design_mm), str(cur_rot)))
            lines.append("")
            lines.append("A(px)      = (%.3f, %.3f)" % (float(a_px[0]), float(a_px[1])))
            lines.append("B(px)      = (%.3f, %.3f)" % (float(b_px[0]), float(b_px[1])))
            lines.append("A'(px)     = (%.3f, %.3f)   [B back-projected into A]" % (float(a_prime_px[0]), float(a_prime_px[1])))
            lines.append("d(px)      = (dx=%.3f, dy=%.3f)" % (dx_px, dy_px))
            lines.append("")
            lines.append("A(mm)      = (%.6f, %.6f)" % (float(a_mm[0]), float(a_mm[1])))
            lines.append("A'(mm)     = (%.6f, %.6f)" % (float(a_prime_mm[0]), float(a_prime_mm[1])))
            lines.append("d(mm)      = (dx=%.6f, dy=%.6f)" % (dx_mm, dy_mm))
            lines.append("measured(%s)= %.6f   signed=%.6f" % (axis, float(measured), float(signed_measured)))

            if new_rot is not None:
                lines.append("")
                lines.append(">>> SUGGEST new rotation_distance = %.9f" % new_rot)

            if debug_out:
                try:
                    vis = imgA.copy()
                    cv2.circle(vis, tuple(np.round(a_px).astype(int)), 6, (0, 255, 0), -1)
                    cv2.circle(vis, tuple(np.round(a_prime_px).astype(int)), 6, (0, 0, 255), -1)
                    cv2.line(
                        vis,
                        tuple(np.round(a_px).astype(int)),
                        tuple(np.round(a_prime_px).astype(int)),
                        (255, 0, 0),
                        2
                    )
                    cv2.imwrite(debug_out, vis)
                    lines.append("")
                    lines.append("DEBUG_OUT saved: %s" % debug_out)
                except Exception as e:
                    lines.append("")
                    lines.append("DEBUG_OUT failed: %s" % str(e))

            self.gcode.respond_info("\n".join(lines))

            if store_result and new_rot is not None:
                self._store_result(gcmd, new_rot, result_to)

        except Exception as e:
            raise gcmd.error("CHESS_STEP_CALC failed: %s" % str(e))


def load_config(config):
    return ChessStepCalc(config)