"""Pharmacy rover: verify patient, check prescribed medicines on shelf, report status.

This script drives the robot deterministically: it does not use the ROSA agent or an
LLM. It calls the same ROS helpers that the agent tools wrap (vision_tools.get_client,
odom_tools.get_robot, and the Mover primitives) and decides every step in Python.

Usage (inside container, sensor fusion + vision launches running):
    python3 /workspace/vision/medicine_status_cleanup.py
    python3 /workspace/vision/medicine_status_cleanup.py --db /workspace/vision/patients_medicines.csv

Flow:
  - Robot starts at counter/origin.
  - Prompts for patient first name, last name, DOB (MM-DD-YYYY).
  - Verifies patient against CSV database.
  - If matched and medicines assigned, asks visitor for approval to check shelf.
  - Turns 180 deg (shelf behind robot, ~2-2.5 m), takes picture, approaches shelf,
    and looks for each medicine by colored circular sticker.
  - Returns to the counter pose and reports medicine availability.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from collections import OrderedDict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "odometry"))

import odom_tools  # noqa: E402
import vision_tools  # noqa: E402
from transforms import distance_and_bearing, wrap_angle  # noqa: E402

DEFAULT_DB = os.path.join(HERE, "patients_medicines.csv")

SHELF_APPROACH_MAX_M = 2.2
SHELF_APPROACH_STEP_M = 0.30
SHELF_APPROACH_STEPS = 5

SEARCH_STEP_DEG = 30.0
CENTER_STEP_DEG = 15.0
MAX_SEARCH_TURNS = int(360 / SEARCH_STEP_DEG)

APPROACH_MAX_STEPS = 8
MEDICINE_APPROACH_MAX_M = 0.8
MAX_ATTEMPTS = 3
MAX_WORK_RADIUS_M = 3.5

RETURN_MAX_M = 3.0
RETURN_STEP_M = 0.40
RETURN_MAX_STEPS = 8
CHECK_RETURN_PATH = True


def log_decision(reason, action=None):
    print(f"[DECISION] {reason}")
    if action:
        print(f"[ACTION]   {action}")


def log_tool(name, **kwargs):
    args = ", ".join(f"{k}={v!r}" for k, v in kwargs.items())
    print(f"[TOOL CALL] {name}({args})")


def log_result(name, result):
    print(f"[TOOL RESULT] {name}: {result}")


def fmt_pose(robot):
    x, y, th = robot.pose()
    return f"x={x:.2f} m, y={y:.2f} m, heading={math.degrees(th):.1f} deg"


def pose_distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def wait_settle(seconds=0.3):
    time.sleep(seconds)


def result_row(med, status, detail):
    return {
        "medicine": med["medicine_name"],
        "color": med["sticker_color"],
        "code": med.get("medicine_code", ""),
        "quantity": med.get("quantity", ""),
        "status": status,
        "detail": detail,
    }


def ask_vision(target=""):
    log_tool("vision.ask", target=target)
    ans = vision_tools.get_client().ask(target)
    if isinstance(ans, dict):
        summary = {
            "target_visible": ans.get("target_visible"),
            "position": ans.get("position"),
            "size": ans.get("size"),
            "path_clear": ans.get("path_clear"),
            "obstacle_ahead": ans.get("obstacle_ahead"),
            "error": ans.get("error"),
        }
        log_result("vision.ask", summary)
        if ans.get("description"):
            print(f"[VISION DESC] {ans.get('description')}")
    else:
        log_result("vision.ask", ans)
    return ans


def is_visible(answer):
    return isinstance(answer, dict) and not answer.get("error") and bool(answer.get("target_visible"))


def ask_until_visible(target, attempts=2, delay=0.25):
    last = None
    for i in range(attempts):
        last = ask_vision(target)
        if is_visible(last):
            return last
        if i < attempts - 1:
            time.sleep(delay)
    return last if last is not None else {"error": "No vision answer."}


def load_database(path):
    patients = OrderedDict()
    with open(path, newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        for row in reader:
            pid = str(row.get("patient_id", "")).strip()
            first = str(row.get("first_name", "")).strip()
            last = str(row.get("last_name", "")).strip()
            dob = normalize_dob(str(row.get("dob", "")).strip())
            key = pid or f"{first.lower()}|{last.lower()}|{dob}"
            if key not in patients:
                patients[key] = {
                    "patient_id": pid,
                    "first_name": first,
                    "last_name": last,
                    "dob": dob,
                    "medicines": [],
                }
            patients[key]["medicines"].append({
                "medicine_name": str(row.get("medicine_name", "")).strip(),
                "medicine_code": str(row.get("medicine_code", "")).strip(),
                "sticker_color": str(row.get("sticker_color", "")).strip().lower(),
                "quantity": str(row.get("quantity", "")).strip(),
            })
    return list(patients.values())


def normalize_dob(dob):
    raw = dob.strip().replace("/", "-").replace(".", "-").replace(" ", "")
    parts = [p for p in raw.split("-") if p]
    if len(parts) == 3:
        if len(parts[0]) == 4:
            y, m, d = parts
        else:
            m, d, y = parts
        if y.isdigit() and m.isdigit() and d.isdigit():
            return f"{int(m):02d}-{int(d):02d}-{int(y):04d}"
    return raw


def find_patient(patients, first_name, last_name, dob):
    fn = first_name.strip().lower()
    ln = last_name.strip().lower()
    dob_n = normalize_dob(dob)
    for p in patients:
        if (p["first_name"].strip().lower() == fn and
                p["last_name"].strip().lower() == ln and
                normalize_dob(p["dob"]) == dob_n):
            return p
    return None


def prompt_patient_details():
    print("\n=== Pharmacy Counter ===")
    print("Please enter patient details.")
    first = input("First name: ").strip()
    last = input("Last name: ").strip()
    dob = input("Date of birth (MM-DD-YYYY): ").strip()
    return first, last, dob


def medicine_target(med):
    color = med["sticker_color"]
    name = med["medicine_name"]
    return f"{color} circular sticker for {name} medicine"


def describe_shelf():
    ans = ask_vision("")
    if not isinstance(ans, dict) or ans.get("error"):
        print(f"Shelf photo error: {ans.get('error') if isinstance(ans, dict) else ans}")
        return ans
    print(f"Shelf view: {ans.get('description', '')}")
    return ans


def target_color_seen(ans, color):
    if not isinstance(ans, dict) or ans.get("error"):
        return False
    color = str(color).lower().strip()
    if not color:
        return False
    return color in str(ans.get("description", "")).lower()


def search_for_target(robot, target, max_turns=MAX_SEARCH_TURNS):
    max_turns = max(1, min(int(max_turns), MAX_SEARCH_TURNS))
    log_decision(f"Searching for '{target}' from current pose {fmt_pose(robot)}.",
                 f"Check current view, then rotate up to {max_turns}x{SEARCH_STEP_DEG:.0f} deg")
    ans = ask_until_visible(target, attempts=2)
    if is_visible(ans):
        log_decision(f"Target '{target}' already visible.", "No search rotation needed")
        return True, ans
    for i in range(max_turns):
        log_decision(f"Target '{target}' not visible; scan step {i+1}/{max_turns}.",
                     f"Turn left {SEARCH_STEP_DEG:.0f} deg")
        log_tool("robot.turn", direction="left", degrees=SEARCH_STEP_DEG, reason=f"scan for {target}")
        before = robot.pose()
        robot.turn(math.radians(SEARCH_STEP_DEG))
        wait_settle(0.25)
        log_result("robot.turn", f"pose {fmt_pose(robot)} delta_heading={math.degrees(wrap_angle(robot.pose()[2]-before[2])):+.1f} deg")
        ans = ask_until_visible(target, attempts=2)
        if is_visible(ans):
            log_decision(f"Found '{target}' during scan.", "Stop scanning")
            return True, ans
    log_decision(f"Target '{target}' not found after {max_turns} scan steps.", "Report not seen")
    return False, ans


def approach_target(robot, target, color, origin=None, max_radius=None,
                    max_dist=MEDICINE_APPROACH_MAX_M):
    """Approach a visible target but confirm as soon as the target color is seen."""
    traveled = 0.0
    log_decision(f"Approaching '{target}' (color={color}, max {max_dist:.2f} m).",
                 "Confirm immediately when target color is seen")
    ans = ask_until_visible(target, attempts=2)

    for step_idx in range(APPROACH_MAX_STEPS):
        if not is_visible(ans):
            log_decision(f"'{target}' not visible before/while approaching.", "Stop approach")
            return target_color_seen(ans, color), ans, traveled

        if target_color_seen(ans, color):
            log_decision(f"Target color '{color}' seen.", "Mark available")
            return True, ans, traveled

        pos = ans.get("position", "none")
        size = ans.get("size", "none")
        path_clear = bool(ans.get("path_clear", False))
        obstacle = str(ans.get("obstacle_ahead", "none"))
        log_decision(f"Approach step {step_idx+1}: pos={pos} size={size} "
                     f"path_clear={path_clear} obstacle={obstacle}.",
                     "Decide next movement")

        if pos in ("left", "right"):
            direction = "left" if pos == "left" else "right"
            sign = 1.0 if pos == "left" else -1.0
            log_tool("robot.turn", direction=direction, degrees=CENTER_STEP_DEG, reason=f"center {target}")
            before = robot.pose()
            robot.turn(math.radians(sign * CENTER_STEP_DEG))
            wait_settle(0.25)
            log_result("robot.turn", f"pose {fmt_pose(robot)} delta_heading={math.degrees(wrap_angle(robot.pose()[2]-before[2])):+.1f} deg")
            ans = ask_until_visible(target, attempts=2)
            continue

        if not path_clear:
            log_decision(f"Path blocked by '{obstacle}'.", "Stop approach; do not drive")
            return False, ans, traveled

        if (origin is not None and max_radius is not None and
                pose_distance(robot.pose(), origin) >= max_radius):
            log_decision(f"Reached work-radius limit ({max_radius:.2f} m from counter).",
                         "Stop approach")
            return False, ans, traveled

        step = 0.20 if size == "small" else 0.12
        if traveled + step > max_dist:
            step = max(0.0, max_dist - traveled)
        if step < 0.05:
            break

        log_tool("robot.straight", distance_m=step, reason=f"approach {target}")
        before = robot.pose()
        robot.straight(step)
        traveled += step
        wait_settle(0.3)
        log_result("robot.straight", f"pose {fmt_pose(robot)} moved={pose_distance(before, robot.pose()):.2f} m total={traveled:.2f} m")
        ans = ask_until_visible(target, attempts=2)

    return target_color_seen(ans, color), ans, traveled


def check_medicine_on_shelf(robot, med, attempt=1, max_attempts=MAX_ATTEMPTS,
                            origin=None, max_radius=None):
    target = medicine_target(med)
    name = med["medicine_name"]
    color = med["sticker_color"]
    print(f"\nLooking for {name} ({color} circular sticker)... attempt {attempt}/{max_attempts}")
    log_decision(f"Verify medicine '{name}' with {color} sticker (attempt {attempt}/{max_attempts}).",
                 f"Search for '{target}'")

    found, ans = search_for_target(robot, target, max_turns=MAX_SEARCH_TURNS)
    used_target = target
    if not found:
        fallback = f"{color} circular sticker"
        log_decision(f"Primary target not found for '{name}'.", f"Fallback search '{fallback}'")
        found, ans = search_for_target(robot, fallback, max_turns=MAX_SEARCH_TURNS)
        used_target = fallback

    if found and target_color_seen(ans, color):
        log_decision(f"Color '{color}' seen for '{name}'.", "Mark available immediately; skip closer approach")
        print(f"  RESULT: {name} [{color}] -> AVAILABLE (color seen during search)")
        return result_row(med, "available", f"color seen during search (attempt {attempt})")

    if found:
        print(f"  Seen candidate: {vision_tools.format_answer(ans)}")
        log_decision(f"Candidate found for '{name}'.", "Do brief approach; confirm if color seen")
        confirmed, ans2, traveled = approach_target(robot, used_target, color,
                                                    origin=origin, max_radius=max_radius)
        if confirmed or target_color_seen(ans2, color):
            log_decision(f"Color '{color}' confirmed for '{name}'.", "Mark available")
            print(f"  RESULT: {name} [{color}] -> AVAILABLE (color confirmed)")
            return result_row(med, "available",
                              f"color confirmed after approach {traveled:.2f} m (attempt {attempt})")
        log_decision(f"Candidate seen but color '{color}' not confirmed for '{name}'.",
                     "Treat as not confirmed in this attempt")

    if attempt < max_attempts:
        log_decision(f"Medicine '{name}' not confirmed on attempt {attempt}.",
                     "No automatic extra attempt; caller may ask the visitor to retry")
    else:
        log_decision(f"Medicine '{name}' not confirmed after {attempt} attempts.", "Mark not seen")

    print(f"  RESULT: {name} [{color}] -> NOT SEEN (attempt {attempt})")
    return result_row(med, "not seen", f"not confirmed after attempt {attempt}")


def return_to_origin(robot, origin=(0.0, 0.0, 0.0)):
    pose = robot.pose()
    dist, bearing = distance_and_bearing(pose, origin[0], origin[1])
    if dist < 0.10:
        log_decision("Already close to origin.", "Stop")
        robot.stop()
        return 0.0

    target_dist = min(dist, RETURN_MAX_M)
    log_decision(f"Returning to counter/origin from {fmt_pose(robot)}.",
                 f"Turn {math.degrees(bearing):+.1f} deg, drive {target_dist:.2f} m (capped from {dist:.2f} m)")
    print(f"\nReturning to counter/origin from {fmt_pose(robot)}...")

    log_tool("robot.turn", bearing_deg=round(math.degrees(bearing), 1), reason="face origin")
    before = robot.pose()
    robot.turn(bearing)
    wait_settle(0.2)
    log_result("robot.turn", f"pose {fmt_pose(robot)} delta_heading={math.degrees(wrap_angle(robot.pose()[2]-before[2])):+.1f} deg")

    remaining = target_dist
    for _ in range(RETURN_MAX_STEPS):
        pose = robot.pose()
        cur_dist, cur_bearing = distance_and_bearing(pose, origin[0], origin[1])
        if cur_dist < 0.15:
            log_decision(f"Close to origin ({cur_dist:.2f} m).", "Stop")
            break
        if abs(cur_bearing) > math.radians(15):
            log_tool("robot.turn", bearing_deg=round(math.degrees(cur_bearing), 1), reason="re-aim origin")
            robot.turn(cur_bearing)
            wait_settle(0.2)
            cur_dist, _ = distance_and_bearing(robot.pose(), origin[0], origin[1])
        step = min(RETURN_STEP_M, cur_dist, remaining)
        if step < 0.05:
            break

        if CHECK_RETURN_PATH:
            look = ask_vision("")
            if not isinstance(look, dict) or look.get("error"):
                log_decision("Return-path vision check failed.", "Stop return for safety")
                break
            if not look.get("path_clear", False):
                log_decision(f"Obstacle '{look.get('obstacle_ahead', 'obstacle')}' on return path.",
                             "Stop return for safety")
                break

        log_tool("robot.straight", distance_m=round(step, 2), reason="return toward origin")
        before = robot.pose()
        robot.straight(step)
        wait_settle(0.25)
        moved = pose_distance(before, robot.pose())
        remaining -= moved
        log_result("robot.straight", f"pose {fmt_pose(robot)} moved={moved:.2f} m dist_to_origin={distance_and_bearing(robot.pose(), origin[0], origin[1])[0]:.2f} m")
        if moved < 0.03:
            log_decision("Robot not moving as expected during return.", "Stop to avoid runaway")
            break
        if remaining <= 0.05:
            break

    robot.stop()
    final = robot.pose()
    log_decision("Return complete/stopped.",
                 f"Final pose {fmt_pose(robot)} dist_to_origin={distance_and_bearing(final, origin[0], origin[1])[0]:.2f} m")
    return target_dist


def report_results(patient, results):
    print("\n" + "=" * 60)
    print("PHARMACY SHELF CHECK REPORT")
    print("=" * 60)
    print(f"Patient: {patient['first_name']} {patient['last_name']} "
          f"(DOB: {patient['dob']}, ID: {patient.get('patient_id','')})")
    print("Medicines checked:")
    for r in results:
        print(f" - {r['medicine']} (code {r['code']}, sticker {r['color']}, qty {r['quantity']}): {r['status'].upper()}")
        print(f"   detail: {r['detail']}")
    seen = [r['medicine'] for r in results if r['status'] == 'available']
    missing = [r['medicine'] for r in results if r['status'] == 'not seen']
    not_checked = [r['medicine'] for r in results if r['status'] == 'not checked']
    print("-" * 60)
    print(f"Confirmed available: {', '.join(seen) if seen else 'none'}")
    print(f"Not seen: {', '.join(missing) if missing else 'none'}")
    if not_checked:
        print(f"Not checked: {', '.join(not_checked)}")
    print("=" * 60)


def parse_args():
    parser = argparse.ArgumentParser(description="Pharmacy rover medicine shelf check.")
    parser.add_argument("--db", default=DEFAULT_DB, help="Path to patient medicine CSV")
    return parser.parse_args()


def safe_cleanup():
    try:
        odom_tools.get_robot().stop()
    except Exception:
        pass
    try:
        vision_tools.close_client()
    except Exception:
        pass
    try:
        odom_tools.close_robot()
    except Exception:
        pass


def main():
    args = parse_args()
    db_path = args.db
    if not os.path.exists(db_path):
        print(f"Database not found: {db_path}")
        print("Pass --db /path/to/patients_medicines.csv")
        raise SystemExit(1)

    patients = load_database(db_path)
    if not patients:
        print("No patients found in database.")
        raise SystemExit(1)

    robot = odom_tools.get_robot()
    if not robot.ready(timeout=10.0):
        print("No /odometry/filtered. Is sensor fusion launch running?")
        raise SystemExit(1)
    try:
        vision_tools.get_client()
    except Exception as e:
        print(f"Vision client error: {e}")
        raise SystemExit(1)

    print(f"Loaded patient database: {db_path} ({len(patients)} patients)")
    print(f"Robot at counter: {fmt_pose(robot)}")

    try:
        first, last, dob = prompt_patient_details()
        patient = find_patient(patients, first, last, dob)
        if not patient:
            print("\nPatient not found. Please check first name, last name, and DOB (MM-DD-YYYY).")
            return

        print(f"\nPatient verified: {patient['first_name']} {patient['last_name']} (DOB {patient['dob']})")
        meds = patient.get("medicines", [])
        if not meds:
            print("No medicines assigned to this patient.")
            return

        print("Medicines assigned:")
        for m in meds:
            print(f" - {m['medicine_name']} (code {m['medicine_code']}, sticker {m['sticker_color']}, qty {m['quantity']})")

        approve = input("\nMay I visit the shelf to check if these medicines are available? [y/N]: ").strip().lower()
        if approve not in ("y", "yes"):
            print("Okay. I will remain at the counter.")
            return

        origin = robot.pose()
        log_decision("Patient verified and visitor approved shelf check.", "Turn 180 deg to face shelf behind counter")
        log_tool("robot.turn", direction="left", degrees=180.0, reason="face shelf behind counter")
        before = robot.pose()
        print(f"\nTurning 180 degrees to face shelf... Current {fmt_pose(robot)}")
        robot.turn(math.radians(180.0))
        wait_settle(0.5)
        log_result("robot.turn", f"pose {fmt_pose(robot)} delta_heading={math.degrees(wrap_angle(robot.pose()[2]-before[2])):+.1f} deg")
        print(f"Facing shelf: {fmt_pose(robot)}")

        log_decision("Facing shelf.", "Take shelf picture/description before approaching")
        print("\nTaking shelf picture...")
        describe_shelf()

        log_decision("Start shelf approach.", f"Move closer in steps, max {SHELF_APPROACH_MAX_M:.2f} m from origin")
        print("\nApproaching shelf area for closer inspection...")
        for i in range(SHELF_APPROACH_STEPS):
            pose = robot.pose()
            from_origin = pose_distance(pose, origin)
            if from_origin >= SHELF_APPROACH_MAX_M - 0.1:
                log_decision(f"Within max shelf distance ({from_origin:.2f} m from origin).", "Stop approaching")
                break
            step = min(SHELF_APPROACH_STEP_M, SHELF_APPROACH_MAX_M - from_origin)
            if step < 0.05:
                break
            log_decision(f"Shelf approach step {i+1}: {from_origin:.2f} m from origin.", "Check path with vision before moving")
            look = ask_vision("")
            if not isinstance(look, dict) or look.get("error"):
                log_decision("Shelf path vision check failed.", "Stop approaching shelf")
                print("  Stopping approach: no usable path check.")
                break
            if not look.get("path_clear", False):
                log_decision(f"Obstacle ahead: {look.get('obstacle_ahead', 'obstacle')}.", "Stop approaching shelf")
                print(f"  Stopping approach: {look.get('obstacle_ahead', 'obstacle')} ahead.")
                break
            log_decision("Path clear.", f"Drive forward {step:.2f} m toward shelf")
            log_tool("robot.straight", distance_m=step, reason="approach shelf")
            before = robot.pose()
            print(f"  Moving {step:.2f} m closer to shelf (from origin {from_origin:.2f} m)...")
            robot.straight(step)
            wait_settle(0.3)
            log_result("robot.straight", f"pose {fmt_pose(robot)} moved={pose_distance(before, robot.pose()):.2f} m from_origin={pose_distance(robot.pose(), origin):.2f} m")

        results = []
        for idx, med in enumerate(meds):
            if pose_distance(robot.pose(), origin) > MAX_WORK_RADIUS_M:
                log_decision("Reached work-radius limit from counter.", "Stop checking further medicines")
                for rest in meds[idx:]:
                    results.append(result_row(rest, "not checked", "stopped at work-radius limit"))
                break
            attempt = 1
            result = check_medicine_on_shelf(robot, med, attempt=attempt, max_attempts=MAX_ATTEMPTS,
                                             origin=origin, max_radius=MAX_WORK_RADIUS_M)
            while result["status"] != "available" and attempt < MAX_ATTEMPTS:
                ans = input(f"Medicine {med['medicine_name']} not confirmed. Try another attempt? ({attempt+1}/{MAX_ATTEMPTS}) [y/N]: ").strip().lower()
                log_tool("user.approval", prompt=f"retry {med['medicine_name']}", answer=ans)
                if ans not in ("y", "yes"):
                    log_decision(f"User declined extra attempt for {med['medicine_name']}.", "Move to next medicine")
                    break
                attempt += 1
                result = check_medicine_on_shelf(robot, med, attempt=attempt, max_attempts=MAX_ATTEMPTS,
                                                 origin=origin, max_radius=MAX_WORK_RADIUS_M)
            results.append(result)

        log_decision("All medicines checked.", "Return close to origin and stop")
        return_to_origin(robot, origin)
        robot.stop()
        log_result("robot.stop", "stopped at/near origin")
        report_results(patient, results)

    except KeyboardInterrupt:
        try:
            robot.stop()
        except Exception:
            pass
        print("\nInterrupted. Robot stopped.")
    finally:
        safe_cleanup()


if __name__ == "__main__":
    main()
