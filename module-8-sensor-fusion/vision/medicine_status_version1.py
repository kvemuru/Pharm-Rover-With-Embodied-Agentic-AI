"""Pharmacy rover: verify patient, check prescribed medicines on shelf, report status.

Usage (inside container, sensor fusion + vision launches running):
    python3 /workspace/vision/medicine_status.py
    python3 /workspace/vision/medicine_status.py --db /workspace/vision/patients_medicines.csv

Flow:
  - Robot starts at counter/origin.
  - Prompts for patient first name, last name, DOB (MM-DD-YYYY).
  - Verifies patient against CSV database.
  - If matched and medicines assigned, asks visitor for approval to check shelf.
  - Turns 180 deg (shelf behind robot, ~2-2.5 m), takes picture, approaches shelf,
    and looks for each medicine by colored circular sticker.
  - Returns to origin and reports medicine availability.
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
TARGET_DISTANCE_M = 0.25
SHELF_APPROACH_MAX_M = 2.2
SHELF_APPROACH_STEP_M = 0.30
SHELF_CLOSE_STEP_M = 0.15
SEARCH_STEP_DEG = 30.0
CENTER_STEP_DEG = 15.0
MAX_SEARCH_TURNS = int(360 / SEARCH_STEP_DEG)
MAX_APPROACH_STEPS = 20


def fmt_pose(robot):
    x, y, th = robot.pose()
    return f"x={x:.2f} m, y={y:.2f} m, heading={math.degrees(th):.1f} deg"


def pose_distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def wait_settle(seconds=0.3):
    time.sleep(seconds)


def ask_vision(target=""):
    return vision_tools.get_client().ask(target)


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
            dob = str(row.get("dob", "")).strip()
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


def find_patient(patients, first_name, last_name, dob):
    fn = first_name.strip().lower()
    ln = last_name.strip().lower()
    dob_n = dob.strip()
    for p in patients:
        if p["first_name"].lower() == fn and p["last_name"].lower() == ln and p["dob"] == dob_n:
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
    # Primary search target is the colored circular sticker; include medicine name for context.
    return f"{color} circular sticker for {name} medicine"


def describe_shelf():
    ans = ask_vision("")
    if ans.get("error"):
        print(f"Shelf photo error: {ans['error']}")
        return ans
    print(f"Shelf view: {ans.get('description', '')}")
    return ans


def search_for_target(robot, target):
    ans = ask_until_visible(target, attempts=2)
    if is_visible(ans):
        return True, ans
    for i in range(MAX_SEARCH_TURNS):
        robot.turn(math.radians(SEARCH_STEP_DEG))
        wait_settle(0.3)
        ans = ask_until_visible(target, attempts=2)
        if is_visible(ans):
            return True, ans
        if i % 3 == 2:
            print(f"  searching for {target}... heading {math.degrees(robot.pose()[2]):.0f} deg")
    return False, ans


def center_on_target(robot, target, max_turns=8):
    ans = None
    for _ in range(max_turns):
        ans = ask_until_visible(target, attempts=2)
        if not is_visible(ans):
            return ans
        if ans.get("position") == "center":
            return ans
        sign = 1.0 if ans.get("position") == "left" else -1.0
        robot.turn(math.radians(sign * CENTER_STEP_DEG))
        wait_settle(0.25)
    return ans


def approach_target(robot, target, max_dist=SHELF_APPROACH_MAX_M):
    traveled = 0.0
    ans = ask_until_visible(target, attempts=2)
    if not is_visible(ans):
        return False, ans, traveled

    for _ in range(MAX_APPROACH_STEPS):
        if not is_visible(ans):
            ans = ask_until_visible(target, attempts=2)
            if not is_visible(ans):
                return False, ans, traveled

        pos = ans.get("position", "none")
        size = ans.get("size", "none")
        path_clear = bool(ans.get("path_clear", False))
        obstacle = str(ans.get("obstacle_ahead", "none"))

        if pos in ("left", "right"):
            sign = 1.0 if pos == "left" else -1.0
            robot.turn(math.radians(sign * CENTER_STEP_DEG))
            wait_settle(0.25)
            ans = ask_until_visible(target, attempts=2)
            continue

        if size == "large":
            return True, ans, traveled

        if not path_clear and size != "large":
            obs_l = obstacle.lower()
            tgt_l = target.lower()
            if any(w in obs_l for w in tgt_l.split() if len(w) > 3):
                pass
            else:
                retry = ask_until_visible(target, attempts=2)
                if is_visible(retry) and bool(retry.get("path_clear", False)):
                    ans = retry
                elif is_visible(retry) and retry.get("position") == "center":
                    ans = retry
                else:
                    return False, ans, traveled

        step = SHELF_APPROACH_STEP_M if size == "small" else SHELF_CLOSE_STEP_M
        if traveled + step > max_dist:
            step = max(0.0, max_dist - traveled)
        if step < 0.05:
            return True, ans, traveled
        robot.straight(step)
        traveled += step
        wait_settle(0.3)
        ans = ask_until_visible(target, attempts=2)

    return is_visible(ans) and ans.get("size") in ("medium", "large"), ans, traveled


def check_medicine_on_shelf(robot, med):
    target = medicine_target(med)
    name = med["medicine_name"]
    color = med["sticker_color"]
    print(f"\nLooking for {name} ({color} circular sticker)...")

    found, ans = search_for_target(robot, target)
    if not found:
        # fallback: ask by color sticker only
        fallback = f"{color} circular sticker"
        print(f"  Not found as '{target}', trying '{fallback}'...")
        found, ans = search_for_target(robot, fallback)
        target = fallback

    if not found:
        print(f"  NOT SEEN: {name} ({color} sticker).")
        return {"medicine": name, "color": color, "code": med.get("medicine_code", ""),
                "quantity": med.get("quantity", ""), "status": "not seen", "detail": "not found during scan"}

    print(f"  Seen candidate: {vision_tools.format_answer(ans)}")
    approached, ans2, traveled = approach_target(robot, target)
    final_ans = ans2 if is_visible(ans2) else ans
    if is_visible(final_ans):
        final_ans = center_on_target(robot, target, max_turns=4) or final_ans

    visible = is_visible(final_ans)
    desc = (final_ans.get("description", "") if isinstance(final_ans, dict) else "").lower()
    color_seen = color.lower() in desc
    pos = final_ans.get("position") if isinstance(final_ans, dict) else "none"
    size = final_ans.get("size") if isinstance(final_ans, dict) else "none"

    if visible and (color_seen or size in ("medium", "large")):
        status = "available"
        detail = f"seen at {pos}, size {size}, approached {traveled:.2f} m"
    elif visible:
        status = "possibly available"
        detail = f"candidate seen at {pos}, size {size}, color not confirmed in description"
    else:
        status = "not seen"
        detail = "lost sight during approach"

    print(f"  RESULT: {name} [{color}] -> {status.upper()} ({detail})")
    return {"medicine": name, "color": color, "code": med.get("medicine_code", ""),
            "quantity": med.get("quantity", ""), "status": status, "detail": detail}


def return_to_origin(robot):
    pose = robot.pose()
    dist, bearing = distance_and_bearing(pose, 0.0, 0.0)
    if dist < 0.05:
        return 0.0
    print(f"\nReturning to counter/origin from {fmt_pose(robot)}...")
    robot.turn(bearing)
    wait_settle(0.3)
    dist, _ = distance_and_bearing(robot.pose(), 0.0, 0.0)
    if dist > 0.05:
        robot.straight(dist)
        wait_settle(0.5)
    final = robot.pose()
    heading_err = wrap_angle(0.0 - final[2])
    if abs(heading_err) > math.radians(5):
        robot.turn(heading_err)
        wait_settle(0.3)
    return dist


def report_results(patient, results):
    print("\n" + "=" * 60)
    print("PHARMACY SHELF CHECK REPORT")
    print("=" * 60)
    print(f"Patient: {patient['first_name']} {patient['last_name']} (DOB: {patient['dob']}, ID: {patient.get('patient_id','')})")
    print("Medicines checked:")
    for r in results:
        print(f" - {r['medicine']} (code {r['code']}, sticker {r['color']}, qty {r['quantity']}): {r['status'].upper()}")
        print(f"   detail: {r['detail']}")
    seen = [r['medicine'] for r in results if r['status'] == 'available']
    maybe = [r['medicine'] for r in results if r['status'] == 'possibly available']
    missing = [r['medicine'] for r in results if r['status'] == 'not seen']
    print("-" * 60)
    print(f"Confirmed available: {', '.join(seen) if seen else 'none'}")
    if maybe:
        print(f"Possibly available (needs confirmation): {', '.join(maybe)}")
    print(f"Not seen: {', '.join(missing) if missing else 'none'}")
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

        if not odom_tools._approved("Turn 180 degrees to face shelf, take picture, approach shelf and check medicines, then return to counter"):
            print("Declined. Robot did not move.")
            return

        origin = robot.pose()
        print(f"\nTurning 180 degrees to face shelf... Current {fmt_pose(robot)}")
        robot.turn(math.radians(180.0))
        wait_settle(0.5)
        print(f"Facing shelf: {fmt_pose(robot)}")

        print("\nTaking shelf picture...")
        describe_shelf()

        print("\nApproaching shelf area for closer inspection...")
        # Move closer in stages until we can scan; keep within max 2.2m from origin.
        for i in range(5):
            pose = robot.pose()
            from_origin = pose_distance(pose, origin)
            if from_origin >= SHELF_APPROACH_MAX_M - 0.1:
                break
            step = min(SHELF_APPROACH_STEP_M, SHELF_APPROACH_MAX_M - from_origin)
            if step < 0.05:
                break
            # Check path before moving closer
            look = ask_vision("")
            if not look.get("error") and not look.get("path_clear", True):
                print(f"  Stopping approach: {look.get('obstacle_ahead', 'obstacle')} ahead.")
                break
            print(f"  Moving {step:.2f} m closer to shelf (from origin {from_origin:.2f} m)...")
            robot.straight(step)
            wait_settle(0.3)

        results = []
        for med in meds:
            results.append(check_medicine_on_shelf(robot, med))

        return_to_origin(robot)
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
