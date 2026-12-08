"""ROSA agent for the pharmacy shelf-check workflow.

Usage (inside the container, with sensor fusion and vision launches running):
    python3 /workspace/vision/medicine_status_rosa_agent.py
    python3 /workspace/vision/medicine_status_rosa_agent.py --db /workspace/vision/patients_medicines.csv

The planner (default llama3.2 via Ollama/ROSA) calls pharmacy-specific tools.
The tools own the safety rules: patient lookup, human approval, bounded motion,
limited visual search, retry approval, return to counter, and final reporting.
The vision model used by the vision node remains VISION_MODEL (default gemma4).
"""
from __future__ import annotations

import argparse
import math
import os
import sys

from langchain_core.tools import tool
from langchain_ollama import ChatOllama
from rosa import ROSA, RobotSystemPrompts

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "odometry"))

import odom_tools  # noqa: E402
import vision_tools  # noqa: E402
from medicine_status import (  # noqa: E402
    DEFAULT_DB,
    SHELF_APPROACH_MAX_M,
    SHELF_APPROACH_STEP_M,
    ask_vision,
    check_medicine_on_shelf,
    find_patient,
    fmt_pose,
    load_database,
    pose_distance,
    prompt_patient_details,
    report_results,
    return_to_origin,
    wait_settle,
)

OLLAMA_MODEL = os.environ.get("OLLAMA_MODEL", "llama3.2")
OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://host.docker.internal:11434")
DB_PATH = os.environ.get("MEDICINE_DB", DEFAULT_DB)
MAX_RETRIES = 3

_patient = None
_results = []
_mission_approved = False


def _robot():
    return odom_tools.get_robot()


def _ready_error(robot):
    if robot.ready(timeout=10.0):
        return None
    return "No /odometry/filtered. Is the sensor fusion launch running? The robot did not move."


def _reset_mission():
    global _patient, _results, _mission_approved
    _patient = None
    _results = []
    _mission_approved = False


def _patient_summary(patient):
    lines = [
        f"Patient verified: {patient['first_name']} {patient['last_name']} "
        f"(DOB {patient['dob']}, ID {patient.get('patient_id', '')})",
        "Medicines assigned:",
    ]
    for med in patient.get("medicines", []):
        lines.append(
            f" - {med['medicine_name']} (code {med['medicine_code']}, "
            f"sticker {med['sticker_color']}, qty {med['quantity']})"
        )
    return "\n".join(lines)


def _store_result(result):
    name = result["medicine"].strip().lower()
    for i, old in enumerate(_results):
        if old["medicine"].strip().lower() == name:
            _results[i] = result
            return
    _results.append(result)


@tool
def verify_patient() -> str:
    """Prompt for first name, last name and DOB, then verify the patient in the CSV database. Call this first."""
    _reset_mission()
    global _patient
    robot = _robot()
    error = _ready_error(robot)
    if error:
        return error
    try:
        vision_tools.get_client()
    except Exception as exc:
        return f"Vision client error: {exc}. The robot did not move."
    try:
        patients = load_database(DB_PATH)
    except Exception as exc:
        return f"Could not load patient database {DB_PATH}: {exc}"
    if not patients:
        return f"No patients found in database: {DB_PATH}"
    first, last, dob = prompt_patient_details()
    patient = find_patient(patients, first, last, dob)
    if not patient:
        return "Patient not found. Check first name, last name and DOB (MM-DD-YYYY)."
    if not patient.get("medicines"):
        return f"Patient {first} {last} has no medicines assigned. The robot will stay at the counter."
    _patient = patient
    return _patient_summary(patient)


@tool
def approve_shelf_visit() -> str:
    """Ask the visitor and the human supervisor for permission to visit the shelf. Required before any motion."""
    global _mission_approved
    if _patient is None:
        return "Verify the patient before requesting shelf approval. The robot did not move."
    print(_patient_summary(_patient))
    answer = input("\nMay I visit the shelf to check if these medicines are available? [y/N]: ").strip().lower()
    if answer not in ("y", "yes"):
        return "Visitor declined the shelf visit. The robot will remain at the counter."
    description = (
        "Turn 180 degrees to face shelf, take picture, approach shelf and check medicines, "
        "then return to counter"
    )
    if not odom_tools._approved(description):
        return "Human supervisor declined motion. The robot did not move."
    _mission_approved = True
    return "Approved. The robot may face the shelf, inspect it, and return to the counter."


@tool
def face_shelf_and_describe() -> str:
    """Turn 180 degrees toward the shelf and take one describing photo. Requires approved shelf visit."""
    if not _mission_approved:
        return "Shelf visit is not approved. Call approve_shelf_visit first. The robot did not move."
    robot = _robot()
    before = robot.pose()
    robot.turn(math.radians(180.0))
    wait_settle(0.5)
    answer = ask_vision("")
    if isinstance(answer, dict) and answer.get("error"):
        return f"Facing shelf, but camera/vision error: {answer['error']}"
    description = answer.get("description", "") if isinstance(answer, dict) else str(answer)
    delta = math.degrees(robot.pose()[2] - before[2]) % 360.0
    return f"Facing shelf. Pose {fmt_pose(robot)}. Turned about {delta:.0f} deg. Shelf view: {description}"


@tool
def approach_shelf() -> str:
    """Drive closer to the shelf in small steps, stopping if vision reports an obstacle. Requires approval."""
    if not _mission_approved:
        return "Shelf visit is not approved. Call approve_shelf_visit first. The robot did not move."
    robot = _robot()
    origin = robot.pose()
    steps = []
    for _ in range(5):
        from_origin = pose_distance(robot.pose(), origin)
        if from_origin >= SHELF_APPROACH_MAX_M - 0.1:
            break
        step = min(SHELF_APPROACH_STEP_M, SHELF_APPROACH_MAX_M - from_origin)
        if step < 0.05:
            break
        look = ask_vision("")
        if not isinstance(look, dict) or look.get("error"):
            error = look.get("error", "No vision answer.") if isinstance(look, dict) else "No vision answer."
            return f"Stopped approach: {error}"
        if not look.get("path_clear", True):
            return f"Stopped approach: {look.get('obstacle_ahead', 'obstacle')} ahead."
        robot.straight(step)
        wait_settle(0.3)
        steps.append(step)
    traveled = sum(steps)
    return f"Shelf approach complete: {len(steps)} step(s), about {traveled:.2f} m. Pose {fmt_pose(robot)}."


@tool
def check_medicine_sticker(medicine_name: str, attempt: str = "1") -> str:
    """Check one assigned medicine by searching for its colored circular sticker. attempt is '1', '2' or '3'."""
    if not _mission_approved:
        return "Shelf visit is not approved. Call approve_shelf_visit first. The robot did not move."
    if _patient is None:
        return "Verify the patient before checking medicines."
    name = str(medicine_name).strip()
    matched = next(
        (m for m in _patient.get("medicines", []) if m["medicine_name"].strip().lower() == name.lower()),
        None,
    )
    if matched is None:
        return f"Unknown medicine '{name}'. Use one of the assigned medicine names from verify_patient."
    try:
        number = int(float(str(attempt).strip().split()[0]))
    except (ValueError, IndexError):
        return "Invalid attempt. Use the words '1', '2' or '3'."
    number = max(1, min(MAX_RETRIES, number))
    if number > 1:
        retry = input(f"Medicine {matched['medicine_name']} not confirmed. Try attempt {number}/{MAX_RETRIES}? [y/N]: ").strip().lower()
        if retry not in ("y", "yes"):
            return f"Human declined retry {number} for {matched['medicine_name']}. Move to the next medicine."
    result = check_medicine_on_shelf(_robot(), matched, attempt=number, max_attempts=MAX_RETRIES)
    _store_result(result)
    return (
        f"{result['medicine']} [{result['color']}] -> {result['status'].upper()}. "
        f"detail: {result['detail']}"
    )


@tool
def return_to_counter() -> str:
    """Return close to the counter/origin in bounded steps and stop. Requires an approved mission."""
    if not _mission_approved:
        return "No approved mission to finish. The robot did not move."
    robot = _robot()
    target = return_to_origin(robot)
    robot.stop()
    return f"Returned toward counter. Target distance {target:.2f} m. Final pose {fmt_pose(robot)}. Robot stopped."


@tool
def report_shelf_status() -> str:
    """Print and return the final patient-specific medicine availability report. Call after returning to the counter."""
    if _patient is None:
        return "No patient has been verified, so there is no report to give."
    global _mission_approved
    report_results(_patient, _results)
    lines = [
        f"Report for {_patient['first_name']} {_patient['last_name']} (DOB {_patient['dob']}):"
    ]
    for result in _results:
        lines.append(
            f" - {result['medicine']}: {result['status'].upper()} ({result['detail']})"
        )
    if not _results:
        lines.append(" - No medicines were checked.")
    _mission_approved = False
    return "\n".join(lines)


TOOLS = [
    verify_patient,
    approve_shelf_visit,
    face_shelf_and_describe,
    approach_shelf,
    check_medicine_sticker,
    return_to_counter,
    report_shelf_status,
    odom_tools.get_pose,
    odom_tools.stop_robot,
]


def build_agent():
    llm = ChatOllama(model=OLLAMA_MODEL, temperature=0, num_ctx=16384, base_url=OLLAMA_URL)
    prompts = RobotSystemPrompts(
        embodiment_and_persona=(
            "You drive a small two-wheel pharmacy rover with a forward-facing camera. "
            "It starts at the counter, knows its pose from an EKF that fuses wheel odometry "
            "with a BNO055 IMU, and sends motion commands to /pico/cmd_vel. "
            "x is meters forward of the start point, y is meters to the left, and heading "
            "is in degrees (+ = left)."
        ),
        about_your_capabilities=(
            "verify_patient() prompts for name and DOB and checks the CSV database. "
            "approve_shelf_visit() asks the visitor and supervisor for permission. "
            "face_shelf_and_describe() turns 180 degrees and photographs the shelf. "
            "approach_shelf() drives closer in bounded steps only while the camera says the path is clear. "
            "check_medicine_sticker(medicine_name, attempt) scans for the prescribed colored circular sticker "
            "and returns available or not seen. return_to_counter() drives back and stops. "
            "report_shelf_status() prints the final report. get_pose() reports position. "
            "stop_robot() stops immediately."
        ),
        critical_instructions=(
            "Call one tool at a time and wait for its result. "
            "Use verify_patient first, then approve_shelf_visit. "
            "Do not move before approval: if a tool says the robot did not move, report that and stop. "
            "After approval, call face_shelf_and_describe, then approach_shelf, then check_medicine_sticker "
            "for every assigned medicine in the order listed. "
            "If a medicine is not seen, you may call check_medicine_sticker again with the next attempt only "
            "when that tool confirms human approval; never claim availability yourself. "
            "Finish with return_to_counter and then report_shelf_status. "
            "Base every statement only on tool results; never invent what the camera sees."
        ),
    )
    return ROSA(
        ros_version=2,
        llm=llm,
        tools=TOOLS,
        prompts=prompts,
        verbose=True,
        streaming=False,
        accumulate_chat_history=False,
        max_iterations=30,
    )


def parse_args():
    parser = argparse.ArgumentParser(description="ROSA pharmacy shelf-check agent (llama3.2 planner).")
    parser.add_argument("--db", default=DB_PATH, help="Path to patient medicine CSV")
    parser.add_argument("--model", default=OLLAMA_MODEL, help="Ollama planner model")
    parser.add_argument("--ollama-url", default=OLLAMA_URL, help="Ollama base URL")
    return parser.parse_args()


def main():
    global DB_PATH, OLLAMA_MODEL, OLLAMA_URL
    args = parse_args()
    DB_PATH = args.db
    OLLAMA_MODEL = args.model
    OLLAMA_URL = args.ollama_url

    robot = _robot()
    if not _ready_error(robot):
        print("Error: no /odometry/filtered. Is the sensor fusion launch running?")
        raise SystemExit(1)
    try:
        vision_tools.get_client()
    except Exception as exc:
        print(f"Vision client error: {exc}")
        raise SystemExit(1)

    agent = build_agent()
    print(
        f"Pharmacy ROSA agent ready (planner: {OLLAMA_MODEL}, "
        f"vision: {os.environ.get('VISION_MODEL', 'gemma4')}, database: {DB_PATH}). "
        "Type 'quit' to exit."
    )
    print("Try: Check the shelf medicines for the patient at the counter.")
    try:
        while True:
            try:
                request = input("You> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if request.lower() in ("quit", "exit"):
                break
            if request:
                try:
                    print(f"ROSA> {agent.invoke(request)}")
                except KeyboardInterrupt:
                    robot.stop()
                    print("\nInterrupted. The robot was stopped.")
    finally:
        robot.stop()
        vision_tools.close_client()
        odom_tools.close_robot()


if __name__ == "__main__":
    main()
