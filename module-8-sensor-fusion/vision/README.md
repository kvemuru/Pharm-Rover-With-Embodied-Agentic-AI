# Pharmacy Rover — Vision and Mission Scripts

## Overview

The `vision/` folder contains the perception pipeline and the pharmacy mission
scripts used in the experiments. Each mission script starts at the
counter/origin, verifies a patient against a local CSV database, checks
prescribed medicines on a shelf by looking for colored circular stickers,
returns toward the counter, and reports availability.

All mission scripts reuse the Module 8 stack:
- `odom_tools.py` / `move_test.Mover` for fused-pose motion (`/odometry/filtered`, `/pico/cmd_vel`)
- `vision_tools.py` / vision node for camera questions (`/vision/ask`, `/vision/result`)

## Script variants and experiment mapping

| Script | Used in | Role |
|---|---|---|
| `medicine_status.py` | Exp4, Exp5, Exp6 | Deterministic controller used for the demo and final results. Bounded search and approach, early color confirmation, three human-gated attempts, bounded return, structured logging. |
| `medicine_status_version1.py` | Exp1, Exp2, Exp3 | Stricter first version. Requires close-range and centering/facing confirmation, scans the full 360 degrees in 30-degree steps, and has no retry loop. Fails the shelf-check task in this workspace. |
| `medicine_status_cleanup.py` | Post-demo update | Revised `medicine_status.py`. Anchors return and work-radius checks to the recorded counter pose to fix the large reported `x, y` values, and adds return-path vision checks. |
| `medicine_status_rosa_agent.py` | Future work | ROSA/llama3.2 agent that imports the deterministic helpers and wraps each mission step as a LangChain tool for planner-driven orchestration. |

## Files

| File | Purpose |
|---|---|
| `vision/medicine_status.py` | Main deterministic pharmacy shelf-check script (Exp4–Exp6) |
| `vision/medicine_status_version1.py` | Stricter first experiment version (Exp1–Exp3) |
| `vision/medicine_status_cleanup.py` | Post-demo corrected controller |
| `vision/medicine_status_rosa_agent.py` | ROSA agent extension for future work |
| `vision/patients_medicines.csv` | Patient/medicine database |
| `vision/database_simulator.py` | Regenerates the sample patient database |
| `vision/camera_node.py` | ESP32-CAM or Gazebo camera -> `/camera/image/compressed` |
| `vision/vision_node.py` | Ollama vision model -> structured `/vision/result` answers |
| `vision/vision_tools.py` | Vision client/tool interface used for camera queries |
| `vision/mission_tools.py` | Mission-level ROSA tools built on the helpers |
| `vision/vision_agent.py` | Standalone vision/odometry ROSA agent |
| `vision/results/vision_log.csv` | Appended vision answers for evaluation |
| `vision/results/images/` | Images analyzed by the vision node |
| `odometry/odom_tools.py` | Robot motion/pose helpers used for turn/drive/stop |

## Database Format

`patients_medicines.csv` columns:

```csv
patient_id,first_name,last_name,dob,medicine_name,medicine_code,sticker_color,quantity
```

- `patient_id`: patient serial number (1-5 in sample DB).
- `first_name`, `last_name`: matched case-insensitively.
- `dob`: normalized on load/lookup; accepts `MM-DD-YYYY`, `M/D/YYYY`, `M-D-YYYY`, `YYYY-MM-DD`.
- `medicine_name`: human-readable medicine name.
- `medicine_code`: unique 2-digit code kept in DB; **not used for visual search**.
- `sticker_color`: color used for visual identification.
- `quantity`: prescribed quantity (sample uses 0-2 range).

Sample DB includes 5 patients, 2 medicines each, with unique sticker colors/codes.

## Prerequisites

Run inside the ROS container with required nodes active:

1. Sensor fusion launch (publishes `/odometry/filtered`):
   - Real robot: `ros2 launch /workspace/launch/sensor_fusion.launch.py`
   - Gazebo: `ros2 launch /workspace/launch/sensor_fusion.launch.py sim:=true`
2. Vision launch/camera+vision nodes (provides `/vision/ask`, `/vision/result`).

## Run

```bash
# Final deterministic controller (Exp4-Exp6)
python3 /workspace/vision/medicine_status.py

# First experiment set (Exp1-Exp3)
python3 /workspace/vision/medicine_status_version1.py

# Post-demo corrected controller
python3 /workspace/vision/medicine_status_cleanup.py

# Optional ROSA agent (future work)
python3 /workspace/vision/medicine_status_rosa_agent.py --model llama3.2

# Optional custom database for any of the above
python3 /workspace/vision/medicine_status.py \
  --db /workspace/vision/patients_medicines.csv
```

`medicine_status.py` normalizes common date formats. `medicine_status_version1.py`
compares the date string exactly, so enter the DOB in the format stored in the
CSV (for example `3/14/1985`).

## Execution Flow

1. **Startup/checks**
   - Loads CSV DB.
   - Waits for robot readiness (`odom_tools.get_robot().ready()` requires `/odometry/filtered`).
   - Initializes vision client.

2. **Patient verification**
   - CLI prompts: first name, last name, DOB (`MM-DD-YYYY`).
   - `db.lookup_patient` logged; lookup normalizes names/DOB.
   - If not found or no medicines assigned, robot stays at counter.

3. **Approval before motion**
   - Lists assigned medicines (name, code, sticker color, qty).
   - Asks visitor: “May I visit the shelf...?”.
   - Requires motion approval via `odom_tools._approved(...)` before moving.

4. **Shelf check mission**
   - Logs origin pose.
   - Turns 180° to face shelf behind counter.
   - Takes shelf description photo (`vision.ask` with empty target).
   - Approaches shelf in bounded steps (max ~2.2 m from origin), checking path with vision before each step; stops if obstacle reported.

5. **Medicine search/confirmation**
   - For each assigned medicine, up to **3 attempts**.
   - Search target: `"{color} circular sticker for {name} medicine"`.
   - If not found, fallback: `"{color} circular sticker"`.
   - Search is limited (`max_turns=4`, 30° per turn).
   - If target color is seen in vision description, medicine is marked **AVAILABLE** immediately.
   - Otherwise brief approach (`approach_target`, max 0.8 m / 8 steps) confirms only when color is seen.
   - If not confirmed, user is prompted to retry next attempt; decline/max attempts => **NOT SEEN**.

6. **Return and report**
   - Returns close to origin with bounded/capped motion.
   - Calls `robot.stop()`.
   - Prints pharmacy shelf check report with per-medicine status and details.

## Key Functions

| Function | Responsibility |
|---|---|
| `load_database()` | Reads CSV, normalizes DOB, groups rows by patient |
| `normalize_dob()` / `find_patient()` | Robust patient matching |
| `ask_vision()` | Vision tool call wrapper with `[TOOL CALL]`/`[TOOL RESULT]`/`[VISION DESC]` logs |
| `search_for_target()` | Limited scan for a visual target |
| `target_color_seen()` | Confirms medicine by checking sticker color in vision description |
| `approach_target()` | Brief approach; early confirmation when color seen |
| `check_medicine_on_shelf()` | Per-medicine attempt logic, fallback target, status decision |
| `return_to_origin()` | Bounded return-to-origin with re-aim, movement checks, stop |
| `report_results()` | Final patient/medicine availability report |
| `safe_cleanup()` | Stops robot and closes vision/odom clients on exit |

## Decision & Tool Logging

The script emits explicit runtime traces:

- `[DECISION] reason` / `[ACTION] ...` — why the robot chose an action.
- `[TOOL CALL] name(...)` — tool/action invocation, e.g. `vision.ask`, `robot.turn`, `robot.straight`, `db.lookup_patient`, `user.approval`.
- `[TOOL RESULT] name: ...` — concise result/pose delta/movement.
- `[VISION DESC] ...` — vision model description.

This makes it easier to audit movement and medicine-confirmation behavior.

## Safety / Limits

- **Motion approval required** before shelf mission.
- **Bounded search**: 4 scan steps/attempt.
- **Bounded approach**: max 0.8 m, 8 steps.
- **Attempt limit**: 3 attempts per medicine, user can decline retries.
- **Return safety**: return distance capped (3.0 m), chunked motion, re-aim, stop on low movement, final `robot.stop()`.
- **Cleanup**: `safe_cleanup()` in `finally`.

## Version 1, cleanup, and ROSA notes

- **`medicine_status_version1.py`** scans the full 360 degrees
  (`MAX_SEARCH_TURNS`), centers with `center_on_target`, approaches before
  confirmation, can report `possibly available`, returns to the global origin
  `(0, 0)`, and has no retry loop. Requiring both close-range and
  centering/facing confirmation causes the shelf check to fail in the
  3 m x 3 m workspace; the 30-degree scan and 0.30 m approach steps make a
  usable confirmation viewpoint difficult.
- **`medicine_status_cleanup.py`** captures the counter pose as `origin` and
  passes it to `return_to_origin` and the work-radius checks, addressing the
  large reported `x, y` values. It enforces `MAX_WORK_RADIUS_M = 3.5`, marks
  unvisited medicines `not checked`, checks the return path with vision, and
  treats vision errors as stop conditions.
- **`medicine_status_rosa_agent.py`** imports the `medicine_status.py` helpers
  and constants, wraps each mission step as a LangChain `@tool`, and runs a
  llama3.2 ReAct loop. The tools retain the approval gates, bounded motion, and
  retry rules; `verbose=True` prints the planner/tool trace.

## Known Limitations

- Vision model has no OCR; medicine confirmation is based on **sticker color seen in description/visibility**, not 2-digit code reading.
- `possibly available`/confidence is heuristic; lighting, occlusion, similar colors, and model hallucinations can affect results.
- Distance reporting is not metric from vision; motion uses odom feedback.
- Script assumes shelf is behind robot at origin (~180° turn) and within configured approach range.
- No dedicated collision or range sensor is used in the control loop; obstacle checks are vision-based (`path_clear` / `obstacle_ahead`).
- `medicine_status.py` returns to the global odometry origin `(0, 0)`; `medicine_status_cleanup.py` returns to the recorded counter pose.

## Example

```text
=== Pharmacy Counter ===
First name: John
Last name: Smith
Date of birth (MM-DD-YYYY): 03-14-1985
Patient verified...
May I visit the shelf... [y/N]: y
[APPROVAL NEEDED] ... Allow? [y/N] y
[DECISION] ...
[TOOL CALL] vision.ask(...)
...
PHARMACY SHELF CHECK REPORT
Confirmed available: Aspirin
Not seen: Ibuprofen
```
