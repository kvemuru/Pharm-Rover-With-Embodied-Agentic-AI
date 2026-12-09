# Pharm Rover

**Embodied Agentic AI for Pharmacy Prescription Pickup Verification in a Simulated Environment**

Pharm Rover is a front-desk pharmacy service robot. A walk-in customer provides a
name and date of birth; the rover verifies the record against a local CSV
database, turns to face the shelf behind the counter, approaches in bounded
steps, confirms each prescribed medicine from a color-coded sticker, returns to
the counter, and reports item-level pickup readiness. It does not dispense
medication or provide medical advice.

> **Status.** The Module 8 sensor-fusion and vision stack is implemented and was
> evaluated experimentally in a simulated pharmacy (Exp1–Exp6). The
> **deterministic ROS 2 controller** is the implementation used for the demo and
> reported results. A **ROSA agent extension** that reuses the same mission tools
> is included as future work. Collision-aware safety and robust return-to-origin
> behavior remain open issues.

---

## Overview

Determining whether a prescription is ready for pickup usually requires a
pharmacist or technician to leave the counter. Pharm Rover automates that
verification while keeping the customer interaction at the front desk.

The implemented workflow is:

1. Verify the customer's first name, last name, and date of birth against
   `vision/patients_medicines.csv`.
2. List the assigned medicines and request visitor and supervisor approval.
3. Turn 180 degrees to face the shelf and take a describing photo.
4. Approach the shelf in bounded steps, checking the path with vision.
5. For each medicine, search for its colored circular sticker, confirm the
   color, and mark the item available or not seen.
6. Return toward the recorded counter pose in bounded chunks.
7. Print a patient-specific pickup-readiness report.

An optional ROSA/LLM planner can orchestrate the same steps through the same
tools; see [ROSA agent extension](#rosa-agent-extension).

---

## Repository layout

```text
Pharm-Rover-With-Embodied-Agentic-AI/
├── README.md
└── module-8-sensor-fusion/          # Module 8 implementation
    ├── docker/                      # ROS 2 Humble + Gazebo Fortress + ROSA image
    ├── docker-compose.yml           # Gazebo desktop + micro-ROS agent
    ├── config/ekf.yaml              # robot_localization EKF configuration
    ├── launch/
    │   ├── sensor_fusion.launch.py  # wheel odometry + IMU -> /odometry/filtered
    │   ├── vision.launch.py         # camera node + vision node
    │   └── depth.launch.py          # optional depth-estimation lab
    ├── odometry/                    # odometry node, Mover, odom tools, results
    ├── vision/                      # camera/vision nodes, mission scripts, CSV, logs
    ├── sim/                         # Gazebo worlds, URDF, sim Pico bridge, launches
    └── firmware/
        ├── pico_fusion/             # Pico 2W micro-ROS firmware (motors, encoders, IMU)
        └── esp32cam_camera/         # ESP32-CAM JPEG photo server
```

---

## Module 8 stack

Module 8 combines wheel odometry, a BNO055 IMU, and a camera with ROS 2 and
`robot_localization`, then layers the pharmacy mission on top.

| Folder | Responsibility |
|---|---|
| `launch/sensor_fusion.launch.py` | Starts the wheel-odometry node, IMU mount transform, and EKF; publishes `/odometry/filtered`. |
| `launch/vision.launch.py` | Starts `camera_node.py` (ESP32-CAM or Gazebo camera) and `vision_node.py` (Ollama vision model). |
| `odometry/` | `odometry_node.py`, `move_test.Mover`, `odom_tools.py`, `transforms.py`, and odometry experiment logs. |
| `vision/` | Camera and vision nodes, structured vision client, pharmacy mission scripts, patient CSV, and result logs. |
| `sim/` | `odometry_test.sdf`, `vision_arena.sdf`, `course_robot.urdf.xacro`, `sim_pico_bridge.py`, and simulation launches. |
| `config/ekf.yaml` | EKF frames, inputs, and process/measurement noise. |
| `firmware/` | Pico 2W micro-ROS firmware and ESP32-CAM firmware. |
| `docker/` | Container image with ROS 2 Humble, Gazebo Fortress, ROSA, and the EKF. |

### ROS 2 data flow

| Topic | Type | Flow | Purpose |
|---|---|---|---|
| `/camera/image/compressed` | `sensor_msgs/CompressedImage` | camera node -> vision node | Live JPEG frames. |
| `/vision/ask` | `std_msgs/String` | mission client -> vision node | JSON `{id, target}` question (`target: ""` describes the scene). |
| `/vision/result` | `std_msgs/String` | vision node -> mission client | JSON answer with `description`, `target_visible`, `position`, `size`, `obstacle_ahead`, `path_clear`, `error`. |
| `/pico/wheel_ticks` | encoder ticks | Pico / sim bridge -> odometry node | Raw wheel motion. |
| `/pico/imu/data` | `sensor_msgs/Imu` | Pico / sim bridge -> EKF | BNO055 orientation and angular velocity. |
| `/wheel/odom` | `nav_msgs/Odometry` | odometry node -> EKF | Wheel-derived odometry. |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF -> mission tools | Fused pose used by all motion commands. |
| `/pico/cmd_vel` | `geometry_msgs/Twist` | mission tools -> Pico / sim bridge | Velocity commands. |
| `/sim/ground_truth` | `tf2_msgs/TFMessage` | Gazebo -> tools | True simulated pose, for evaluation only. |

All motion is closed-loop on `/odometry/filtered`: a command returns when the
fused estimate reports the requested displacement or angle.

---

## Vision package tools

The `vision/` folder contains the perception pipeline and the mission scripts
used in the experiments. All mission scripts accept `--db` and call the same
`odom_tools` and `vision_tools` helpers.

### Script variants and experiment mapping

| Script | Used in | Role |
|---|---|---|
| `medicine_status.py` | **Exp4, Exp5, Exp6** | Deterministic controller for the demo and final results. Bounded search and approach, early color confirmation, up to three human-gated attempts, bounded return, structured logging. |
| `medicine_status_version1.py` | **Exp1, Exp2, Exp3** | Earlier, stricter controller. Requires close-range confirmation and centering/facing confirmation; full 360-degree scan in 30-degree steps; no retry loop. The shelf-check task fails in this configuration. |
| `medicine_status_cleanup.py` | Post-demo update | Revised `medicine_status.py` that fixes the large `x, y` coordinate values seen in the experiments by anchoring return and work-radius checks to the recorded counter pose instead of the global odometry origin. Adds return-path vision checks and clearer failure handling. |
| `medicine_status_rosa_agent.py` | Future work | ROSA/llama3.2 agent extension. Imports the deterministic helpers and wraps each mission step as a LangChain tool, so the planner can run a ReAct loop over the same tools. |

### `medicine_status.py` (Exp4–Exp6)

The primary deterministic implementation.

- Loads and validates the patient CSV; normalizes dates such as `MM-DD-YYYY`,
  `M/D/YYYY`, `M-D-YYYY`, and `YYYY-MM-DD`.
- Requires visitor approval and supervisor approval before motion.
- Turns 180 degrees, takes a shelf description, and approaches at most 2.2 m
  from the counter in 0.30 m steps (five iterations).
- Searches up to four 30-degree steps per medicine, with a color-only fallback.
- Marks a medicine available when the target color appears in the structured
  vision description; otherwise performs a brief approach (0.8 m cap, eight
  steps) and confirms the color again.
- Allows up to three attempts per medicine, with human approval before a retry.
- Returns in bounded 0.40 m chunks (3.0 m cap, re-aim above 15 degrees, stop at
  0.15 m or on stall) and prints a per-medicine report.
- Emits `[DECISION]`, `[ACTION]`, `[TOOL CALL]`, `[TOOL RESULT]`, and
  `[VISION DESC]` traces for auditing and for the experiment metrics.

### `medicine_status_version1.py` (Exp1–Exp3)

The stricter first experiment set.

- Scans the full 360 degrees in 30-degree steps (`MAX_SEARCH_TURNS`).
- Requires centering on the target and approaching before confirmation, rather
  than confirming as soon as the color is seen.
- Uses 0.30 m approach steps and can report `possibly available` when the
  candidate is visible but the color is not confirmed in the description.
- Returns to the global origin `(0, 0)` rather than the recorded counter pose.
- With both close-range and centering/facing confirmation required, the rover
  fails the shelf-check task; the coarse scan and approach steps make a usable
  confirmation viewpoint difficult in the 3 m x 3 m workspace.

### `medicine_status_cleanup.py` (post-demo)

A cleaned-up version of `medicine_status.py` created after the demo.

- Captures the counter pose as `origin` and passes it to return and work-radius
  checks, addressing the large reported `x, y` values.
- Enforces a 3.5 m work radius from the counter; remaining medicines are marked
  `not checked` instead of driving farther.
- Checks the return path with vision and stops on an obstacle or a failed check.
- Rejects unusable vision answers during the shelf approach instead of
  continuing forward.
- Keeps the bounded search, approach, retry, and cleanup behavior, with clearer
  logging.

### `medicine_status_rosa_agent.py` (future work)

The ROSA extension keeps the deterministic tools and changes only the
orchestration.

- Imports `ask_vision`, `check_medicine_on_shelf`, `find_patient`,
  `load_database`, `return_to_origin`, `report_results`, and the shared constants
  from `medicine_status.py`.
- Wraps mission steps as ROSA tools: `verify_patient`, `approve_shelf_visit`,
  `face_shelf_and_describe`, `approach_shelf`, `check_medicine_sticker`,
  `return_to_counter`, and `report_shelf_status`, plus `get_pose` and
  `stop_robot`.
- Uses a `ChatOllama` llama3.2 planner (temperature 0, `max_iterations=30`) and
  `RobotSystemPrompts` to run a ReAct (reason–act–observe) loop.
- Keeps safety inside the tools: approval gates, bounded motion, vision-error
  handling, and human-gated retries.
- Planner-level traces come from `verbose=True`, and controller-level traces come
  from the shared `log_*` helpers.

### Supporting vision files

| File | Purpose |
|---|---|
| `camera_node.py` | Publishes JPEG frames on `/camera/image/compressed` from the ESP32-CAM (`source:=http`) or Gazebo (`source:=sim`). |
| `vision_node.py` | Sends each photo to Ollama with a JSON schema and publishes structured answers on `/vision/result`; saves analyzed photos under `results/images/`. |
| `vision_tools.py` | ROSA/LangChain vision client (`look`, `describe_scene`) and CSV logging to `results/vision_log.csv`. |
| `mission_tools.py` | Mission-level ROSA tools built on the vision and odometry helpers. |
| `vision_agent.py` | Standalone vision/odometry ROSA agent for exploration. |
| `ask_camera.py` | Minimal command-line camera query helper. |
| `database_simulator.py` | Regenerates `patients_medicines.csv` with five sample patients. |
| `patients_medicines.csv` | Demo patient/medicine database. |
| `pharmacy_shelf_check_workflow.svg` | Deterministic workflow diagram. |
| `medicine_status_rosa_workflow.svg` | ROSA-agent workflow diagram. |
| `results/vision_log.csv` | Appended vision answers for evaluation. |
| `results/images/` | Saved images analyzed by the vision node. |

### Database format

```csv
patient_id,first_name,last_name,dob,medicine_name,medicine_code,sticker_color,quantity
```

- `patient_id`: patient serial number (`1`–`5` in the sample database).
- `first_name`, `last_name`: matched case-insensitively.
- `dob`: medicine_status.py normalizes common formats; version1 expects the
  stored format (for example `3/14/1985`).
- `medicine_name`: human-readable name.
- `medicine_code`: two-digit code retained in the record; not used for visual
  search.
- `sticker_color`: color used for visual confirmation.
- `quantity`: prescribed quantity.

Sample patients include John Smith (`3/14/1985`), Mary Jones (`7/22/1990`),
David Lee (`11/5/1978`), Sarah Brown (`1/30/1995`), and James Wilson
(`9/18/1982`).

### Safety and bounds

| Rule | Value | Location |
|---|---|---|
| Motion approval | Required before any movement | `odom_tools._approved`, mission scripts |
| Shelf approach cap / step / iterations | 2.2 m / 0.30 m / 5 | `medicine_status.py` |
| Search step / maximum scan steps | 30 degrees / 4 | `medicine_status.py` |
| Centering step | 15 degrees | `medicine_status.py` |
| Medicine approach cap / steps | 0.8 m / 8 | `medicine_status.py` |
| Attempts per medicine | 3, human-gated | `medicine_status.py` |
| Return cap / chunk / re-aim / stop | 3.0 m / 0.40 m / 15 degrees / 0.15 m | `medicine_status.py` |
| Work radius | 3.5 m | `medicine_status_cleanup.py` |
| Vision answer timeout | 120 s | `vision_tools.py` |
| Fresh-photo wait | 5 s | `vision_node.py` |

The current build has no dedicated collision or range sensor in the control
loop. Obstacle checks are vision-based (`path_clear` / `obstacle_ahead`), so
collision-aware stopping remains a limitation.

---

## ROSA agent extension

ROSA is used as an optional orchestration layer, not as a replacement for the
deterministic logic. `medicine_status_rosa_agent.py` imports the same helpers and
constants as `medicine_status.py` and exposes them as LangChain tools. A llama3.2
planner receives the tool schemas plus `RobotSystemPrompts` that define the
allowed order and safety rules, then selects and sequences tools in a ReAct
loop. Because the tools still perform approval checks, bounded motion, vision
validation, and retry gating, switching from deterministic to agentic execution
changes who sequences the steps, not what each step does or what limits are
enforced.

---

## Hardware

| Component | Role |
|---|---|
| Differential-drive chassis | Movement and turning |
| Raspberry Pi Pico 2W | micro-ROS bridge over Wi-Fi UDP to port 8888 |
| TB6612 motor driver | Motor drive |
| Quadrature wheel encoders | Wheel odometry |
| BNO055 IMU | Heading and angular-rate feedback |
| ESP32-CAM | JPEG capture over Wi-Fi |
| Host computer | Docker, Gazebo, Ollama, and the ROS 2 container |

The ESP32-CAM firmware also exposes an optional flash parameter
(`?flash=1`) for dim rooms. Obstacle detection in the pharmacy workflow is
performed by the vision model rather than a dedicated range sensor.

---

## Software stack

- **ROS 2 Humble** in Docker, with DDS and `ROS_DOMAIN_ID=0`.
- **Gazebo Fortress** and `ros2_control` / `diff_drive_controller` for simulation.
- **robot_localization** EKF fusing wheel odometry and the BNO055 IMU.
- **micro-ROS agent** for the Pico 2W.
- **Ollama** with `gemma4` for structured vision answers and `llama3.2` for the
  optional ROSA planner.
- **ROSA (`jpl-rosa`)**, LangChain, and Python 3.10 for the agent layer.
- **Pillow** for JPEG handling and **matplotlib** for experiment plots.

---

## Getting started

### Prerequisites

- Git
- Docker Desktop or Docker Engine with Compose
- Ollama installed on the host
- A web browser for the container desktop

### 1. Clone the repository

```bash
git clone https://github.com/kvemuru/Pharm-Rover-With-Embodied-Agentic-AI.git
cd Pharm-Rover-With-Embodied-Agentic-AI/module-8-sensor-fusion
```

### 2. Start Ollama and pull the models

```bash
ollama serve
ollama pull gemma4
ollama pull llama3.2
```

The container reaches Ollama at `http://host.docker.internal:11434`. The compose
file already maps `host.docker.internal` to the host gateway.

### 3. Build and start the container

```bash
docker compose up -d --build
```

This starts the ROS 2/Gazebo container (`m8-gazebo`) and the micro-ROS agent.
The project folder is mounted at `/workspace` inside the container.

### 4. Open the container desktop

Open `http://localhost:6080/vnc.html` in a browser. Gazebo opens in this virtual
desktop.

### 5. Run the Gazebo pharmacy demo

Open a shell in the container:

```bash
docker compose exec gazebo bash
```

Then use separate terminals (or separate `docker compose exec` shells):

```bash
# Terminal 1: Gazebo vision arena, robot, bridges, and simulated Pico
ros2 launch /workspace/sim/launch/sim_vision.launch.py

# Terminal 2: wheel odometry + IMU -> EKF
ros2 launch /workspace/launch/sensor_fusion.launch.py sim:=true

# Terminal 3: camera + vision node
ros2 launch /workspace/launch/vision.launch.py sim:=true

# Terminal 4 (optional): confirm the EKF is publishing
ros2 topic hz /odometry/filtered
```

For odometry-only experiments, use
`ros2 launch /workspace/sim/launch/sim_odometry.launch.py` instead of the vision
arena launch.

### 6. Run a mission script

```bash
# Final deterministic controller (Exp4-Exp6)
python3 /workspace/vision/medicine_status.py

# First experiment set (Exp1-Exp3)
python3 /workspace/vision/medicine_status_version1.py

# Post-demo corrected controller
python3 /workspace/vision/medicine_status_cleanup.py
```

All three accept a custom database:

```bash
python3 /workspace/vision/medicine_status.py \
  --db /workspace/vision/patients_medicines.csv
```

At the prompts, enter a sample patient, for example `John`, `Smith`, and the
stored date of birth. Approve the shelf visit when asked.

### 7. Run the ROSA agent (optional)

```bash
python3 /workspace/vision/medicine_status_rosa_agent.py --model llama3.2
```

The vision model remains `gemma4` unless `VISION_MODEL` is set. The agent prints
its ReAct/tool trace because `verbose=True`.

### Real-robot setup

1. Copy the example Wi-Fi configuration to the ignored local file and set your
   network and host IP:

   ```bash
   cp firmware/pico_fusion/wifi_config_example.h firmware/pico_fusion/wifi_config.h
   cp firmware/esp32cam_camera/wifi_config_example.h firmware/esp32cam_camera/wifi_config.h
   ```

   Set `WIFI_SSID`, `WIFI_PASSWORD`, `ROS_AGENT_IP` (the host running Docker), and
   `ROS_AGENT_PORT` (`8888`). Never commit `wifi_config.h` or real credentials.

2. Flash the Pico and ESP32-CAM firmware (PlatformIO for the ESP32-CAM; the Pico
   build files are under `firmware/pico_fusion`).

3. Keep the compose stack running so the micro-ROS agent is available, then
   launch the real-robot nodes:

   ```bash
   ros2 launch /workspace/launch/sensor_fusion.launch.py
   ros2 launch /workspace/launch/vision.launch.py \
     camera_url:=http://CAMERA_IP/capture
   python3 /workspace/vision/medicine_status.py
   ```

   The ESP32-CAM URL is printed on its serial monitor. Add `?flash=1` in dim
   rooms.

### Regenerate the sample database

```bash
python3 /workspace/vision/database_simulator.py
```

This overwrites `vision/patients_medicines.csv`. Edit the `ROWS` list in
`database_simulator.py` to change patients or medicines.

---

## Outputs and logs

- `vision/results/vision_log.csv`: every structured vision answer, including
  target, visibility, position, size, path status, model, image, and error.
- `vision/results/images/`: images analyzed by the vision node.
- `odometry/results/`: odometry experiment CSVs and plots.
- Mission scripts print `[DECISION]`, `[TOOL CALL]`, `[TOOL RESULT]`, and
  `[VISION DESC]` traces; the ROSA agent additionally prints planner steps.

---

## Troubleshooting

| Symptom | Check |
|---|---|
| `No /odometry/filtered` | Start `sensor_fusion.launch.py` (with `sim:=true` in Gazebo) and confirm the Pico/sim bridge is publishing. |
| `No vision node` | Start `vision.launch.py`; confirm `/camera/image/compressed` and `/vision/ask` exist. |
| Ollama connection error | Confirm `ollama serve` is running on the host and `host.docker.internal:11434` is reachable from the container. |
| Gazebo window missing | Open `http://localhost:6080/vnc.html`; check that the `gazebo` service is running. |
| Camera photos failing | Check the ESP32-CAM URL from its serial output, or use `sim:=true` in Gazebo. |
| ROS nodes cannot see each other | Use the same container and `ROS_DOMAIN_ID=0`; avoid mixing host and container ROS graphs. |
| ROSA import or model error | Confirm `jpl-rosa`, `langchain-ollama`, `gemma4`, and `llama3.2` are installed/pulled. |

---

## Experiment notes

- **Exp1–Exp3** used `medicine_status_version1.py`. Requiring both close-range
  confirmation and centering/facing confirmation caused the shelf-check task to
  fail; the 30-degree scan and 0.30 m approach steps made a usable confirmation
  viewpoint difficult in the narrow simulated pharmacy.
- **Exp4–Exp6** used `medicine_status.py`. The controller progressed to
  consistent first-attempt completion while reducing tool usage, supporting
  hypotheses H1–H4.
- **Post-demo cleanup** addressed the large reported `x, y` coordinates by
  returning to the recorded counter pose, bounding the work radius, and checking
  the return path.
- **Future work** uses the ROSA agent to test planner-driven orchestration over
  the same deterministic tools.

---

## Safety and privacy

- **Identity first:** do not reveal prescription details until name and date of
  birth are confirmed.
- **Minimum data:** collect only what is needed to locate the record.
- **No medical advice:** report status only and direct clinical questions to
  pharmacy staff.
- **Human approval:** visitor and supervisor approval are required before motion
  and before retrying an unconfirmed medicine.
- **Bounded motion:** approach, search, return, and work-radius limits are
  enforced in code.
- **Vision-based checks:** the current build has no collision sensor in the
  control loop; do not operate near people without supervision.
- **Protected data:** do not commit real patient records, Wi-Fi credentials, or
  `wifi_config.h`.

---

## Acknowledgements

Developed for **EN.665.715 — Embodied Agentic AI for Robotic Control**, Johns
Hopkins University. Generative AI is used in the form of OpenCode 1.18.35 to review concepts, definitions, plan algorithm code development, and generate diagrams. 

Built with [ROS 2](https://docs.ros.org/en/humble/),
[ROSA](https://github.com/jpl-robotics/rosa), and
[Ollama](https://ollama.com).

## License

License **TBD**.
