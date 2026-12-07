# Setup for Claude: drive the Thor's ReBeL arm from this Windows PC

You are Claude Code on the Windows PC that has the 3D Systems Touch plugged in. This file tells you what to build so
that `haptic_rebel_teleop` controls the **right** igus ReBeL arm through the robot PC (a Jetson Thor), and what the Thor
side expects. Read it all before you change code.

## 0. The job in one paragraph

Today `run_teleop.py --backend real` talks to the robot controller directly over CRI (TCP 3920). That path is **not**
used any more. The Thor now runs the igus ROS 2 driver, a safety bridge ("mocap follower") and the dataset recorder.
Your program must become a **topic publisher**: add a `ros` backend that sends the IK joint targets to the Thor as a
ROS topic and reads the measured joints back. You talk to the Thor through **rosbridge** (a WebSocket server on the
Thor) with the Python package `roslibpy`, so this PC does **not** need ROS 2 installed.

Hard rules:
- **Never run `--backend real` (direct CRI to 192.168.3.12) while the Thor's driver is running.** Both would connect to
  the same controller and fight over the arm. This PC is not on the robot network anyway; leave it that way.
- **Any message you publish on `/dual_arm/isaac_joint_commands` can move the real arm** when the follower is enabled.
  Test scripts and checks must only subscribe. Publish only from `run_teleop.py --backend ros --enable-motion`, started
  by the user.
- **Never start robot motion yourself to check your work.** The user runs motion tests with someone at the e-stop.
- **Do not change anything on the Thor.** If you think something there must change, write it down for the user.
- Keep `--backend sim` and `--backend real` working as they are.

## 1. The system

```
Windows PC (this one)                         Thor (hostname hucenrotia-thor)
haptic_rebel_teleop                           rosbridge_server  (ROS_DOMAIN_ID 13, ws port 9090)
  Touch -> IK -> joint targets ---websocket--> /dual_arm/isaac_joint_commands --> mocap_follower --> igus driver --> right arm
  force feedback <-------------------------- /joint_states (measured arm)   <---------+   (domain 42,      (192.168.3.12)
  status line    <-------------------------- /mocap_follower/status         <---------+    localhost only)
                                                                                       +--> /quest_teleop/action --> recorder
```

- The **mocap follower** (`real_robot/mocap_follower.py` in https://github.com/KarelGans/robot_remote) was written for
  the OptiTrack mocap teleop, which publishes exactly the message you will publish. It applies all speed and
  acceleration limits, decides when the arm may follow, and gives the recorder its action data. Treat its source as
  the authority if this file and the code disagree.
- The igus driver and recorder topics (`/right/...`) are on a localhost-only ROS domain on the Thor. **You cannot reach
  them and must not try.** Everything you need goes through rosbridge.
- Why domain 13: the mocap teleop uses domain 12 for the same topic on this rig. Two teleops on one domain would fight.
  You never see the domain number; rosbridge handles it.

## 2. Network

| What | Value |
|---|---|
| Thor address | `192.168.50.152` (Thor's Wi-Fi; DHCP, so it can change. The user can check on the Thor with `ip -4 -br addr show wlP1p1s0`) |
| rosbridge | `ws://192.168.50.152:9090` |
| This PC | must be on the same Wi-Fi (192.168.50.x) |
| Thor firewall | off (ufw inactive, checked 2026-12-07) |

Check from PowerShell: `Test-NetConnection 192.168.50.152 -Port 9090` → `TcpTestSucceeded : True` (only while the user
has rosbridge running on the Thor).

## 3. Interface contract

| Direction | Topic | Type | Content | Rate |
|---|---|---|---|---|
| **you publish** | `/dual_arm/isaac_joint_commands` | `sensor_msgs/msg/JointState` | `name` = `arm_right_joint1` … `arm_right_joint6`, `position` = 6 joint targets in **radians** | every teleop tick **while the clutch is held**; nothing otherwise |
| you subscribe | `/joint_states` | `sensor_msgs/msg/JointState` | measured joints `arm_right_joint1..6` [rad]. It also contains `arm_left_joint1..6` = an assumed pose of the unused left arm: **ignore those** | ~100 Hz (subscribe with `throttle_rate` 10 ms, `queue_length` 1) |
| you subscribe | `/mocap_follower/status` | `std_msgs/msg/String` | e.g. `right follow: following \| enabled=True dry_run=False mocap_age=0.01s` | 1 Hz |

Details:
- **Joint convention:** same zero and sign as `igus_rebel2.urdf`, i.e. the `q_urdf` your kinematics already uses
  (`arm_right_jointN` = URDF `jointN`). The driver converts the controller's degrees to radians with no offset and no
  sign flip. `cri.joint_sign` / `cri.joint_offset_deg` in `config.toml` are for the CRI path only; do not apply them in
  the ros backend.
- **Command message:** only those 6 names; extra names are ignored, `velocity`/`effort` can be empty, and the header is
  ignored (the follower uses its own receive time, so do not rely on clock sync). All values must be finite.
- **Gripper:** none. Optionally `arm_right_xeg32_left_carriage_joint` (open 0.00483688 m, closed -0.0116631 m) is
  recorded as gripper 0..1 in the dataset. Do not add it unless the user asks.
- **Status states:** `disabled`, `waiting` (no joint states from the driver yet), `follow`, `glide` (stopping), `hold`,
  `home`.
- Publish and subscribe on **nothing else**.

## 4. What the follower does with your messages (defaults)

- It starts **disabled**. The operator types `e` + Enter in the follower terminal on the Thor (`d` disables, `h` homes,
  `q` quits).
- It runs at 30 Hz and always uses only your newest message.
- It follows only if:
  - it is enabled;
  - your newest message is less than **0.25 s** old;
  - when it is not already following, your target is within **3°** of the measured arm on every joint. **It never
    drives the arm to a far target.**
- **Jump guard:** if one message jumps more than **12°** on any joint from the previous one (sent less than 0.25 s
  earlier), it holds until your target is back within 3° of the arm.
- **Limits:** 15°/s joint speed (0.26 rad/s), 0.52 rad/s² acceleration, 0.3 rad/s² braking near the target, and the
  command is never more than 10° ahead of the measured arm.
- **Joint limits:** your target is clipped to the joint limits minus 3°: J1 ±175, J2 −76…136, J3 −76…136, J4 ±175,
  J5 ±91, J6 ±175 (deg).
- **When your stream stops** (more than 0.25 s without a message), it glides to a stop (0.4 rad/s², at most 3 s), then
  sends nothing and the driver holds the arm. This stop was tuned on the real arm.
- **Stall guard:** if the arm does not move for 1 s while it is at least 3° behind (motors off, e-stop, blocked), it
  holds and **disables itself**. The operator must check the arm and type `e` again.
- **After every saved or discarded episode** in the recorder (and on `h`), it drives the arm home (0, 0, 60, 0, 50, 0)°
  at 10°/s and ignores your targets meanwhile. After that it waits for your target to be within 3° again.
  - It also calls `/rebel_teleop/home`, a service of the mocap teleop that does not exist here. The warning it logs is
    harmless.
- **It does no collision checking** (table, stand, other arm).
- **What gets recorded:** the follower's command (not your raw target) as the action, and the measured joints as the
  state.

## 5. What to build

Add a backend class (for example `RosRobot`) in `rebel_teleop/robot_backends.py` with the same interface as
`SimRobot` / `CriRobot`: `start()`, `get_joints()`, `command(q)`, `hold()`, `show_target()`, `close()`, and the
attributes `name = "ros"`, `dry_run`, `last_jog` (may stay zeros).

Required behaviour:

1. **`get_joints()`** returns the newest measured `arm_right_joint1..6` as a numpy array [rad]. It returns `None` if:
   - no message has arrived yet;
   - the newest is older than `state_timeout_s` (0.5 s), measured with your own receive time;
   - the WebSocket is disconnected.

   `TeleopController` already disengages on `None`.
2. **`command(q)`** publishes one `JointState` (section 3) per call, unless `dry_run`.
3. **`hold()` publishes nothing.** Releasing the clutch stops the stream, and the follower then glides to a stop and
   holds. Do not "help" by sending the measured joints as targets; that drags the arm back while it is stopping.
4. **Start each clutch press from the measured joints**, as the CRI backend does, so the first target is within 3° and
   the follower picks it up. In `rebel_teleop/teleop.py`, change both `self.robot.name == "real"` checks to also
   accept `"ros"`. Keep the existing 15° tracking-error stop.
5. **Follower-status guard:** subscribe to `/mocap_follower/status` and show its text in the console status line.
   - While engaged, disengage with `latched_stop` (the operator must release and press again) and show the reason
     (e.g. "follower disabled - type e on the Thor") when either:
     - 2 s after the clutch press (the status comes at 1 Hz) the follower's state is not `follow`;
     - the status is older than 3 s.
   - Without this, after a Wi-Fi hiccup the follower waits for a target within 3° while your target keeps moving
     away: the arm stays still and the stylus gives no clue.
6. **Dry run:** `--backend ros` without `--enable-motion` connects, subscribes and computes everything, but never
   advertises or publishes the command topic. Set `dry_run = True` and print a banner, like the CRI backend does.
7. **Connect at start** with a 5 s timeout:
   - If it fails, show a clear error naming the host and port: "is rosbridge running on the Thor?".
   - Then wait up to 3 s for the first `/joint_states`; if none arrives: "is the follower running? it relays the
     joint states".
   - On a disconnect during the run, `get_joints()` returns `None`. roslibpy reconnects by itself, which is fine
     because re-engaging needs a new clutch press anyway.
8. **`close()`** unadvertises and unsubscribes, then closes the connection and terminates roslibpy once at exit (its
   event loop cannot be restarted in the same process).
9. **Joint limits in ros mode:** use the follower's limits from section 4. They are 1° tighter than
   `robot.joint_limits_deg`. The stylus then feels the limit where the arm really stops.
10. `run_teleop.py`: add `ros` to `--backend` and a `--host` override. Add a `[ros]` section to `config.toml`:

```toml
[ros]
# Thor running rosbridge + robot_remote's mocap follower (see setup_for_claude.md)
host = "192.168.50.152"        # Thor Wi-Fi (DHCP: may change)
port = 9090                    # rosbridge websocket
side = "right"                 # the arm the Thor's follower drives
command_topic = "/dual_arm/isaac_joint_commands"
state_topic = "/joint_states"
status_topic = "/mocap_follower/status"
state_timeout_s = 0.5
state_throttle_ms = 10
```

Also add:
- `tools/test_ros_link.py`, **read-only**: it connects, then for N seconds prints the `/joint_states` rate, its age,
  the right arm joints in degrees, and the status lines. It publishes nothing.
- Unit tests that need no Thor: a fake roslibpy `Ros`/`Topic`, plus `MockHaptic`. They must check:
  - the message names and values;
  - dry run publishes nothing, and `hold()` publishes nothing;
  - stale or disconnected → `None`;
  - each clutch press starts from the measured joints;
  - the status guard disengages.
- A short section in `README.md` for the new backend.

Dependency: `pip install roslibpy`. If that fails while building `autobahn`, set `AUTOBAHN_USE_NVX=0` and retry
(PowerShell: `$env:AUTOBAHN_USE_NVX="0"`; cmd: `set AUTOBAHN_USE_NVX=0`). If it still fails, talk to rosbridge with
`websocket-client` and the raw JSON in Appendix B.

## 6. Test order (stop at the first failure)

1. Unit tests, plus `python run_teleop.py --backend sim --gui` still works.
2. The user starts the Thor side (Appendix A). The follower can stay disabled. Run
   `python tools/test_ros_link.py`: `/joint_states` should arrive at 50 Hz or more and be less than 100 ms old, with
   plausible joints.
3. `python run_teleop.py --backend ros` (dry run). The log line updates with the measured joints, IK runs while the
   clutch is held, and nothing is published.
4. With the user: they start the follower with `--dry-run` and type `e`; you run
   `python run_teleop.py --backend ros --enable-motion --scale 0.5`.
   - Hold the clutch: the follower status turns to `follow`.
   - The arm does not move in this mode, so after a few degrees your tracking-error stop triggers. That is expected.
   - Release: the status goes to `glide` / `hold`.
5. Real motion is run by the user only: someone at the e-stop, the follower without `--dry-run`, a small scale, slow.

## 7. Ask the user before the first real motion

- **Table height.** The floor limit is off: `teleop.workspace_min` z = −0.50 m (changed 2026-11-19 at the operator's
  request), and the follower has no collision checking. On 2026-10-25 the tool was pushed into the table on this rig
  and J5 cut out on overcurrent. Get the table height in the right arm's `base_link` frame and propose a z minimum. Do
  not change it silently.
- **Where the operator stands** relative to the right arm on the Thor rig → `teleop.device_to_robot`.
- **Which tool is on the right arm** → `robot.tcp_offset_xyz` (it affects the workspace limits and the orientation
  mapping).

## Appendix A: Thor side (the user runs this; reference only)

```bash
nmcli con up robot-eno1                               # robot network (often off after a reboot)
sudo apt install ros-jazzy-rosbridge-suite            # once

# T1 driver: wait for success=True (motors enabled, the arm holds its pose)
cd ~/Karel/robot_remote && source /opt/ros/jazzy/setup.bash && source igus_ws/install/setup.bash
ros2 launch real_robot/dual_arm_driver.launch.py arms:=right

# T2 rosbridge, on the follower's domain
source /opt/ros/jazzy/setup.bash && ROS_DOMAIN_ID=13 ros2 launch rosbridge_server rosbridge_websocket_launch.xml

# T3 follower: then type e + Enter (add --dry-run for test step 4)
cd ~/Karel/robot_remote && ./real_robot/run_mocap_follower.sh --arm right --mocap-domain 13

# T4 recorder (optional): Enter = start/save, n = next flap (release the clutch first), d = discard, q = quit
cd ~/Karel/robot_remote && ./recording/run_record.sh --source real --root <folder> --name <dataset> \
    --task "<task>" --cameras head wrist_right [--flaps-sequence]
```

- Stop order: recorder `q` → follower `q` → rosbridge Ctrl+C → driver Ctrl+C.
- If the follower disabled itself after a fault, check the arm first. To re-enable the motors, run this in a Thor
  terminal and then type `e` in the follower:

```bash
source /opt/ros/jazzy/setup.bash && ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 \
  ros2 service call /right/igus_rebel/reset_and_enable std_srvs/srv/Trigger
```

## Appendix B: rosbridge messages

roslibpy:

```python
import roslibpy

NAMES = [f"arm_right_joint{i}" for i in range(1, 7)]
ros = roslibpy.Ros(host="192.168.50.152", port=9090)
ros.run(timeout=5)                                   # raises if it cannot connect

cmd = roslibpy.Topic(ros, "/dual_arm/isaac_joint_commands", "sensor_msgs/msg/JointState", queue_size=1)
cmd.advertise()                                      # only with --enable-motion
cmd.publish(roslibpy.Message({"name": NAMES, "position": [float(v) for v in q]}))

def on_js(msg):                                      # runs in roslibpy's thread: just store it + time.monotonic()
    idx = {n: i for i, n in enumerate(msg["name"])}
    if all(n in idx for n in NAMES):
        q_meas = [msg["position"][idx[n]] for n in NAMES]

js = roslibpy.Topic(ros, "/joint_states", "sensor_msgs/msg/JointState", throttle_rate=10, queue_length=1)
js.subscribe(on_js)
st = roslibpy.Topic(ros, "/mocap_follower/status", "std_msgs/msg/String")
st.subscribe(lambda m: print(m["data"]))
```

The same thing as raw rosbridge v2 JSON (for `websocket-client`):

```json
{"op": "advertise", "topic": "/dual_arm/isaac_joint_commands", "type": "sensor_msgs/msg/JointState"}
{"op": "publish", "topic": "/dual_arm/isaac_joint_commands",
 "msg": {"name": ["arm_right_joint1", "arm_right_joint2", "arm_right_joint3",
                  "arm_right_joint4", "arm_right_joint5", "arm_right_joint6"],
         "position": [0.0, 0.0, 1.047, 0.0, 0.873, 0.0]}}
{"op": "subscribe", "topic": "/joint_states", "type": "sensor_msgs/msg/JointState", "throttle_rate": 10, "queue_length": 1}
{"op": "subscribe", "topic": "/mocap_follower/status", "type": "std_msgs/msg/String"}
```

Incoming data arrives as `{"op": "publish", "topic": "/joint_states", "msg": {...}}`.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Cannot connect | rosbridge not running, the Thor IP changed, or this PC is on another network |
| Connected, but no `/joint_states` | the follower is not running or is not on domain 13 like rosbridge; or the driver is not up (the follower only relays what it gets from the driver) |
| Status `waiting for the mocap target to come within 3 deg` | your target is far from the arm: release and press the clutch again (that starts from the measured joints) |
| Status `mocap stream stale` while engaged | your stream paused: Wi-Fi hiccup, or the loop is blocked. Check the publish rate. After a release this message is normal |
| Status `disabled after a fault (arm did not follow)` | motors off, e-stop or blocked: the user checks the arm (Appendix A), then types `e` |
| Status `disabled` | the operator has not typed `e` in the follower yet |
| Status `home` | the follower is taking the arm home after an episode; press the clutch again when it reports `hold` |

Notes about this repo: it is the copy that was on the Thor on 2026-11-19. If the code on this PC is newer, keep yours
and apply this spec to it. `config.toml` expects `igus_rebel_description` next to this folder (the TEEP_Projects
layout). `generated/` is rebuilt automatically and is not committed.
