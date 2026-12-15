# Fine-Tuning `sc_insertion_urdf_ik.py`

To fine-tune `sc_insertion_urdf_ik.py` reliably in Gazebo, tune the geometry, grasp, and motion parameters in this order:

## 1. Dial in `TCP_OFFSET` and `GRASP_Z_OFFSET`
- **`TCP_OFFSET` (`PyKDL.Vector(0.0, 0.0, 0.145)`)**: Set `z` to the distance from `tool0` to the middle of the AG95 finger pads when closed. To check it, command the arm to `above_plug` with `GRIP_CLOSE` and inspect whether the fingertip center sits `SAFE_HEIGHT` (`0.08` m) above the target.
- **`GRASP_Z_OFFSET` (`0.0155`)**: Adjust in `0.002 m` (2 mm) steps relative to `PLUG_WORLD` (`z = 0.76`). Lower it if the fingers grab too high on the plug; raise it if the fingertips brush the table (`z = 0.75`).
- **`SAFE_HEIGHT` (`0.08`)**: Ensure `grasp_pos.z() + SAFE_HEIGHT` and `insert_pos.z() + SAFE_HEIGHT` easily clear the tallest part of the plug and port during `above_plug -> above_port`.

## 2. Align Finger and Port Orientation (`GRASP_RPY`)
- **`GRASP_RPY = (math.pi, 0.0, math.pi / 2)`**: The first two values (`pi, 0.0`) point `tool0 +Z` straight down; the third value (`yaw`) rotates the gripper around vertical `Z`.
- Tune `yaw` so the AG95 fingers close onto the flat sides of the SC plug and the plug's keyway lines up with the SC port slot.
- If the plug and port have different orientations in `sim/insertion.sdf`, define a separate `INSERT_RPY` for `above_port`, `insert_down`, and `retreat`, and interpolate `yaw` in `above_plug -> above_port`.

## 3. Tune Gripper Preload (`GRIP_CLOSE`, `GRIP_SETTLE_SEC`)
- **`GRIP_CLOSE` (`0.5`)**: Adjust in `0.02–0.05 rad` steps. If the plug wobbles or slips during `lift_up` or `insert_down`, increase `GRIP_CLOSE` slightly (up to `0.62` max in `gripper_move.py`) or raise `p_gain`/`i_gain` in `attach_gripper.py`. If the plug pops out when closing, decrease `GRIP_CLOSE` slightly.
- **`GRIP_SETTLE_SEC` (`0.9`)**: Keep this long enough for the fingers to reach steady-state force before `lift_up` begins.

## 4. Tune Insertion Depth and Approach Speed
- **`INSERT_Z_OFFSET` (`0.020`)**: Tune in `0.001–0.002 m` steps. If the plug stops short of seating, lower `INSERT_Z_OFFSET`; if the arm keeps pushing into the static port and causes bouncing or finger slip, raise it.
- **`CART_STEP_M` (`0.003`) & `STEP_DT` (`0.02`)**: Together these set Cartesian speed (`0.15 m/s`). Slowing down during `grasp_down` and `insert_down` (for example, doubling `STEP_DT` to `0.04 s` or halving `CART_STEP_M` to `0.0015 m` for those two segments) reduces contact impact and gives Gazebo's `JointPositionController` time to track without lag.

## 5. Check XY Offset and IK Margin
- **Tiny XY misalignment**: Because `insertion.sdf` has a static port at `(0.50, 0.12, 0.76)` and a dynamic plug at `(0.22, -0.12, 0.76)`, any slight asymmetric grasp shift can cause the plug to catch on the port rim. If it consistently hits one edge of the port, nudge `PORT_WORLD` (or add a small XY offset to `insert_pos`) by `0.001–0.002 m` at a time.
- **IK stability**: Keep `GZ_JOINT_MIN`/`GZ_JOINT_MAX` at `±3.14` and, if `ik_solve_elbow_up` ever fails near the port, adjust `HOME_WORLD` or `seed` slightly closer to the workspace center so the wrist doesn't approach a singularity or joint limit.
