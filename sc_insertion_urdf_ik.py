# sc_insertion_urdf_ik.py
import math
import time
import PyKDL
import rclpy
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from std_msgs.msg import Float64
from urdf_parser_py.urdf import URDF

# ==================================================
# 配置区
# ==================================================
URDF_PATH = "ur5e.urdf"
BASE_LINK = "base_link"
END_LINK = "tool0"  # attach_gripper.py 挂载在 tool0，+Z 轴朝外（沿夹爪方向）

BASE_WORLD = PyKDL.Vector(-0.15, 0.0, 0.75)
PLUG_WORLD = PyKDL.Vector(0.22, -0.12, 0.76)
PORT_WORLD = PyKDL.Vector(0.50, 0.12, 0.76)
HOME_WORLD = PyKDL.Vector(0.25, 0.0, 1.05)

SAFE_HEIGHT = 0.08
GRASP_Z_OFFSET = 0.040   # 抓取高度相对 PLUG_WORLD 的 Z 偏移（米）
INSERT_Z_OFFSET = 0.040  # 插入高度相对 PORT_WORLD 的 Z 偏移（米）

CART_STEP_M = 0.003
STEP_DT = 0.02

# tool0 +Z 垂直朝下 (-Z_base)；第3个 yaw 角用于调整指尖朝向
GRASP_RPY = (math.pi, 0.0, math.pi / 2)
# tool0 到夹爪指尖抓取中心的偏移（米），请根据实际模型高度微调
TCP_OFFSET = PyKDL.Vector(0.0, 0.0, 0.15)

GRIP_OPEN = 0
GRIP_CLOSE = 0.5

MAX_IK_ERR_M = 0.005
MAX_ROT_ERR_RAD = 0.15

# 软件关节角限位（弧度）
GZ_JOINT_MIN = -3.14
GZ_JOINT_MAX = 3.14

GZ_DISCOVERY_SEC = 0.5
HOME_MOVE_SEC = 2.5
GRIP_SETTLE_SEC = 0.9
PASS_SETTLE_SEC = 0.4

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
# ==================================================


def build_chain_and_limits_from_urdf():
    robot = URDF.from_xml_file(URDF_PATH)
    print("URDF 中的所有 link:")
    for link in robot.links:
        print("  ", link.name)

    children = {link.name: [] for link in robot.links}
    for joint in robot.joints:
        children[joint.parent].append((joint.child, joint))

    queue = [(BASE_LINK, [])]
    visited = set()
    found_path = None
    while queue:
        node, path = queue.pop(0)
        if node == END_LINK:
            found_path = path
            break
        if node in visited:
            continue
        visited.add(node)
        for child, joint in children.get(node, []):
            queue.append((child, path + [(joint, child)]))

    if found_path is None:
        raise RuntimeError(f"无法找到从 {BASE_LINK} 到 {END_LINK} 的运动链路径")

    chain = PyKDL.Chain()
    q_min = []
    q_max = []

    for joint, _ in found_path:
        rpy = joint.origin.rpy if joint.origin and joint.origin.rpy else [0.0, 0.0, 0.0]
        xyz = joint.origin.xyz if joint.origin and joint.origin.xyz else [0.0, 0.0, 0.0]
        rot = PyKDL.Rotation.RPY(*rpy)
        trans = PyKDL.Vector(*xyz)
        frame = PyKDL.Frame(rot, trans)

        if joint.type in ("revolute", "continuous"):
            ax = PyKDL.Vector(*joint.axis)
            if ax.Norm() < 1e-9:
                raise RuntimeError(f"关节 {joint.name} 的旋转轴为零向量")

            # URDF 语义：先应用 joint.origin (frame)，再绕子坐标系下的 axis 旋转
            chain.addSegment(PyKDL.Segment(PyKDL.Joint(PyKDL.Joint.Fixed), frame))
            j = PyKDL.Joint(PyKDL.Vector(0.0, 0.0, 0.0), ax, PyKDL.Joint.RotAxis)
            chain.addSegment(PyKDL.Segment(j, PyKDL.Frame()))

            if joint.type == "revolute" and joint.limit is not None:
                lo = joint.limit.lower if joint.limit.lower is not None else -2.0 * math.pi
                hi = joint.limit.upper if joint.limit.upper is not None else 2.0 * math.pi
            else:
                lo, hi = -2.0 * math.pi, 2.0 * math.pi

            q_min.append(max(GZ_JOINT_MIN, float(lo)))
            q_max.append(min(GZ_JOINT_MAX, float(hi)))
        elif joint.type == "fixed":
            j_fixed = PyKDL.Joint(PyKDL.Joint.Fixed)
            chain.addSegment(PyKDL.Segment(j_fixed, frame))
        else:
            raise RuntimeError(f"不支持的关节类型: {joint.type}")

    active_joints = chain.getNrOfJoints()
    print(f"运动链中的有效转动关节数: {active_joints}")
    if active_joints != 6:
        raise RuntimeError(f"期望 6 个转动关节，实际得到 {active_joints}")

    return chain, q_min, q_max


def clamp_q(q_arr, q_min, q_max):
    out = PyKDL.JntArray(6)
    for i in range(6):
        val = float(q_arr[i])
        out[i] = max(q_min[i], min(q_max[i], val))
    return out


def solve_6x6(a, b):
    """高斯消元求解 6x6 线性方程组 A x = b。"""
    n = 6
    aug = [a[r][:] + [b[r]] for r in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-12:
            continue
        aug[col], aug[piv] = aug[piv], aug[col]
        piv_val = aug[col][col]
        for c in range(col, n + 1):
            aug[col][c] /= piv_val
        for r in range(n):
            if r != col and aug[r][col] != 0.0:
                factor = aug[r][col]
                for c in range(col, n + 1):
                    aug[r][c] -= factor * aug[col][c]
    return [aug[r][n] for r in range(n)]


def dls_ik_fallback(
    fk_solver,
    jac_solver,
    flange_target,
    q_seed,
    q_min,
    q_max,
    rot_weight=0.35,
    max_iter=150,
):
    """基于 KDL 雅可比的阻尼最小二乘（DLS）兜底求解器。"""
    q = clamp_q(q_seed, q_min, q_max)
    jac = PyKDL.Jacobian(6)
    best_q = PyKDL.JntArray(q)
    best_cost = float("inf")

    for it in range(max_iter):
        cur = PyKDL.Frame()
        fk_solver.JntToCart(q, cur)
        twist = PyKDL.diff(cur, flange_target)
        pos_err = twist.vel.Norm()
        rot_err = twist.rot.Norm()

        cost = pos_err + 0.1 * rot_err
        if math.isfinite(cost) and cost < best_cost:
            best_cost = cost
            best_q = PyKDL.JntArray(q)

        if pos_err <= 2e-3 and rot_err <= 0.08:
            return q, True, pos_err, rot_err

        jac_solver.JntToJac(q, jac)

        err_vec = [
            twist.vel.x(),
            twist.vel.y(),
            twist.vel.z(),
            rot_weight * twist.rot.x(),
            rot_weight * twist.rot.y(),
            rot_weight * twist.rot.z(),
        ]

        w_row = [1.0, 1.0, 1.0, rot_weight, rot_weight, rot_weight]
        lam = 0.04 if it < max_iter // 2 else 0.015

        jt_e = [0.0] * 6
        a = [[0.0] * 6 for _ in range(6)]
        for col in range(6):
            s = 0.0
            for row in range(6):
                s += (w_row[row] * jac[row, col]) * err_vec[row]
            jt_e[col] = s

        for i in range(6):
            for j in range(i, 6):
                dot = 0.0
                for row in range(6):
                    dot += (w_row[row] * jac[row, i]) * (w_row[row] * jac[row, j])
                if i == j:
                    dot += lam * lam
                a[i][j] = dot
                a[j][i] = dot

        dq = solve_6x6(a, jt_e)
        max_dq = max((abs(v) for v in dq), default=0.0)
        step_scale = min(1.0, 0.25 / max_dq) if max_dq > 1e-12 else 0.0

        q_next = PyKDL.JntArray(6)
        for i in range(6):
            q_next[i] = max(q_min[i], min(q_max[i], float(q[i]) + step_scale * dq[i]))
        q = q_next

    cur = PyKDL.Frame()
    fk_solver.JntToCart(best_q, cur)
    twist = PyKDL.diff(cur, flange_target)
    pos_err = twist.vel.Norm()
    rot_err = twist.rot.Norm()
    ok = pos_err <= MAX_IK_ERR_M and rot_err <= MAX_ROT_ERR_RAD
    return best_q, ok, pos_err, rot_err


class RobotCmdCtrl(Node):
    def __init__(self, joint_names):
        super().__init__("sc_insertion_ctrl")
        self._grip_pub = self.create_publisher(Float64, "/gripper_cmd", 10)
        self._gz = GzNode()
        self._gz_pubs = {
            name: self._gz.advertise(f"/gz/ur/joint/{name}/cmd_pos", Double)
            for name in joint_names
        }

    def wait_for_discovery(self, sec=GZ_DISCOVERY_SEC):
        end_t = time.time() + sec
        while time.time() < end_t:
            rclpy.spin_once(self, timeout_sec=0.05)

    def set_gripper(self, val, hold_sec=0.25):
        msg = Float64(data=float(val))
        end_t = time.time() + hold_sec
        while time.time() < end_t:
            self._grip_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def send_all_joints(self, q, joint_names):
        for i, name in enumerate(joint_names):
            msg = Double()
            msg.data = float(q[i])
            self._gz_pubs[name].publish(msg)


def world2base(p_world):
    return p_world - BASE_WORLD


def build_seed_candidates(seed, target_xy):
    pan_guess = math.atan2(target_xy.y(), target_xy.x()) if target_xy.Norm() > 1e-4 else 0.0
    return [
        list(seed),
        [pan_guess, -1.4, 1.4, -1.57, -1.57, 0.0],
        [pan_guess, -1.4, 1.4, -1.57, 1.57, 0.0],
        [pan_guess, -1.2, 1.0, -1.3, -1.57, 0.0],
        [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    ]


def ik_solve_elbow_up(
    lma_solver,
    fk_solver,
    jac_solver,
    tcp_target,
    rpy,
    tcp_off,
    seed,
    q_min,
    q_max,
    allow_fallback_seeds=True,
):
    rot = PyKDL.Rotation.RPY(*rpy)
    tcp_frame = PyKDL.Frame(rot, tcp_target)
    end_frame = tcp_frame * PyKDL.Frame(PyKDL.Rotation(), -tcp_off)

    seed_list = build_seed_candidates(seed, tcp_target) if allow_fallback_seeds else [list(seed)]

    best_q = None
    best_err = float("inf")
    best_rot_err = float("inf")
    last_ret = None

    for s in seed_list:
        q_seed = clamp_q(s, q_min, q_max)
        q_out = PyKDL.JntArray(6)
        ret = lma_solver.CartToJnt(q_seed, end_frame, q_out)
        last_ret = ret
        q_clamped = clamp_q(q_out, q_min, q_max)

        fk_end = PyKDL.Frame()
        fk_solver.JntToCart(q_clamped, fk_end)
        fk_tcp = fk_end * PyKDL.Frame(PyKDL.Rotation(), tcp_off)
        err = (fk_tcp.p - tcp_target).Norm()
        rot_err = PyKDL.diff(fk_end, end_frame).rot.Norm()

        if math.isfinite(err) and err < best_err:
            best_err = err
            best_rot_err = rot_err
            best_q = q_clamped

        if ret >= 0 and err <= MAX_IK_ERR_M and rot_err <= MAX_ROT_ERR_RAD:
            return q_clamped, err

        for rw in (0.5, 0.25):
            q_dls, ok_dls, err_dls, rot_err_dls = dls_ik_fallback(
                fk_solver, jac_solver, end_frame, q_seed, q_min, q_max, rot_weight=rw
            )
            if math.isfinite(err_dls) and err_dls < best_err:
                best_err = err_dls
                best_rot_err = rot_err_dls
                best_q = q_dls

            if ok_dls and err_dls <= MAX_IK_ERR_M and rot_err_dls <= MAX_ROT_ERR_RAD:
                return q_dls, err_dls

    best_tcp_str = "None"
    if best_q is not None:
        fk_b = PyKDL.Frame()
        fk_solver.JntToCart(best_q, fk_b)
        p_b = (fk_b * PyKDL.Frame(PyKDL.Rotation(), tcp_off)).p
        best_tcp_str = f"({p_b.x():.4f}, {p_b.y():.4f}, {p_b.z():.4f})"

    raise RuntimeError(
        f"目标点 ({tcp_target.x():.4f}, {tcp_target.y():.4f}, {tcp_target.z():.4f}) IK 失败 "
        f"（最佳位置误差: {best_err:.4f} m，姿态误差: {best_rot_err:.4f} rad，"
        f"最佳 TCP: {best_tcp_str}，LMA 返回码: {last_ret}）"
    )


def move_joints(ctrl, q_start, q_end, duration_sec=HOME_MOVE_SEC, dt=STEP_DT):
    """关节空间平滑插补，避免初始从零位直接跳变到目标姿态。"""
    steps = max(1, math.ceil(duration_sec / dt))
    q_interp = PyKDL.JntArray(6)
    for k in range(1, steps + 1):
        alpha = k / steps
        for i in range(6):
            q_interp[i] = float(q_start[i]) + alpha * (float(q_end[i]) - float(q_start[i]))
        ctrl.send_all_joints(q_interp, JOINT_NAMES)
        rclpy.spin_once(ctrl, timeout_sec=0.0)
        time.sleep(dt)


def move_linear(ctrl, lma_solver, fk_solver, jac_solver, start_tcp, end_tcp, rpy, tcp_off, q_cur, q_min, q_max):
    diff = end_tcp - start_tcp
    dist = diff.Norm()

    if dist < 1e-6:
        q, _ = ik_solve_elbow_up(
            lma_solver, fk_solver, jac_solver, end_tcp, rpy, tcp_off, q_cur, q_min, q_max,
            allow_fallback_seeds=False,
        )
        ctrl.send_all_joints(q, JOINT_NAMES)
        rclpy.spin_once(ctrl, timeout_sec=0.0)
        return q

    steps = max(1, math.ceil(dist / CART_STEP_M))
    for k in range(1, steps + 1):
        alpha = k / steps
        pt = start_tcp + diff * alpha
        # 轨迹插补期间严格使用 q_cur 作为种子，防止构型突变
        q, _ = ik_solve_elbow_up(
            lma_solver, fk_solver, jac_solver, pt, rpy, tcp_off, q_cur, q_min, q_max,
            allow_fallback_seeds=False,
        )
        ctrl.send_all_joints(q, JOINT_NAMES)
        rclpy.spin_once(ctrl, timeout_sec=0.0)
        q_cur = q
        if k == 1 or k == steps or k % 15 == 0:
            print(f"  进度: {k}/{steps} 步")
        time.sleep(STEP_DT)
    return q_cur


def main():
    rclpy.init()
    ctrl = RobotCmdCtrl(JOINT_NAMES)

    try:
        print("等待 Gazebo Transport 话题发现...")
        ctrl.wait_for_discovery()

        chain, q_min, q_max = build_chain_and_limits_from_urdf()
        fk = PyKDL.ChainFkSolverPos_recursive(chain)
        jac = PyKDL.ChainJntToJacSolver(chain)
        lma = PyKDL.ChainIkSolverPos_LMA(chain)
        print(f"已加载运动链: {BASE_LINK} -> {END_LINK}")

        seed = [0.0, -1.4, 1.4, -1.57, -1.57, 0.0]

        plug_base = world2base(PLUG_WORLD)
        port_base = world2base(PORT_WORLD)
        grasp_pos = plug_base + PyKDL.Vector(0.0, 0.0, GRASP_Z_OFFSET)
        insert_pos = port_base + PyKDL.Vector(0.0, 0.0, INSERT_Z_OFFSET)
        above_plug = grasp_pos + PyKDL.Vector(0.0, 0.0, SAFE_HEIGHT)
        above_port = insert_pos + PyKDL.Vector(0.0, 0.0, SAFE_HEIGHT)
        home = world2base(HOME_WORLD)

        waypoints = [
            ("home", home, GRIP_OPEN),
            ("above_plug", above_plug, GRIP_OPEN),
            ("grasp_down", grasp_pos, GRIP_OPEN),
            ("grasp_close", grasp_pos, GRIP_CLOSE),
            ("lift_up", above_plug, GRIP_CLOSE),
            ("above_port", above_port, GRIP_CLOSE),
            ("insert_down", insert_pos, GRIP_CLOSE),
            ("release", insert_pos, GRIP_OPEN),
            ("retreat", above_port, GRIP_OPEN),
            ("back_home", home, GRIP_OPEN),
        ]

        current_q, err = ik_solve_elbow_up(
            lma, fk, jac, waypoints[0][1], GRASP_RPY, TCP_OFFSET, seed, q_min, q_max,
            allow_fallback_seeds=True,
        )
        print(f"Home 点 IK 误差: {err:.4f} m")

        # 先打开夹爪并从 Gazebo 初始零位平滑移动到 Home
        ctrl.set_gripper(waypoints[0][2])
        q_spawn = PyKDL.JntArray(6)
        print(f"\n>>> spawn -> home (关节空间平滑过渡 {HOME_MOVE_SEC:.1f}s)")
        move_joints(ctrl, q_spawn, current_q, duration_sec=HOME_MOVE_SEC)
        time.sleep(0.5)

        for idx in range(1, len(waypoints)):
            prev_label, start_p, _ = waypoints[idx - 1]
            label, end_p, grip_val = waypoints[idx]
            print(f"\n>>> {prev_label} -> {label}")
            current_q = move_linear(
                ctrl, lma, fk, jac, start_p, end_p, GRASP_RPY, TCP_OFFSET, current_q, q_min, q_max
            )
            ctrl.set_gripper(grip_val)
            pause_sec = GRIP_SETTLE_SEC if label in ("grasp_close", "release") else PASS_SETTLE_SEC
            time.sleep(pause_sec)

        print("\n✅ SC 插入序列执行完成。")
    finally:
        ctrl.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()