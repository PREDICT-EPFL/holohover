"""
ROS 2 node of Till's DIAL planner for one hovercraft (namespace hN), for the comparison with the shot
MPC in the Box2D simulation: the same topics as shot_planner_node, so control_plan follows DIAL's plans
with the shot MPC's tracker (DIAL planner + shot MPC tracker, not Till's MPC follower).

The planning is python-sim's DIAL (holohover_simulator/python-sim/controllers/dial, JAX), imported from
python-sim's directory (parameter python_sim) with its config (parameter dial_config, default the
real-time one: Nw 1000, N 3, soft-end initial guess). Its model keeps python-sim's robot and puck but
takes the table of the planner's parameters (shot_planner_config.yaml: wall faces = table size - 2
wall_inset), so its wall bounces are the Box2D table's.

    state         (in)   HolohoverStateStamped, the hovercraft's EKF, table frame
    /puck/state   (in)   HolohoverStateStamped, the puck's EKF, table frame
    episode       (in)   std_msgs/Int32: -1 idles the planner, an episode index restarts it afresh
    plan          (out)  HolohoverPlan, one candidate "dial" (chosen 0) while attacking, none (chosen -1)
                         while defending or idle
    timing/plan   (out)  std_msgs/Float64, wall time [ms] of each planner call

Every 1 / dial.path_planning_hz (python-sim's DialController.step): from the latest states, in DEF a
fresh initial guess (initial_plan), in ATT the previous plan shifted (warm_start), then the DIAL
planner. DEF -> ATT when a plan is a valid shot; ATT -> DEF at a contact (the shot planner's
model-based ContactDetector). In ATT every plan is published (t0: the state's time), as Till's
follower follows every plan. DIAL's inputs are forces on its robot (python-sim's mass): published as
accelerations, which Box2D's robot gets at the same limit (3.017 m/s^2).
"""

import json
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from holohover_msgs.msg import HolohoverPlan, HolohoverPlanCandidate, HolohoverState, HolohoverStateStamped
from std_msgs.msg import Float64, Int32

from .contact import ContactDetector
from .shot_mpc.params import PARAMETERS, Frame, ShotParams

DEF, ATT = 0, 1


def stamp_s(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class DialPlannerNode(Node):
    def __init__(self):
        super().__init__("dial_planner")
        p = {name: self.declare_parameter(name, None, ParameterDescriptor(dynamic_typing=True)).value
             for name in PARAMETERS + ("attack_goal", "contact.dv", "contact.margin", "contact.lookback")}
        self.P = P = ShotParams.from_parameters(p)
        self.frame = Frame(P, p["attack_goal"])
        self.contacts = ContactDetector(P, dv=p["contact.dv"], margin=p["contact.margin"],
                                        lookback=p["contact.lookback"])
        python_sim = self.declare_parameter("python_sim", "").value
        dial_config = self.declare_parameter("dial_config", "config/config_till_softinit_rt.json").value
        self.seed = int(self.declare_parameter("dial_seed", 0).value)
        self.active = not self.declare_parameter("start_idle", False).value

        # python-sim's DIAL, its config with the Box2D table (wall faces)
        sys.path.insert(0, python_sim)
        import jax
        import jax.numpy as jnp
        from simulation.setup import physics_from_config
        from controllers.dial.controller import build_parts
        self.jax, self.jnp = jax, jnp
        with open(os.path.join(python_sim, dial_config)) as f:
            config = json.load(f)
        inset = p["table.wall_inset"]
        config["table"]["width"] = p["table.width"] - 2 * inset
        config["table"]["height"] = p["table.height"] - 2 * inset
        config["simulation"]["opponent"] = "none"
        self.W, self.H = config["table"]["width"], config["table"]["height"]
        self.mass = config["robot"]["mass"]
        d = config["dial"]
        self.period = 1.0 / d["path_planning_hz"]
        self.H_plan = d["H"]
        t_build = time.perf_counter()
        self.physics = physics_from_config(config)
        parts = build_parts(config, self.physics)
        self.planner, self.initial_plan, self.warm_start = parts["planner"], parts["initial_plan"], parts["warm_start"]
        r2 = config["robot"]["robot2"]  # robot 2 is out of the scene (opponent none): its state is unused
        self.robot2 = np.array(list(r2["initial_position"]) + list(r2["initial_velocity"]), dtype=float)
        self.reset()
        self.compile()
        self.get_logger().info(f"DIAL ({dial_config}, Nw {d['Nw']}, N {d['N']}) on table {self.W:.3f} x {self.H:.3f}, "
                               f"planning at {d['path_planning_hz']:g} Hz, built and compiled in "
                               f"{time.perf_counter() - t_build:.1f} s")

        self.robot = None  # latest HolohoverStateStamped of the hovercraft
        self.puck = None  # and of the puck
        self.plan_publisher = self.create_publisher(HolohoverPlan, "plan", 10)
        self.time_publisher = self.create_publisher(Float64, "timing/plan", 10)
        sensors = MutuallyExclusiveCallbackGroup()
        self.create_subscription(HolohoverStateStamped, "state", self.state_callback, 10, callback_group=sensors)
        self.create_subscription(HolohoverStateStamped, "/puck/state", self.puck_callback, 10, callback_group=sensors)
        self.create_subscription(Int32, "episode", self.episode_callback, 10, callback_group=sensors)
        self.create_timer(self.period, self.planning_tick, callback_group=MutuallyExclusiveCallbackGroup())

    def reset(self):
        self.mode = DEF
        self.key = self.jax.random.PRNGKey(self.seed)
        self.spline, self.tf, self.cost = None, 0.0, np.inf

    def compile(self):
        """One plan in DEF then one in ATT from a dummy state, so JIT compilation is not in an episode."""
        x = np.zeros(18)
        x[[0, 1]] = 0.85 * self.W, 0.5 * self.H
        x[[12, 13, 15]] = 0.5 * self.W, 0.5 * self.H, 0.3
        x[6:12] = self.robot2
        for mode in (DEF, ATT):
            self.mode = mode
            self.plan(self.jnp.asarray(x, dtype=self.jnp.float32))
        self.reset()

    ###################
    ### Frames      ###
    ###################
    def world_state(self, robot, puck):
        """DIAL's 18-dim state [robot1, robot2, puck] (x, y, theta, vx, vy, omega), python-sim world frame
        (origin at the bottom-left wall corner), from table-frame states."""
        def body(msg):
            s = msg.state_msg
            return [s.x + 0.5 * self.W, s.y + 0.5 * self.H, s.yaw, s.v_x, s.v_y, s.w_z]
        return np.array(body(robot) + list(self.robot2) + body(puck), dtype=float)

    def table_xy(self, xy):
        return float(xy[0] - 0.5 * self.W), float(xy[1] - 0.5 * self.H)

    ###################
    ### Callbacks   ###
    ###################
    def state_callback(self, msg):
        self.robot = msg

    def episode_callback(self, msg):
        if msg.data < 0:
            self.active = False
            self.publish_none()
        else:
            self.reset()
            self.contacts.reset()
            self.active = True
        self.get_logger().info(f"episode {msg.data}" if msg.data >= 0 else "idle")

    def puck_callback(self, msg):
        self.puck = msg
        robot = self.robot
        if robot is None or not self.active:
            return
        fr, s, r = self.frame, msg.state_msg, robot.state_msg
        q, v = fr.pos_to_planner([s.x, s.y]), fr.vec_to_planner([s.v_x, s.v_y])
        if self.contacts.update(stamp_s(msg.header.stamp), q, v, fr.pos_to_planner([r.x, r.y])) and self.mode == ATT:
            self.mode = DEF  # Till: back to defence once robot 1 touches the puck
            self.publish_none()
            self.get_logger().info("contact")

    def plan(self, x):
        """One DIAL planner call from state x (Till's DialController.step at a replan). Returns its outputs."""
        if self.mode == DEF:
            tf, spline = self.initial_plan(x)
            cost = self.jnp.inf
        else:
            spline, tf, cost = self.warm_start(self.spline, self.tf, self.cost)
        out = self.jax.block_until_ready(self.planner(self.key, x, spline, tf, cost, self.physics))
        self.key, self.spline, plan, self.tf, self.cost, future = out[:6]
        return np.asarray(plan, dtype=float), float(self.tf), np.asarray(future, dtype=float), bool(out[8])

    def planning_tick(self):
        robot, puck = self.robot, self.puck
        if not self.active or robot is None or puck is None:
            return
        t0 = time.perf_counter()
        x = self.world_state(robot, puck)
        plan, tf, future, valid = self.plan(self.jnp.asarray(x, dtype=self.jnp.float32))
        self.time_publisher.publish(Float64(data=1e3 * (time.perf_counter() - t0)))
        if not self.active:
            return
        if self.mode == DEF and valid:
            self.mode = ATT
        if self.mode == ATT:
            self.publish_plan(robot, x, plan, tf, future)

    ###################
    ### Messages    ###
    ###################
    def publish_plan(self, robot, x, plan, tf, future):
        """DIAL's plan as one candidate: node 0 the robot's state planned from, nodes 1..H its planned states
        after each input, the inputs as accelerations; t0 the state's time."""
        c = HolohoverPlanCandidate(label="dial", cost=float(self.cost))
        c.t0 = robot.header.stamp
        c.tf = tf
        nodes = np.vstack([x[[0, 1, 3, 4]], plan[:, [0, 1, 3, 4]]])
        c.states = [HolohoverState(x=float(n[0] - 0.5 * self.W), y=float(n[1] - 0.5 * self.H), v_x=float(n[2]),
                                   v_y=float(n[3])) for n in nodes]
        c.acc_x = (plan[:, 6] / self.mass).tolist()
        c.acc_y = (plan[:, 7] / self.mass).tolist()
        c.impact_puck.x, c.impact_puck.y = self.table_xy(future[self.H_plan - 1, 12:14])
        c.puck_velocity.x, c.puck_velocity.y = float(future[self.H_plan, 15]), float(future[self.H_plan, 16])
        msg = HolohoverPlan(planner="dial", chosen=0, label="dial", candidates=[c])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "table"
        self.plan_publisher.publish(msg)

    def publish_none(self):
        msg = HolohoverPlan(planner="dial", chosen=-1, label="", candidates=[])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "table"
        self.plan_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DialPlannerNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
