"""
DIAL controller: Till's final DIAL (Till-mpc-semester-project, branch pvp, commit 35c96ab;
SP_hockey/literature/report-till.pdf) for robot 1.

Every 1 / dial.path_planning_hz the planner (planner.py) plans a shot from the current state:
- in DEF, from a fresh initial guess (initial_plan), while an LQR holds robot 1 at home;
- in ATT, warm-started from the previous plan shifted by the planning period (warm_start).
Robot 1 switches to ATT when a plan is a valid shot, and then follows it with the MPC path
follower (follower.py); it switches back to DEF when it touches the puck. The planner imagines
robot 2 standing still (no force).

dial.follower "shot_tracker" (comparison with shot_mpc, stage 2): in ATT, shot_mpc's controller (holohover_control
PlanController and its tracking QP, as controllers/shot_mpc) follows DIAL's plans instead of the
MPC path follower: every plan is handed to it as a Plan (DIAL's planned states at the H nodes and
its inputs as accelerations, table frame). DEF stays DIAL's (LQR at home).

Differences from Till's code: the plant is simulation/dynamics.py while DIAL plans with his
physics (model.py), and there is no planning delay (his path_planning_delay_ms).
"""

import time
import numpy as np
import jax
import jax.numpy as jnp
import interpax

from controllers import DEF, ATT
from controllers.pd import home_state
from .follower import build_lqr_controller, build_path_follower
from .planner import build_dial_path_planner
from .rollout import rollout, rollout_mpc
from .seeds import Seeds


class DialFactory:
    """Builds the jitted planner, follower and helpers once per process (on the first episode):
    each jax.jit compiles on its first call."""

    def __init__(self, config):
        self.config = config
        self.parts = None
        if config["dial"].get("planner_device", "default") == "gpu":
            # Only the planner runs on the GPU (build_parts): the follower, the LQR and the plant are
            # small sequential computations every step, faster on the CPU. This runs before
            # physics_from_config (controllers.load), so the plant's arrays are on the CPU too.
            jax.config.update("jax_default_device", jax.devices("cpu")[0])

    def new(self, physics, init_state, verbose=False):
        if self.parts is None:
            self.parts = build_parts(self.config, physics)
        return DialController(self.config, physics, **self.parts)

    def summary(self, logs):
        return ""

    def close(self):
        pass


def build_parts(config, physics):
    d = config["dial"]
    H, K = d["H"], d["n_knots"]
    dt_pp = 1.0 / d["path_planning_hz"]
    a_max = config["simulation"]["u_limits"][0] / config["robot"]["mass"]
    knot_times = jnp.linspace(0.0, 1.0, K + 1, endpoint=False)
    control_times = jnp.linspace(0.0, 1.0, H, endpoint=False)
    spline_bc = ((1, jnp.zeros(3)), "not-a-knot")  # zero slope at the start

    def enemy(x):
        return jnp.zeros(3)  # robot 2 imagined still

    def_controller = build_lqr_controller(home_state(config, 1), config, physics)
    # initial_plan's reach QP: dial.initial_plan_end_weight (a number: soft end position) when set,
    # else the follower's dial.terminal_position_weight (null: Till's hard end, often infeasible)
    reach = build_path_follower(config, physics, final_only=True,
                                end_weight=d.get("initial_plan_end_weight", d["terminal_position_weight"]))

    @jax.jit
    def initial_plan(state):
        """tf: the time robot 1 needs, at full acceleration along x, to meet the puck (at most 1 s);
        inputs: the follower driving robot 1 to where the puck will be at tf, fitted with the spline."""
        rel_dist = jnp.abs(state[0] - state[12])
        delta_v = state[3] - state[15]
        tf = jnp.minimum(delta_v / a_max + jnp.sqrt((delta_v / a_max) ** 2 + 2 * rel_dist / a_max), 1.0)
        puck_traj, _, _ = rollout(state.at[:6].set(0.0), jnp.zeros((H, 3)), physics, tf / H, enemy)
        _, inputs = rollout_mpc(state, puck_traj[-1, 12:15], H, physics, tf / H, enemy, reach)
        knots = interpax.CubicSpline(control_times, inputs, axis=0, bc_type=spline_bc, check=False)(knot_times)
        return tf, interpax.CubicSpline(knot_times, knots, axis=0, bc_type=spline_bc, check=False)

    @jax.jit
    def warm_start(spline, tf, cost):
        """The plan dt_pp later: the spline shifted by dt_pp and re-sampled over [0, tf - dt_pp],
        with its slope kept at the splice."""
        tf_new = jnp.maximum(tf - dt_pp, 1e-8)

        def shift(_):
            times = jnp.clip((dt_pp + knot_times * tf_new) / jnp.maximum(tf, 1e-8), 0.0, 1.0)
            rate = spline.derivative()(times[0]) * (tf_new / jnp.maximum(tf, 1e-8))
            shifted = interpax.CubicSpline(knot_times, spline(times), axis=0, bc_type=((1, rate), "not-a-knot"),
                                           check=False)
            return shifted, tf_new, cost - 1e1 * tf**2 + 1e1 * tf_new**2

        return jax.lax.cond(tf_new > 1e-8, shift, lambda _: (spline, tf, jnp.inf), operand=None)

    @jax.jit
    def knots_spline(knots):
        """A seed's input spline from its K+1 knot values."""
        return interpax.CubicSpline(knot_times, knots, axis=0, bc_type=spline_bc, check=False)

    planner = build_dial_path_planner(config, def_controller, enemy)
    # Several seeds (dial.seeds): from DEF, dial.Nw is shared among the seeds' expected count, one planner
    # run around each (shot_cold gives one seed per bounce sequence, 2 K + 1 = 5)
    names = d.get("seeds", ["dial"])
    n_seeds = sum(5 if n == "shot_cold" else 1 for n in names)
    seed_planner = None
    if n_seeds > 1:
        config_seed = {**config, "dial": {**d, "Nw": d["Nw"] // n_seeds}}
        seed_planner = build_dial_path_planner(config_seed, def_controller, enemy)
    if d.get("planner_device", "default") == "gpu":
        gpu, cpu = jax.devices("gpu")[0], jax.devices("cpu")[0]
        planner = on_device(planner, gpu, cpu)
        seed_planner = seed_planner and on_device(seed_planner, gpu, cpu)

    tracker = None
    if d.get("follower", "dial") == "shot_tracker":
        from controllers.shot_mpc.controller import make_tracker
        tracker = make_tracker({**config, "shot_mpc": {"tracker": True}})

    return dict(
        tracker=tracker,
        planner=planner,
        seed_planner=seed_planner,
        seeds=Seeds(config, np.asarray(knot_times)) if n_seeds > 1 else None,
        knots_spline=knots_spline,
        follower=build_path_follower(config, physics),
        def_controller=def_controller,
        initial_plan=initial_plan,
        warm_start=warm_start,
    )


def on_device(f, device, home):
    """f run on `device` (its inputs copied there), its outputs copied back to `home`."""
    def wrapped(*args):
        return jax.device_put(f(*jax.device_put(args, device)), home)
    return wrapped


class DialController:
    def __init__(self, config, physics, planner, follower, def_controller, initial_plan, warm_start,
                 seed_planner=None, seeds=None, knots_spline=None, tracker=None):
        d = config["dial"]
        self.physics = physics
        self.planner, self.follower, self.def_controller = planner, follower, def_controller
        self.seed_planner, self.seeds, self.knots_spline = seed_planner, seeds, knots_spline
        self.a_max = config["simulation"]["u_limits"][0] / config["robot"]["mass"]
        self.seed_name = "dial"  # the seed of the current plan
        self.initial_plan, self.warm_start = initial_plan, warm_start
        self.dt = 1.0 / config["simulation"]["hz"]
        self.replan_every = int(round(config["simulation"]["hz"] / d["path_planning_hz"]))
        self.u_max = np.array(config["simulation"]["u_limits"])
        H, n_goal_check = d["H"], int(round(d["goal_check_horizon"] * d["goal_check_hz"]))

        self.key = jax.random.PRNGKey(d.get("seed", 0))  # every episode starts from this key
        self.mode = DEF
        self.attacking = False  # mode during the current step: a contact in DEF does not count
        self.valid_shot = False  # the last plan is a valid shot
        self.spline, self.tf, self.cost = None, 0.0, np.inf
        self.plan = np.zeros((H, 9))  # (H, 9): planned states and inputs
        self.future = np.zeros((H + n_goal_check, 18))  # planned states, then the shot
        self.diffusion_trajs = np.zeros((d["N"], d["n_debug_trajectories"], H, 2))
        self.diffusion_costs = np.zeros((d["N"], d["n_debug_trajectories"]))
        self.plan_history = []  # (t, seed, tf) of every plan that is a valid shot
        self.nonfinite_inputs = 0  # steps whose controller input was not finite (zeroed)
        self.planner_ms = []  # wall time of each planner call (initial plan / warm start + DIAL), ms
        self.tracker_ms = []  # wall time of the follower / defence controller at each step, ms
        self.best_sample = (np.inf, np.zeros((H, 3)), 0.0)  # cheapest valid sample of the last plan (planner.py)

        self.plan_ctrl = None  # dial.follower "shot_tracker": shot_mpc's controller follows the plans
        if tracker is not None:
            from controllers.shot_mpc.controller import plan_controller
            from controllers.shot_mpc.frames import body_mass, shot_params
            self.P = shot_params(config)
            self.plan_ctrl = plan_controller(tracker)
            self.body_mass = body_mass(self.P)

    def step(self, i, state):
        """Robot 1's input at control step i (world frame, clipped)."""
        self.attacking = self.mode == ATT
        replan = i % self.replan_every == 0
        if replan:
            t0 = time.perf_counter()
            x = jnp.asarray(state, dtype=jnp.float32)
            if self.mode == DEF and self.seeds is not None:
                out = self.plan_from_seeds(state, x)
            else:
                if self.mode == DEF:
                    tf, spline = self.initial_plan(x)
                    cost = jnp.inf
                    self.seed_name = "dial"
                else:
                    spline, tf, cost = self.warm_start(self.spline, self.tf, self.cost)
                out = self.planner(self.key, x, spline, tf, cost, self.physics)
            out = jax.block_until_ready(out)
            self.planner_ms.append(1e3 * (time.perf_counter() - t0))
            (self.key, self.spline, self.plan, self.tf, self.cost, self.future, self.diffusion_trajs,
             self.diffusion_costs, valid_shot, self.best_sample) = out
            self.valid_shot = bool(valid_shot)
            if self.valid_shot:
                self.plan_history.append((i * self.dt, self.seed_name, float(self.tf)))
            if self.plan_ctrl is not None and (self.mode == ATT or self.valid_shot):
                self.plan_ctrl.on_plan(self.tracked_plan(i * self.dt, state), i * self.dt)

        t0 = time.perf_counter()
        if self.attacking and self.plan_ctrl is not None:
            from controllers.shot_mpc.frames import state_world_to_table
            u = self.plan_ctrl.step(i * self.dt, state_world_to_table(state[0:6], self.P)) * self.body_mass
        elif self.attacking:
            u = self.follower(state, self.plan, self.tf, (i % self.replan_every) * self.dt)
        else:
            u = self.def_controller(state)
        u = np.asarray(u, dtype=float)
        self.tracker_ms.append(1e3 * (time.perf_counter() - t0))
        if not np.all(np.isfinite(u)):  # a QP that diverged: no input this step rather than a NaN plant
            self.nonfinite_inputs += 1
            u = np.zeros_like(u)
        if replan and self.mode == DEF and self.valid_shot:
            self.mode = ATT  # from the next step
        return np.clip(np.asarray(u, dtype=float), -self.u_max, self.u_max)

    def plan_from_seeds(self, state, x):
        """A plan from DEF with several seeds (dial.seeds): one planner run around each, the best kept:
        a valid shot first, then the lowest cost."""
        a = self.a_max
        rel, dv = abs(state[0] - state[12]), state[3] - state[15]
        tf0 = min(dv / a + np.sqrt((dv / a) ** 2 + 2 * rel / a), 1.0)  # initial_plan's tf
        dial_seed = self.initial_plan(x) if "dial" in self.seeds.names else (tf0, None)
        best, best_name, best_sample = None, None, None
        for name, tf, knots in self.seeds(state, tf0, dial_seed):
            if name == "dial" and knots is None:  # fallback, no other seed: DIAL's own initial plan
                tf, knots = self.initial_plan(x)
            spline = knots if name == "dial" else self.knots_spline(jnp.asarray(knots, dtype=jnp.float32))
            self.key, key = jax.random.split(self.key)
            out = self.seed_planner(key, x, spline, jnp.float32(tf), jnp.inf, self.physics)
            rank = (not bool(out[8]), float(out[4]))  # valid first, then cost
            if best is None or rank < best[0]:
                best, best_name = (rank, out), name
            if best_sample is None or float(out[9][0]) < float(best_sample[0]):
                best_sample = out[9]  # the cheapest single sample over all the seeds' runs
        self.seed_name = best_name
        return (self.key, *best[1][1:9], best_sample)

    def tracked_plan(self, t, state):
        """The current plan as shot_mpc's controller follows it (holohover_control Plan, table frame): node 0
        the state now, nodes 1..H DIAL's planned states after each input, the inputs as accelerations."""
        from holohover_control.plan import Plan
        from controllers.shot_mpc.frames import XY, state_world_to_table
        plan = np.asarray(self.plan, dtype=float)
        X = state_world_to_table(np.vstack([np.asarray(state[0:6], dtype=float), plan[:, 0:6]]), self.P)[:, XY]
        return Plan(self.seed_name, t, float(self.tf), X, plan[:, 6:8] / self.P.m_R)

    def notify_contact(self, t):
        if self.attacking:
            self.mode = DEF
            if self.plan_ctrl is not None:
                self.plan_ctrl.on_plan(None, t)

    def record(self, state, t):
        return {"path_plans": np.asarray(self.plan), "tfs": float(self.tf), "future_trajs": np.asarray(self.future),
                "diffusion_trajs": np.asarray(self.diffusion_trajs),
                "diffusion_costs": np.asarray(self.diffusion_costs)}

    def log(self):
        return {"plan_history": self.plan_history, "nonfinite_inputs": self.nonfinite_inputs,
                "planner_ms": self.planner_ms, "tracker_ms": self.tracker_ms}
