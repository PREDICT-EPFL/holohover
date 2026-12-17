# Puck identification

Identifies a 2D model of the air-hockey puck (free flight on the table, rebound on the walls
and on a robot) from recordings of the puck EKF and the OptiTrack poses. Free flight: automatic
segmentation, manual review, fit, and a viewer that compares the measured motion with the model.
Impacts: the Walton parameters (`e_n`, `mu`, `e_t`) fitted by contact regime, for the walls and
for the robot.

## Layout

```
identify.py            command line (segment, review, fit, plot, walls, hits, synth)
config/
  config.yaml          settings, --config merges a partial file over it
  id_collisions.yaml   override for the puck-wall bags (docker/data/collisions-puck)
  id_robot_hits.yaml   override for the robot-hit bags (docker/data/collisions-robot-puck)
puck_id/
  data.py              bag reading, table frame, config and yaml helpers
  model.py             free flight and wall impact equations
  flight/              free-flight pipeline: segment.py, fit.py, synthetic.py (test bags)
  impacts/             regimes.py (fit by contact regime), walls.py, robot_hits.py
  ui/                  review and plot windows (gui.py, review.py, viewer.py), plot.py (matplotlib)
tests/
```

Style: PEP 8 with [ruff](https://docs.astral.sh/ruff/) (line length 120, settings in
[pyproject.toml](pyproject.toml)): `uvx ruff check .` and `uvx ruff format .`.

## Setup

Runs on the host with [uv](https://docs.astral.sh/uv/), which creates the environment (Python
3.12, downloaded by uv if needed) from [pyproject.toml](pyproject.toml) and `uv.lock` on the
first `uv run`:

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh   # once, if uv is not installed
cd src/holohover_simulator/identification
uv sync
```

The review and plot windows use [Dear ImGui / ImPlot](https://github.com/pthom/imgui_bundle)
(OpenGL). Open them on a machine with a display: on your laptop (copy the bag folder) or at the lab computer's screen. Over ssh X forwarding every frame
is sent as an image and the window runs at ~2 frames per second. `segment`, `fit` and
`plot --save` need no display.

## Recording

With the mocap and the puck EKF running (`navigation` node in the `/puck` namespace), record
the EKF state, the raw puck pose and the table pose:

```bash
ros2 bag record -s mcap -o puck_id_$(date +%Y-%m-%d_%H-%M-%S) \
  /puck/state /optitrack/puck/pose /optitrack/table/pose /tf
```

- `/puck/state` (EKF: position, yaw, velocities, yaw rate) is the data of the fit and the plots
  (`source: state` in [config.yaml](config/config.yaml)).
- `/optitrack/puck/pose` is used to find the segments and the walls, and to reject the EKF yaw
  where the mocap orientation is wrong. Without it everything runs on the EKF state, with worse
  impact detection (see below).
- `/optitrack/table/pose` defines the table frame used everywhere. Without it the mocap frame
  is used and the walls must be roughly aligned with its axes.

`source: pose` fits the raw pose instead (velocities then come from smoothing the positions).

### What the EKF state does at an impact

`/puck/state` is the EKF prediction at the 100 Hz timer, with a constant-acceleration model.
At every wall impact, on the first recording:
- the position keeps going into the wall for 2-3 samples (up to ~1 cm) before the next mocap
  update pulls it back,
- the velocity overshoots by up to ~35% (e.g. 1.18 instead of 0.85 m/s) and settles in ~0.1 s,
- the yaw follows the mocap orientation flips (yaw rates of hundreds of rad/s).

So the fit leaves out the EKF positions for `position_settle` (0.03 s) and the velocities for
`velocity_settle` (0.12 s) after each impact and hit, and the segmentation runs on the raw pose.
Away from contacts the EKF position matches the raw pose to ~0.25 mm.

Useful data: free glides at different speeds and directions, and bounces on the walls at
different angles and with different spins. Hits by a hand or a robot are detected and left out.

## Workflow

```bash
cd src/holohover_simulator/identification
uv run identify.py segment ../../../docker/data/puck_id_...   # automatic segments -> segments.yaml
uv run identify.py review  ../../../docker/data/puck_id_...   # check and correct them, save with s
uv run identify.py fit     ../../../docker/data/puck_id_...   # fit -> results.yaml
uv run identify.py plot    ../../../docker/data/puck_id_...   # measured vs model (windows)
uv run identify.py plot    ../../../docker/data/puck_id_... --save   # same as PNGs in plots/
uv run identify.py walls   ../../../docker/data/puck_id_... [BAG ...]  # wall impacts by regime -> walls.yaml
```

The bag path is the bag directory or its `.mcap`. The outputs go next to the bag, so the bag
directory must be writable: bags recorded in the docker container belong to root, take them
over once with `sudo chown -R $USER:$USER ../../../docker/data`. `segment` does not overwrite reviewed segments without `--force`.
Settings are in [config/config.yaml](config/config.yaml); `--config my.yaml` merges a partial file over it.

### segment

Events are peaks of the smoothed acceleration. Lines fitted to the position before and after
each event give the velocities, the impact time and the contact point. An event is a **wall
impact** when the velocity change is along a table axis and reverses the normal velocity; the
walls are lines fitted to the contact points (at least 3 impacts, no data beyond them). Other
events are **hits** (robot, hand), events without velocity change are **flight** (an
acceleration spike from the mocap while the puck keeps flying freely, ignored). Data in gaps,
at low speed or with a mostly invalid orientation is not used. Each wall impact gets a
`wall_impact` segment and each hit a `hit` segment (up to 0.3 s on each side), what is left
in between becomes `glide` segments. `hit` segments are for the review only: the fit skips
them (the model has no robot contact).

### review

Left: the segment list (click a row to go to it, `!` marks warnings), the label, the edit
buttons and the warnings of the selected segment. Middle: speed, position and yaw over time
with the segments, the gaps in the data (dark), the events (blue: wall impact, red: hit, grey:
flight) and the time cursor (red line). Right: the table with the walls, the selected segment
and the puck at the cursor time with its last 0.5 s.

| input | action |
|---|---|
| mouse wheel, right drag | zoom (the time plots stay aligned); left drag: pan; double click: fit |
| click on a time plot | move the cursor there, which selects the segment there |
| drag the red line, slider (bottom) | move the cursor; when zoomed in, the view follows it with the same zoom |
| drag an edge of the selected segment | change its start / end (stops at the neighbours) |
| `g` / `w` / `h` | label glide / wall_impact / hit (also relabels the selected segment) |
| `i` | new segment at the cursor (0.5 s, or up to the next segment) |
| `d`, `delete` | delete the selected segment |
| `n` / `b` | next / previous segment, zoomed |
| `a` | whole recording |
| left / right | move the cursor by 0.02 s (shift: 0.2 s) |
| `u`, `ctrl+z` | undo |
| `s`, `ctrl+s` | save |
| `q`, window close | quit (asks when there are unsaved changes) |

### fit

Output-error fit (`scipy.optimize.least_squares`, robust loss): every segment is simulated
from its own initial state (6 unknowns per segment) and compared with the measured position,
yaw and, with the EKF state, velocity and yaw rate (except right after contacts, see above);
all segments share the model parameters and the wall offsets. The initial states are
fitted first with the model fixed, then everything together. `results.yaml` has the
parameters with their 1-sigma, the walls, and the error and fitted initial state per segment.

### plot

One window with three tabs ([viewer.py](puck_id/ui/viewer.py)); `--save` writes the same views as PNGs
(matplotlib, no display needed).

- **segments**: per segment, measured (dots) and model simulated from the fitted initial
  state (red) for x, y, vx, vy, yaw, yaw rate, the position and yaw errors and the path on the
  table. `n` / `b` or the list change segment, `h` (or the checkbox) adds predictions (blue)
  started every 0.05 s from the measured state, i.e. what an online predictor (the MPC) would get.
- **timeline**: ground truth vs model over the whole recording: the fitted model (red, every
  segment simulated from its fitted initial state) and those predictions over 0.5 s (blue), the
  error of both, the segments, hits and wall impacts. The slider moves the view.
- **summary**: restitution of every impact against its position on the wall, the tangential
  impact law against every impact, glide accelerations, spin decay, prediction error against
  the horizon, error per segment.

In every plot: mouse wheel / right drag zoom, left drag pans, double click fits, a click on a
legend entry hides that series.

The measured state of a prediction is the last EKF state (`source: state`) or, for the raw
pose, line fits over the last 0.06 s; predictions starting within 0.07 s after a contact are
skipped. On the first recording the EKF velocity is noisier than such a line fit of the raw
pose (prediction error at 0.5 s: ~20 mm RMS from the EKF state, ~11 mm from the line fit).

## Model

State `(x, y, yaw, vx, vy, w)` in the table frame. Equations in [model.py](puck_id/model.py).

**Free flight**: `dv/dt = g - c_v v` and `dw/dt = -c_w w - c_wc sign(w)`. `g = (g_x, g_y)` is
the table tilt: on the first recording every glide had about -0.015 m/s^2 along the table
whatever its direction, a tilt of ~0.1 deg. Both have closed forms, the wall contacts are
solved exactly. A Coulomb drag on the linear motion was tried and dropped: on the data it was
not separable from `c_v` (its estimate was negative).

**Wall impact** (Walton model, O. R. Walton, *Numerical simulation of inclined chute flows of
monodisperse, inelastic, frictional spheres*, Mechanics of Materials 16, 1993, in 2D): normal
restitution `e_n`, a Coulomb friction impulse (`mu`) that can at most stop the slip of the
contact point, and a tangential restitution `e_t` returning a fraction of it. With the slip
`u_t = v_t - r w`:

```
v_n' = -e_n v_n
u_t' = u_t - sign(u_t) (1 + e_t) min(|u_t|, mu (1 + e_n) |v_n| (1 + kappa) / kappa)
```

so `u_t' = -e_t u_t` when the contact sticks (small `|u_t| / |v_n|`) and the Coulomb limit when
it slides. The change of `u_t` is split between `v_t` and `w` by `kappa = I / (m r^2)` (0.5 for a
disk); the masses cancel. The summary plot shows this curve against the measured impacts. With
`e_t = 0` this is the Box2D contact. `fit` fits `e_n`, `mu`, `e_t` together with the free flight;
`walls` (below) fits them by regime from the impacts alone, which is what the simulators use.

When the tilt pushes the puck against a wall, bounces slower than 5 mm/s become sliding along
the wall.

| parameter | unit | meaning |
|---|---|---|
| `c_v` | 1/s | linear viscous drag |
| `g_x`, `g_y` | m/s^2 | table tilt |
| `c_w`, `c_wc` | 1/s, rad/s^2 | spin viscous and Coulomb drag |
| `e_n` | - | normal restitution |
| `mu` | - | wall friction |
| `e_t` | - | tangential restitution |

`puck.radius` and `puck.kappa` in the config are not fitted.

## Using the results in the simulators

Both simulators model less than this:

- **python-sim** (`python-sim/config/config.json`): `table.friction` is the viscous drag of
  `vel *= 1 - friction dt`, i.e. `c_v`. `shot_mpc.restitution` is `e_n`. No tilt, no spin, no
  wall friction.
- **C++ simulator** (`src/simulator_node.cpp`, Box2D): puck `linearDamping` ~ `c_v`,
  `angularDamping` ~ `c_w`, `restitution` ~ `e_n`, `friction` ~ `mu`. Hardcoded at the moment
  (0.4, 0.5, 0.8, 0.02). No tilt, and Box2D has no tangential restitution.

## Tests

```bash
uv run pytest
```

`tests/test_model.py` checks the closed forms against numerical integration and the impact law
(stick, slide, energy). `tests/test_pipeline.py` writes a synthetic bag with known parameters
with the EKF state and the raw pose (`uv run identify.py synth OUT` writes one too), runs segment
and fit on both sources and checks the parameters are recovered, and drives the review and plot
code headless. The synthetic EKF state has noise but no filter dynamics.

### Comparing the simulator's wall collision models

After `fit` (on the host), in the docker container (`./holohover shell`, workspace built):

```bash
ros2 run holohover_simulator impact_comparison.py /root/data/puck_id_...
```

replays every wall impact of `results.yaml` in the C++ simulator (box2d, elastic and walton, with the
coefficients of `holohover_simulator/config/`) and writes the measured and simulated pucks to the bag
`<bag>/impact_comparison/`. Open it in Foxglove with the layout `holohover_simulator/gui/impact_comparison.foxglove.json`.

## Impacts by contact regime

`identify.py walls` and `identify.py hits` give `e_n`, `mu` and `e_t` from the velocities and spins
measured just before and after each impact ([regimes.py](puck_id/impacts/regimes.py)). With the
slip `u_t` of the contact point, the normal impulse `P_n` and the tangential effective mass `M_t`,
an impact

- **sticks** when `M_t |u_t| <= mu P_n`: then `u_t' = -e_t u_t`, so `e_t` is a least squares fit of
  `u_t'` against `u_t` on these impacts (those with `|u_t|` below `regimes.*_min_slip` are left out,
  their ratio is noise);
- **slides** otherwise: then `|P_t| = (1 + e_t) mu P_n`, so `mu` is the median of `|P_t| / P_n` on
  these impacts, divided by `1 + e_t`.

The split uses the measured `P_n` and depends on `mu`, so both are iterated to a fixed point. `e_n`
is the mean of the per-impact `-u_n' / u_n`. The +- are bootstraps over the impacts. A joint least
squares of all three on all impacts is not used: the sticking impacts pull `mu` towards the
stick/slide boundary, and `mu` and `e_t` trade off against each other.

### Wall impacts

`identify.py walls BAG [BAG ...]` ([walls.py](puck_id/impacts/walls.py)) reads `segments.yaml` of each
bag (run `segment` and `review` first) and uses the wall events inside reviewed `wall_impact`
segments. The wall does not move: `u_t = v_t - r w`, `M_t = m kappa / (1 + kappa)`. Several bags are
fitted together; the result goes to `walls.yaml` next to the bag (or in the bags' common folder),
with the regime of every impact.

### Puck-robot impacts

`identify.py hits BAG [BAG ...]` ([robot_hits.py](puck_id/impacts/robot_hits.py)) measures every
puck-robot contact from the raw poses of both bodies (`topics.pose` and `robot_hits.robot_topic`,
e.g. `/h3/pose`) and fits the two-body version of the law by regime, with the weighed masses
`puck.mass` and `robot_hits.robot.mass`. The result goes to `hits.yaml` and `hits.png` next to the
bag (or in the bags' common folder). No segmentation or review step.

- Contacts: close approaches of the two centres. Line fits of the puck before/after give its velocities and
  the impact time; the robot is fitted with a line before (held still) and a parabola after (its controller
  pulls it back). Hits with unclean fits (hand, double contact, mocap), lines that do not meet, a wrong
  centre distance or no yaw rate are listed as rejected.
- The two-body law: `u_t = (v_p - v_r).t - r_p w_p - r_r w_r` and
  `1/M_t = 1/m_p + 1/m_r + r_p^2/I_p + r_r^2/I_r`. For an infinitely heavy robot it is the wall law.
- Per hit it also reports the mass ratio from the normal momentum: a check of the weighed masses.
- Record with the robot held by its LQR (`air_hockey_real.launch.py experiment:=collision_id_real.yaml
  record:=true`), robot yaw fixed, puck shot at different offsets from the robot centre (impact angles).

### Results (2026-12-17)

| | impacts (stick / slide) | `e_n` | `mu` | `e_t` |
|---|---|---|---|---|
| walls, `docker/data/collisions-puck/2026112*_angle*` | 83 (39 / 44) | 0.898 +- 0.004 | 0.071 +- 0.003 | 0.36 +- 0.03 |
| robot, `docker/data/collisions-robot-puck/0{05,06,09,10,11,12}_*` | 235 (113 / 122) | 0.730 +- 0.003 | 0.082 +- 0.005 | -0.03 +- 0.03 (0) |

The robot bags record the puck on `/puck/pose`: run them with
`--config config/id_robot_hits.yaml`.
