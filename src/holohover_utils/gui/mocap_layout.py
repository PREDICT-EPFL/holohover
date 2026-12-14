"""
Writes the Foxglove layout gui/mocap_<name>.foxglove.json: the OptiTrack poses of the hovercraft and the puck in 3D
(position and full orientation), against their EKF states, to check that the motion capture, and so the EKF, make
sense. Foxglove topic paths cannot take a variable, so there is one layout per name.

    python3 mocap_layout.py h3

Inputs (optitrack_interface, every real launch): /optitrack/<name>_pose_raw_shifted and /optitrack/puck_pose_raw_shifted
(table frame: x, y as /<name>/pose, z above the table marker, orientation less the table's yaw), /<name>/state and
/puck/state (EKF), /optitrack/table_pose_raw and /free_markers (OptiTrack frame, put in the table frame here).

3D (perspective, frame world): the table at the table marker's height, each body as a disc with its full orientation
and its body axes (x red, y green, z blue), a stem down to the table plane ending in
its projection (white ring), a 1.5 s trail; the EKF state as a magenta
ring and heading line at the body's OptiTrack height; the unlabelled markers as grey dots.
Plots (/studio_script/mocap_check): height, roll and pitch, yaw OptiTrack and EKF, OptiTrack - EKF at each EKF state,
number of unlabelled markers.
"""

import json
import os
import sys

# experiments/air_hockey_real.yaml: experiment.table_center (optitrack_interface's table_center parameter)
TABLE_CENTER = (0.942, 0.504)

COMMON = """\
// Quaternions {x, y, z, w}; body axes in the table frame; roll, pitch, yaw [rad] as tf2's getRPY
type Q = { x: number; y: number; z: number; w: number };
type V = { x: number; y: number; z: number };
const rotate = (q: Q, v: V): V => {
  const { x, y, z, w } = q;
  return { x: (1 - 2 * (y * y + z * z)) * v.x + 2 * (x * y - w * z) * v.y + 2 * (x * z + w * y) * v.z,
           y: 2 * (x * y + w * z) * v.x + (1 - 2 * (x * x + z * z)) * v.y + 2 * (y * z - w * x) * v.z,
           z: 2 * (x * z - w * y) * v.x + 2 * (y * z + w * x) * v.y + (1 - 2 * (x * x + y * y)) * v.z };
};
const rpy = (q: Q) => {
  const { x, y, z, w } = q;
  return { roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
           pitch: Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
           yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) };
};
// A rigid body defined in Motive with its z axis down (roll near +-pi): q times a half turn about its x axis, the
// same body with z up and the same yaw, so that roll and pitch are the tilt
const upright = (q: Q): Q => rotate(q, { x: 0, y: 0, z: 1 }).z >= 0 ? q : { w: -q.x, x: q.w, y: q.z, z: -q.y };
const DEG = 180 / Math.PI;
"""

SCENE = """\
// Mocap 3D scene, frame "world" (table frame, origin at the centre, z up from the table marker's height): NAME and
// the puck from OptiTrack (disc with the full orientation, body axes x red, y green, z blue, stem to its
// projection on the table plane: white ring, 1.5 s trail), their EKF states (magenta ring and heading at the OptiTrack height: the EKF has no z), the
// unlabelled markers (grey dots), the table outline at the table marker's height.
import { Input } from "./types";
import { SceneUpdate, SceneEntity, LinePrimitive, CylinderPrimitive, SpherePrimitive, TextPrimitive, Color, Point3 }
  from "@foxglove/schemas";

type Time = { sec: number; nsec: number };

export const inputs = ["/optitrack/NAME_pose_raw_shifted", "/optitrack/puck_pose_raw_shifted", "/NAME/state",
                       "/puck/state", "/optitrack/table_pose_raw", "/free_markers"];
export const output = "/studio_script/mocap_3d";

COMMON
// shot_planner_config.yaml; TABLE_CENTER: optitrack_interface's table_center
const WIDTH = 2.225, HEIGHT = 1.123, GOAL_WIDTH = 0.34, TABLE_CENTER = [TCX, TCY];
const TRAIL = 1.5;  // [s]
// Overlay on the air hockey scene (layout 2_12.json): it draws the table, the bodies (EKF) and the puck's trail,
// so no table, EKF or trail here
const OVERLAY = OVERLAY_VALUE;
// The OptiTrack position projected on the table (white ring): just above the air hockey scene's EKF discs
const PLANE_Z = OVERLAY ? 0.035 : 0;

const identity = { x: 0, y: 0, z: 0, w: 1 };
const origin = { position: { x: 0, y: 0, z: 0 }, orientation: identity };
const rgba = (r: number, g: number, b: number, a = 1): Color => ({ r, g, b, a });
const pt = (x: number, y: number, z = 0): Point3 => ({ x, y, z });
const WALL = rgba(0.85, 0.85, 0.85), GOAL = rgba(1, 0.2, 0.2), EKF = rgba(1, 0.2, 1);
const AXES = [rgba(1, 0.2, 0.2), rgba(0.2, 1, 0.2), rgba(0.3, 0.5, 1)];

type Body = { name: string; radius: number; thickness: number; color: Color };
const BODIES: Record<string, Body> = {
  "/optitrack/NAME_pose_raw_shifted": { name: "NAME", radius: 0.07, thickness: 0.03, color: rgba(0.2, 0.6, 1, 0.6) },
  "/optitrack/puck_pose_raw_shifted": { name: "puck", radius: 0.035, thickness: 0.02, color: rgba(1, 0.85, 0.2, 0.6) },
};
const EKF_OF: Record<string, string> = { "/NAME/state": "NAME", "/puck/state": "puck" };

function line(points: Point3[], color: Color, thickness = 0.004): LinePrimitive {
  return { type: 0, pose: origin, thickness, scale_invariant: false, points, color, colors: [], indices: [] };
}

function text(p: Point3, s: string, color: Color): TextPrimitive {
  return { pose: { position: p, orientation: identity }, billboard: true, font_size: 12, scale_invariant: true,
           color, text: s };
}

function entity(timestamp: Time, id: string, parts: Partial<SceneEntity>): SceneEntity {
  return { timestamp, frame_id: "world", id, lifetime: { sec: 0, nsec: 0 }, frame_locked: false, metadata: [],
           arrows: [], cubes: [], spheres: [], cylinders: [], lines: [], triangles: [], texts: [], models: [], ...parts };
}

function circle(x: number, y: number, z: number, r: number): Point3[] {
  return Array.from({ length: 33 }, (_, i) => pt(x + r * Math.cos(i * Math.PI / 16), y + r * Math.sin(i * Math.PI / 16), z));
}

function table(ts: Time): SceneEntity {
  const x = WIDTH / 2, y = HEIGHT / 2, g = GOAL_WIDTH / 2;
  return entity(ts, "table", { lines: [
    line([pt(-x, -y), pt(x, -y), pt(x, y), pt(-x, y), pt(-x, -y)], WALL, 0.008),
    line([pt(0, -y), pt(0, y)], rgba(0.85, 0.85, 0.85, 0.4)),
    line([pt(-x, -g), pt(-x, g)], GOAL, 0.02),
    line([pt(x, -g), pt(x, g)], GOAL, 0.02),
    line([pt(0, 0), pt(0.15, 0)], AXES[0], 0.006), line([pt(0, 0), pt(0, 0.15)], AXES[1], 0.006),
    line([pt(0, 0), pt(0, 0, 0.15)], AXES[2], 0.006),
  ], texts: [text(pt(-x, -y - 0.06), "table outline at the table marker's height (z = 0)", WALL)] });
}

// Latest OptiTrack pose and trail of each body, by name
const pose: Record<string, { p: V; q: Q }> = {};
const trail: Record<string, { t: number; p: Point3 }[]> = {};
let tablePose: { p: V; yaw: number } | undefined;

function mocap(ts: Time, body: Body, p: V, q: Q): SceneEntity[] {
  pose[body.name] = { p, q };
  const t = ts.sec + ts.nsec * 1e-9, tr = trail[body.name] || (trail[body.name] = []);
  tr.push({ t, p: pt(p.x, p.y, p.z) });
  while (tr.length > 0 && (tr[0]!.t < t - TRAIL || tr[0]!.t > t)) tr.shift();  // the age, and a seek back
  const L = 2 * body.radius;
  const axes = [{ x: L, y: 0, z: 0 }, { x: 0, y: L, z: 0 }, { x: 0, y: 0, z: L }].map((a, i) => {
    const d = rotate(q, a);
    return line([pt(p.x, p.y, p.z), pt(p.x + d.x, p.y + d.y, p.z + d.z)], AXES[i]!, 0.006);
  });
  const disc: CylinderPrimitive = { pose: { position: p, orientation: q },
    size: { x: 2 * body.radius, y: 2 * body.radius, z: body.thickness }, bottom_scale: 1, top_scale: 1, color: body.color };
  return [entity(ts, `${body.name} mocap`, {
    cylinders: [disc],
    lines: [...axes, line([pt(p.x, p.y, PLANE_Z), pt(p.x, p.y, p.z)], rgba(1, 1, 1, 0.5), 0.002),
            line(circle(p.x, p.y, PLANE_Z, body.radius), rgba(1, 1, 1, 0.9), 0.004),
            ...(OVERLAY ? [] : [line(tr.map((s) => s.p), { ...body.color, a: 0.9 }, 0.003)])],
  })];
}

function ekf(ts: Time, name: string, s: { x: number; y: number; yaw: number }, radius: number): SceneEntity[] {
  const z = pose[name]?.p.z ?? 0;
  return [entity(ts, `${name} EKF`, { lines: [
    line(circle(s.x, s.y, z, radius), EKF, 0.004),
    line([pt(s.x, s.y, z), pt(s.x + 1.5 * radius * Math.cos(s.yaw), s.y + 1.5 * radius * Math.sin(s.yaw), z)], EKF, 0.006),
  ] })];
}

export default function script(
  event: Input<"/optitrack/NAME_pose_raw_shifted"> | Input<"/optitrack/puck_pose_raw_shifted"> | Input<"/NAME/state">
         | Input<"/puck/state"> | Input<"/optitrack/table_pose_raw"> | Input<"/free_markers">,
): SceneUpdate | undefined {
  const ts = event.receiveTime;
  if (event.topic === "/optitrack/table_pose_raw") {
    const p = event.message.pose.position;
    tablePose = { p, yaw: rpy(event.message.pose.orientation).yaw };
    return undefined;
  }
  if (event.topic === "/free_markers") {
    if (!tablePose) return undefined;
    // optitrack_interface's to_table_frame, z above the table marker
    const T = tablePose, c = Math.cos(T.yaw), s = Math.sin(T.yaw);
    const spheres: SpherePrimitive[] = event.message.points.map((m) => {
      const dx = m.x - T.p.x, dy = m.y - T.p.y;
      return { pose: { position: pt(c * dx + s * dy - TABLE_CENTER[0]!, -s * dx + c * dy - TABLE_CENTER[1]!, m.z - T.p.z),
                       orientation: identity }, size: { x: 0.014, y: 0.014, z: 0.014 }, color: rgba(0.7, 0.7, 0.7, 0.8) };
    });
    return { deletions: [], entities: [entity(ts, "free markers", { spheres })] };
  }
  if (event.topic === "/NAME/state" || event.topic === "/puck/state") {
    const name = EKF_OF[event.topic]!;
    if (OVERLAY) return undefined;
    return { deletions: [], entities: ekf(ts, name, event.message.state_msg, name === "puck" ? 0.035 : 0.07) };
  }
  const body = BODIES[event.topic]!, m = event.message.pose;
  return { deletions: [], entities: [...(OVERLAY ? [] : [table(ts)]), ...mocap(ts, body, m.position, m.orientation)] };
}
"""

CHECK = """\
// The numbers behind the mocap 3D scene, for the plots: per body (NAME as robot_, the puck as puck_) its OptiTrack
// height and tilt (roll, pitch of the body with its z axis up), OptiTrack and EKF yaw, and at each EKF state the
// EKF less the latest OptiTrack pose (the measurement the EKF has just used); the number of unlabelled markers.
import { Input } from "./types";

export const inputs = ["/optitrack/NAME_pose_raw_shifted", "/optitrack/puck_pose_raw_shifted", "/NAME/state",
                       "/puck/state", "/free_markers"];
export const output = "/studio_script/mocap_check";

COMMON
type Check = {
  robot_z_mm: number; robot_roll_deg: number; robot_pitch_deg: number; robot_flipped: number;
  robot_yaw_mocap_deg: number; robot_yaw_ekf_deg: number;
  robot_ekf_err_x_mm: number; robot_ekf_err_y_mm: number; robot_ekf_err_mm: number; robot_ekf_err_yaw_deg: number;
  puck_z_mm: number; puck_roll_deg: number; puck_pitch_deg: number; puck_flipped: number;
  puck_yaw_mocap_deg: number; puck_yaw_ekf_deg: number;
  puck_ekf_err_x_mm: number; puck_ekf_err_y_mm: number; puck_ekf_err_mm: number; puck_ekf_err_yaw_deg: number;
  free_markers: number;
};

const c: Check = {
  robot_z_mm: NaN, robot_roll_deg: NaN, robot_pitch_deg: NaN, robot_flipped: NaN, robot_yaw_mocap_deg: NaN,
  robot_yaw_ekf_deg: NaN, robot_ekf_err_x_mm: NaN, robot_ekf_err_y_mm: NaN, robot_ekf_err_mm: NaN,
  robot_ekf_err_yaw_deg: NaN,
  puck_z_mm: NaN, puck_roll_deg: NaN, puck_pitch_deg: NaN, puck_flipped: NaN, puck_yaw_mocap_deg: NaN,
  puck_yaw_ekf_deg: NaN, puck_ekf_err_x_mm: NaN, puck_ekf_err_y_mm: NaN, puck_ekf_err_mm: NaN,
  puck_ekf_err_yaw_deg: NaN,
  free_markers: NaN,
};
const last: Record<string, { x: number; y: number; yaw: number }> = {};
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export default function script(
  event: Input<"/optitrack/NAME_pose_raw_shifted"> | Input<"/optitrack/puck_pose_raw_shifted"> | Input<"/NAME/state">
         | Input<"/puck/state"> | Input<"/free_markers">,
): Check {
  const k = event.topic.includes("puck") ? "puck" : "robot";
  const set = (field: string, v: number) => { (c as Record<string, number>)[`${k}_${field}`] = v; };
  if (event.topic === "/free_markers") {
    c.free_markers = event.message.points.length;
  } else if (event.topic === "/NAME/state" || event.topic === "/puck/state") {
    const s = event.message.state_msg, m = last[k];
    set("yaw_ekf_deg", s.yaw * DEG);
    if (m) {
      set("ekf_err_x_mm", (s.x - m.x) * 1000);
      set("ekf_err_y_mm", (s.y - m.y) * 1000);
      set("ekf_err_mm", Math.hypot(s.x - m.x, s.y - m.y) * 1000);
      set("ekf_err_yaw_deg", wrap(s.yaw - m.yaw) * DEG);
    }
  } else {
    const p = event.message.pose.position, q = event.message.pose.orientation, a = rpy(upright(q));
    last[k] = { x: p.x, y: p.y, yaw: a.yaw };
    set("z_mm", p.z * 1000);
    set("roll_deg", a.roll * DEG);
    set("pitch_deg", a.pitch * DEG);
    set("flipped", rotate(q, { x: 0, y: 0, z: 1 }).z < 0 ? 1 : 0);
    set("yaw_mocap_deg", a.yaw * DEG);
  }
  return { ...c };
}
"""


def plot(title, paths):
    return {"foxglovePanelTitle": title,
            "paths": [{"value": v, "enabled": True, "timestampMethod": "receiveTime", "label": label}
                      for label, v in paths],
            "showXAxisLabels": True, "showYAxisLabels": True, "showLegend": True, "legendDisplay": "floating",
            "showPlotValuesInLegend": True, "isSynced": True, "xAxisVal": "timestamp", "sidebarDimension": 240}


def fill(source, name, overlay=False):
    return (source.replace("COMMON", COMMON).replace("NAME", name).replace("OVERLAY_VALUE", str(overlay).lower())
            .replace("TCX", str(TABLE_CENTER[0])).replace("TCY", str(TABLE_CENTER[1])))


def scene(name, overlay=False):
    """The 3D scene script; overlay: over the air hockey scene, without the table, the EKF states and the trails."""
    return fill(SCENE, name, overlay)


def layout(name):
    k = "/studio_script/mocap_check"
    both = lambda field, unit="": [(f"{name}{unit}", f"{k}.robot_{field}"), (f"puck{unit}", f"{k}.puck_{field}")]
    config = {
        "3D!mocap": {
            "foxglovePanelTitle": f"OptiTrack in 3D: {name} (blue), puck (yellow), body axes x y z = red green blue; "
                                  "EKF (magenta); unlabelled markers (grey)",
            "cameraState": {"perspective": True, "distance": 2.8, "phi": 55, "thetaOffset": -30,
                            "targetOffset": [0, 0, 0], "target": [0, 0, 0], "targetOrientation": [0, 0, 0, 1],
                            "fovy": 45, "near": 0.01, "far": 100},
            "followMode": "follow-none", "followTf": "world",
            "scene": {"transforms": {"showLabel": False, "axisScale": 0.5}, "meshUpAxis": "z_up"},
            "transforms": {"frame:world": {"visible": False}},
            "topics": {"/studio_script/mocap_3d": {"visible": True}}, "layers": {}},
        "Plot!z": plot("Height above the table marker [mm] (OptiTrack)", both("z_mm")),
        "Plot!tilt": plot("Roll, pitch [deg] (OptiTrack, body z axis up)",
                          [(f"{name} roll", f"{k}.robot_roll_deg"), (f"{name} pitch", f"{k}.robot_pitch_deg"),
                           ("puck roll", f"{k}.puck_roll_deg"), ("puck pitch", f"{k}.puck_pitch_deg")]),
        "Plot!yaw": plot("Yaw [deg]: OptiTrack, EKF",
                         [(f"{name} OptiTrack", f"{k}.robot_yaw_mocap_deg"), (f"{name} EKF", f"{k}.robot_yaw_ekf_deg"),
                          ("puck OptiTrack", f"{k}.puck_yaw_mocap_deg"), ("puck EKF", f"{k}.puck_yaw_ekf_deg")]),
        "Plot!err_yaw": plot("EKF - OptiTrack yaw [deg] (latest pose at each EKF state)", both("ekf_err_yaw_deg")),
        "Plot!err_xy": plot("EKF - OptiTrack position [mm] (latest pose at each EKF state)",
                            [(f"{name} x", f"{k}.robot_ekf_err_x_mm"), (f"{name} y", f"{k}.robot_ekf_err_y_mm"),
                             ("puck x", f"{k}.puck_ekf_err_x_mm"), ("puck y", f"{k}.puck_ekf_err_y_mm")]),
        "Plot!free": plot("Unlabelled markers (/free_markers)", [("count", f"{k}.free_markers")]),
    }
    row = lambda a, b, p=50: {"direction": "row", "splitPercentage": p, "first": a, "second": b}
    col = lambda a, b, p=50: {"direction": "column", "splitPercentage": p, "first": a, "second": b}
    plots = col(row("Plot!z", "Plot!tilt"), col(row("Plot!yaw", "Plot!err_yaw"), row("Plot!err_xy", "Plot!free")), 33)
    config["Tab!main"] = {"activeTabIdx": 0, "tabs": [{"title": f"Mocap 3D {name}", "layout": row("3D!mocap", plots, 55)}]}
    return {"configById": config, "globalVariables": {},
            "userNodes": {"mocap-3d-scene": {"name": "mocap 3d scene", "sourceCode": scene(name)},
                          "mocap-check": {"name": "mocap check", "sourceCode": fill(CHECK, name)}},
            "playbackConfig": {"speed": 1}, "layout": "Tab!main"}


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    for name in sys.argv[1:]:
        path = os.path.join(here, f"mocap_{name}.foxglove.json")
        with open(path, "w") as f:
            json.dump(layout(name), f, indent=2)
        print(path)
