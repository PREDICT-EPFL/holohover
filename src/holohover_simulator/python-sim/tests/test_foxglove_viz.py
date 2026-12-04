"""Foxglove export: topics, timing, strict JSON and decodable protobuf in the written MCAP."""

import json

import numpy as np
import pytest
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from holohover_planner.shot_planner import Candidate, PlanSet
from viz.foxglove_viz import EPISODE_GAP, ComputeTimeline, McapWriter, write_mcap

N_STEPS, N_PLAN, N_FUTURE, N_SHOT = 21, 20, 60, 8
START_NS = 1_700_000_000_000_000_000
LABELS = ["direct", "L"]
PLAN_ROWS = (6, 12)  # rows with a PlanSet: the plans of steps 5 and 11

LOG = {
    "outcome": "goal", "t_goal": 0.105, "contacts": [0.075],
    "plan_history": [[0.05, "direct", 0.3], [0.06, "direct", 0.29], [0.1, "L", 0.2]],
    "updates": [{"t": 0.05, "outer": True, "chosen": "direct", "t_total": 0.012, "results": {
        "direct": {"valid": True, "cost": 1.0, "tf": 0.3, "t_wall": 0.010, "iters": 12, "cold": False},
        "L": {"valid": False, "cost": float("inf"), "tf": 0.4, "t_wall": 0.002,
              "iters": 50, "cold": True},
    }}],
}


def theta(k):
    return -2.0 + 0.2 * k  # crosses zero and both signs


def episode(config, shot=True):
    """A shot_mpc episode's data (or a dial one with shot=False) with known values."""
    n = N_STEPS
    states = np.zeros((n, 18))
    states[:, 0] = 1.8 - 0.01 * np.arange(n)
    states[:, 1] = 0.5
    states[:, 2] = [theta(k) for k in range(n)]
    states[:, 12:14] = [1.0, 0.5]
    modes = np.zeros(n, dtype=int)
    modes[5:] = 1
    scores = np.zeros((n, 2), dtype=int)
    scores[10:, 0] = 1
    data = {
        "states": states,
        "input_sequence": np.ones((n, 3)),
        "path_plans": np.zeros((n, N_PLAN, 9)),
        "tfs": np.linspace(0.5, 0.3, n),
        "modes": modes,
        "scores": scores,
        "future_trajs": np.zeros((n, N_FUTURE, 18)),
        "config": config,
    }
    if shot:
        robot = np.full((n, len(LABELS), N_PLAN + 1, 2), np.nan)
        robot[:, 0] = np.linspace([1.8, 0.5], [1.2, 0.5], N_PLAN + 1)
        data["candidates"] = {
            "labels": LABELS,
            "robot": robot,
            "shot": np.full((n, len(LABELS), N_SHOT, 2), np.nan),
            "score": np.tile([1.0, np.nan], (n, 1)),
            "valid": np.tile([True, False], (n, 1)),
            "chosen": np.where(modes == 1, 0, -1),
        }
        plans = np.full(n, None, dtype=object)
        for k in PLAN_ROWS:
            c = Candidate(label="direct", cost=1.5, t0=(k - 1) * 0.01, tf=0.3, states=np.ones((N_PLAN + 1, 4)),
                          acc=np.full((N_PLAN, 2), 0.5), impact_puck=np.array([0.1, 0.2]),
                          puck_velocity=np.array([-1.0, 0.0]))
            plans[k] = PlanSet(LABELS, [c, None], chosen=0)
        data["ros_plan"] = plans
    else:
        data["diffusion_trajs"] = np.zeros((n, 12, 5, N_PLAN, 2))
        data["diffusion_costs"] = np.zeros((n, 12, 5))
    return data


def read(path):
    with open(path, "rb") as f:
        reader = make_reader(f)
        messages = [(channel.topic, schema, message) for schema, channel, message in reader.iter_messages()]
        metadata = {m.name: m.metadata for m in reader.iter_metadata()}
    with open(path, "rb") as f:
        attachments = [a.name for a in make_reader(f).iter_attachments()]
    return messages, metadata, attachments


def protobuf_class(schema):
    """Message class from the FileDescriptorSet stored in the MCAP schema."""
    descriptor_pb2 = pytest.importorskip("google.protobuf.descriptor_pb2")
    from google.protobuf import descriptor_pool, message_factory

    pool = descriptor_pool.DescriptorPool()
    for file in descriptor_pb2.FileDescriptorSet.FromString(schema.data).file:
        pool.Add(file)
    return message_factory.GetMessageClass(pool.FindMessageTypeByName(schema.name))


def strict_json(data):
    def reject(constant):
        raise ValueError(f"non-standard JSON constant {constant}")

    return json.loads(data, parse_constant=reject)


@pytest.fixture(scope="module")
def shot_file(config, tmp_path_factory):
    path = tmp_path_factory.mktemp("mcap") / "shot.mcap"
    write_mcap(episode(config), path, log=LOG, metadata={"scenario": "test"}, start_ns=START_NS)
    return read(path)


def test_topics_and_counts(shot_file, config):
    messages, _, _ = shot_file
    count = {}
    for topic, _, _ in messages:
        count[topic] = count.get(topic, 0) + 1
    per_step = ["/tf", "/h0/state", "/robot2/state", "/puck/state", "/robot1/control", "/status",
                "/robot1/plan", "/puck/prediction", "/puck/trail", "/shot_mpc/scores",
                "/shot_mpc/candidates/direct", "/shot_mpc/candidates/L"]
    opponent = config["simulation"]["opponent"] != "none"
    if opponent:
        per_step.append("/robot2/prediction")
    assert {t: count.get(t) for t in per_step} == {t: N_STEPS for t in per_step}
    assert ("/robot2/prediction" in count) == opponent  # robot 2 out of the scene without an opponent
    assert count["/scene/table"] == count["/scene/bodies"] == count["/shot_mpc/solves"] == 1
    assert count["/h0/acc_ref"] == N_STEPS - 1 and count["/h0/plan"] == len(PLAN_ROWS)
    # mode DEF->ATT, goal, contact, plans direct and L, outcome
    assert count["/events"] == 6
    compute = [f"/shot_mpc/compute/{row}" for row in ("selector", *LABELS)]
    assert {t: count.get(t) for t in compute} == {t: 2 for t in compute}  # busy, then idle
    assert set(count) == set(per_step) | set(compute) | {"/scene/table", "/scene/bodies", "/shot_mpc/solves",
                                                         "/events", "/h0/acc_ref", "/h0/plan"}


def test_compute_timeline():
    """Bars as wide as the wall time: parallel sequences start with the update, serial ones in turn, and
    a bar still running at the next one on its row is cut there. Failed solves and updates that solved
    nothing are marked. Older logs: outer or inner, warm or cold."""
    def update(t, kind, solves, t_wall, skip=None):
        """solves: label -> (wall time, start, valid)."""
        results = {name: {"t_wall": w, "cold": start != "warm", "start": start, "valid": valid}
                   for name, (w, start, valid) in solves.items()}
        return {"t": t, "outer": kind == "outer", "kind": kind, "parallel": len(solves) > 1, "skip": skip,
                "t_total": sum(w for w, _, _ in solves.values()), "t_wall": t_wall, "results": results}

    def rows(items):
        return [(round(t, 6), row, m.state, None if m.ms is None else round(m.ms, 6)) for t, row, m in items]

    timeline = ComputeTimeline()
    items = timeline.add(update(0.0, "outer", {"direct": (0.02, "warm", True), "L": (0.08, "cold", False)}, 0.085))
    items += timeline.add(update(0.05, "inner", {"direct": (0.004, "warm+cold", True)}, 0.005))
    items += timeline.flush(0.06)
    assert timeline.flush(0.08) == []  # L ends at 0.08: an update could still start then
    items += timeline.add(update(0.2, "outer", {}, 0.0001, skip="reach"))
    items += timeline.flush()
    assert rows(items) == [
        (0.0, "selector", "outer", 85.0), (0.0, "direct", "warm", 20.0), (0.0, "L", "cold fail", 80.0),
        (0.05, "selector", "inner", 5.0),  # the outer update was still running: no idle
        (0.02, "direct", "idle", None), (0.05, "direct", "warm+cold", 4.0),
        (0.054, "direct", "idle", None), (0.055, "selector", "idle", None),
        (0.2, "selector", "no shot (reach)", 0.1),
        (0.08, "L", "idle", None), (0.2001, "selector", "idle", None),
    ]

    old = {"t": 0.1, "outer": True, "t_total": 0.03,
           "results": {"direct": {"t_wall": 0.01, "cold": True, "valid": False},
                       "L": {"t_wall": 0.02, "cold": False, "valid": True}}}
    assert rows(ComputeTimeline().add(old)) == [
        (0.1, "selector", "outer", 30.0), (0.1, "direct", "cold fail", 10.0), (0.11, "L", "warm", 20.0)]
    assert rows(ComputeTimeline().add({"t": 0.3, "outer": True, "t_total": 0.0, "results": {}})) == [
        (0.3, "selector", "no shot", 0.0)]


def test_time_order_and_step(shot_file, config):
    messages, _, _ = shot_file
    times = [message.log_time for _, _, message in messages]
    assert times == sorted(times) and times[0] == START_NS
    tf_times = np.array([message.log_time for topic, _, message in messages if topic == "/tf"])
    assert np.allclose(np.diff(tf_times), 1e9 / config["simulation"]["hz"], atol=1)


def test_json_is_strict_and_non_finite_is_null(shot_file):
    messages, _, _ = shot_file
    decoded = {}
    for topic, schema, message in messages:
        if schema.encoding == "jsonschema":
            decoded.setdefault(topic, []).append(strict_json(message.data))
    solve = decoded["/shot_mpc/solves"][0]
    assert solve["results"]["L"]["cost"] is None
    assert solve["t_total_ms"] == pytest.approx(12.0)
    assert decoded["/shot_mpc/scores"][-1] == {"t": pytest.approx(0.2), "chosen": "direct",
                                               "scores": {"direct": 1.0, "L": None},
                                               "valid": {"direct": True, "L": False}}
    status = decoded["/status"]
    assert status[0]["mode_name"] == "DEF" and status[0]["time_to_impact"] is None
    assert status[5]["mode_name"] == "ATT" and status[10]["goals_robot1"] == 1


def test_ros_topics_decode_in_the_table_frame(config, tmp_path):
    """/h0/state, /puck/state, /h0/acc_ref and /h0/plan decode as the ROS nodes' messages, table frame."""
    path = tmp_path / "shot.mcap"
    write_mcap(episode(config), path, start_ns=START_NS)
    decoded = {}
    with open(path, "rb") as f:
        for schema, channel, message, msg in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
                topics=["/h0/state", "/puck/state", "/h0/acc_ref", "/h0/plan"]):
            assert schema.encoding == "ros2msg" and channel.message_encoding == "cdr"
            decoded.setdefault(channel.topic, []).append((message.log_time, msg))
    cx, cy = 0.5 * config["table"]["width"], 0.5 * config["table"]["height"]
    h0 = [m.state_msg for _, m in decoded["/h0/state"]]
    assert [s.x for s in h0] == pytest.approx([1.8 - 0.01 * k - cx for k in range(N_STEPS)])
    assert [s.yaw for s in h0] == pytest.approx([theta(k) for k in range(N_STEPS)])
    assert decoded["/puck/state"][0][1].state_msg.x == pytest.approx(1.0 - cx)
    assert decoded["/puck/state"][0][1].state_msg.y == pytest.approx(0.5 - cy)
    m = config["robot"]["mass"]
    acc = decoded["/h0/acc_ref"][0][1].accel
    assert (acc.linear.x, acc.angular.z) == pytest.approx((1.0 / m, 1.0 / (0.5 * m * config["robot"]["radius"] ** 2)))
    (t_plan, plan), _ = decoded["/h0/plan"]
    assert t_plan == START_NS + 5 * 10**7 and plan.chosen == 0 and plan.label == "direct"
    assert [c.label for c in plan.candidates] == LABELS and len(plan.candidates[1].states) == 0
    c = plan.candidates[0]
    assert c.t0.sec * 10**9 + c.t0.nanosec == t_plan and len(c.states) == N_PLAN + 1 and c.acc_x[0] == 0.5


def test_tf_decodes_with_yaw_from_theta(shot_file, config):
    """Decode /tf with the protobuf schema stored in the file, as the Foxglove app does.
    Robot 1's frame faces the goal it attacks (x = 0): yaw theta + pi; the others use theta."""
    messages, _, _ = shot_file
    tf = [(schema, message) for topic, schema, message in messages if topic == "/tf"]
    schema = tf[0][0]
    assert schema.name == "foxglove.FrameTransforms" and schema.encoding == "protobuf"
    cls = protobuf_class(schema)

    for k, (_, message) in enumerate(tf):
        transforms = {t.child_frame_id: t for t in cls.FromString(message.data).transforms}
        assert set(transforms) == {"sim", "robot1", "robot2", "puck"}
        sim = transforms["sim"]  # the simulator's frame, in the table frame "world"
        assert sim.parent_frame_id == "world" and sim.translation.x == pytest.approx(-0.5 * config["table"]["width"])
        r1 = transforms["robot1"]
        assert r1.parent_frame_id == "sim"
        assert r1.translation.x == pytest.approx(1.8 - 0.01 * k)
        yaw = theta(k) + np.pi
        assert (r1.rotation.z, r1.rotation.w) == pytest.approx((np.sin(yaw / 2), np.cos(yaw / 2)))
        assert r1.timestamp.seconds * 10**9 + r1.timestamp.nanos == message.log_time
        for body in ("robot2", "puck"):  # theta = 0 in the synthetic data: identity rotation
            rotation = transforms[body].rotation
            assert (rotation.z, rotation.w) == pytest.approx((0.0, 1.0))


def test_lines_well_above_table_and_candidates_drawn(shot_file):
    """Lines 3 mm above the table surface were hidden under it in the web app: keep a clear gap.
    A candidate gets one line per finite path (robot, shot); an unsolved one only its label."""
    messages, _, _ = shot_file
    scenes = [(topic, schema, message) for topic, schema, message in messages if schema.name == "foxglove.SceneUpdate"]
    cls = protobuf_class(scenes[0][1])
    entities = [(topic, entity) for topic, _, message in scenes for entity in cls.FromString(message.data).entities]
    surface = next(entity for topic, entity in entities if topic == "/scene/table").cubes[0]
    table_top = surface.pose.position.z + surface.size.z / 2

    lines_per_topic = {}
    for topic, entity in entities:
        for line in entity.lines:
            assert min(point.z for point in line.points) >= table_top + 0.01 - 1e-9, topic
        lines_per_topic.setdefault(topic, []).append(len(entity.lines))
    assert set(lines_per_topic["/shot_mpc/candidates/direct"]) == {1}  # robot path; shot is NaN in the data
    assert set(lines_per_topic["/shot_mpc/candidates/L"]) == {0}  # never valid


def test_table_cubes_opaque(shot_file):
    """One transparent cube makes the app draw the whole table without depth, over the lines on it."""
    messages, _, _ = shot_file
    schema, message = next((schema, message) for topic, schema, message in messages if topic == "/scene/table")
    cubes = protobuf_class(schema).FromString(message.data).entities[0].cubes
    assert len(cubes) == 3 and all(cube.color.a == 1.0 for cube in cubes)


def test_metadata_and_attachments(shot_file):
    _, metadata, attachments = shot_file
    assert metadata["holohover"]["scenario"] == "test"
    assert metadata["holohover"]["steps"] == str(N_STEPS)
    assert attachments == ["config.json", "log.json"]


def test_dial_data(config, tmp_path):
    """DIAL episode: its samples, no shot-MPC topics; a log with only the outcome and contacts."""
    log = {"outcome": "miss", "t_goal": None, "contacts": [0.05]}
    messages, _, _ = read(write_mcap(episode(config, shot=False), tmp_path / "dial.mcap", log=log))
    count = {}
    for topic, _, _ in messages:
        count[topic] = count.get(topic, 0) + 1
    assert count["/dial/samples"] == N_STEPS
    assert not any(topic.startswith("/shot_mpc") or topic.startswith("/robot1/plan_") for topic in count)
    assert count["/events"] == 4  # mode DEF->ATT, goal, contact, outcome


def test_episodes_one_after_the_other(config, tmp_path):
    """evaluate --mcap: episodes in one file, each EPISODE_GAP after the last message of the one before,
    with its start marked and its log attached; the static scene and config once."""
    path = tmp_path / "eval.mcap"
    with McapWriter(path, metadata={"starts": "test"}, start_ns=START_NS) as writer:
        assert writer.add(episode(config), log=LOG, episode=3) == 0.0
        second = writer.add(episode(config), log=dict(LOG, outcome="miss"), episode=7)
    # The last message of the first episode is its last step (the compute bars end before)
    assert second == pytest.approx((N_STEPS - 1) / config["simulation"]["hz"] + EPISODE_GAP)
    messages, metadata, attachments = read(path)

    times = [message.log_time for _, _, message in messages]
    assert times == sorted(times)
    tf = [message.log_time for topic, _, message in messages if topic == "/tf"]
    assert len(tf) == 2 * N_STEPS and tf[N_STEPS] == START_NS + round(second * 1e9)
    episodes = [(message.log_time, strict_json(message.data)) for topic, _, message in messages
                if topic == "/episode"]
    assert [(ns, e["label"], e["contacts"]) for ns, e in episodes] == [
        (START_NS, "3 goal", 1), (tf[N_STEPS], "7 miss", 1)]
    count = {}
    for topic, _, _ in messages:
        count[topic] = count.get(topic, 0) + 1
    assert count["/scene/table"] == count["/scene/bodies"] == 1 and count["/shot_mpc/solves"] == 2
    assert count["/events"] == 2 * (6 + 1)

    assert attachments == ["config.json", "log_ep003.json", "log_ep007.json"]
    assert metadata["holohover"]["episodes"] == "3 7" and metadata["holohover"]["steps"] == str(2 * N_STEPS)
    assert metadata["holohover"]["starts"] == "test"

    unused = McapWriter(tmp_path / "none.mcap")
    unused.close()
    assert not unused.path.exists()  # created at the first episode
