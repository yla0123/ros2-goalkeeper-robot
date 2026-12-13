"""Launch Gazebo, collect shot telemetry, and persist evaluation results."""

import argparse
from collections import Counter, deque
import csv
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
from tempfile import mkdtemp
import time

from geometry_msgs.msg import PoseStamped
from goalkeeper_evaluation.scoring import score_shot, SCORING_WINDOW_NS
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

SHOT_COUNT = 100
STARTUP_TIMEOUT_S = 90.0
PROGRESS_TIMEOUT_S = 90.0
DELIVERY_GRACE_NS = 150_000_000
SHOT_INFO_TOPIC = '/goalkeeper_evaluation/shot_info'
START_SERVICE = '/goalkeeper_evaluation/start'


def evaluation_seed(text):
    try:
        seed = int(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError('the seed must be an integer') from exc
    if not 0 <= seed < 2**63:
        raise argparse.ArgumentTypeError('the seed must be a nonnegative 64-bit integer')
    if seed in (42, 43):
        raise argparse.ArgumentTypeError('seeds 42 and 43 were used for GRU training data')
    return seed


def add_run_arguments(parser):
    parser.add_argument('--seed', type=evaluation_seed, required=True, help='Penalty shooter seed')
    parser.add_argument('--output-dir', type=Path, default=Path('evaluation_results'),
                        help='Directory for per-run CSV, summary, and launch logs')
    parser.add_argument('--gui', action='store_true', help='Open the Gazebo GUI')


@dataclass(frozen=True)
class Shot:
    """The sampled penalty and the simulation time of its kick."""

    shot_id: int
    kick_time_ns: int
    target_x: float
    target_y: float
    target_z: float
    flight_time: float
    curve_accel: float

    @classmethod
    def parse(cls, payload):
        data = json.loads(payload)
        shot_id, kick_time_ns = data['shot_id'], data['kick_time_ns']
        if type(shot_id) is not int or shot_id <= 0:
            raise ValueError('expected a positive integer shot_id')
        if type(kick_time_ns) is not int or kick_time_ns < 0:
            raise ValueError('expected simulation time in kick_time_ns')
        values = [float(data[name]) for name in (
            'target_x', 'target_y', 'target_z', 'flight_time', 'curve_accel',
        )]
        if not all(math.isfinite(value) for value in values) or values[3] <= 0.0:
            raise ValueError('expected finite shot parameters and a positive flight time')
        return cls(shot_id, kick_time_ns, *values)


class Recorder(Node):
    """Associate the sampled shots with Gazebo's ball poses."""

    def __init__(self, mode):
        super().__init__('evaluation_recorder')
        self.mode = mode
        self.clock_ns = 0
        self.samples = deque(maxlen=3000)
        self.pending = deque()
        self.last_shot = None
        self.problem = None
        self.has_joints = False
        self.has_depth = False
        self.start = self.create_client(Trigger, START_SERVICE)
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        # A reliable queue matches the Gazebo bridge and retains poses during callback bursts.
        self.create_subscription(PoseStamped, '/model/soccer_ball/pose', self._pose, 100)
        self.create_subscription(
            JointState, '/joint_states', self._joint_state, qos_profile_sensor_data,
        )
        self.create_subscription(String, SHOT_INFO_TOPIC, self._shot, 10)
        if mode != 'oracle':
            self.create_subscription(
                Image, '/goalkeeper/camera/depth_image', self._depth, qos_profile_sensor_data,
            )

    def _on_clock(self, msg):
        now_ns = msg.clock.sec * 10**9 + msg.clock.nanosec
        if self.last_shot is not None and now_ns < self.clock_ns:
            self.problem = 'Gazebo reset the simulation clock during evaluation'
        self.clock_ns = now_ns

    def _pose(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        position = msg.pose.position
        point = (position.x, position.y, position.z)
        if stamp == 0:
            stamp = self.clock_ns
        if stamp > 0 and all(math.isfinite(value) for value in point):
            self.samples.append((stamp, *point))

    def _joint_state(self, msg):
        self.has_joints |= {'slide_joint', 'tilt_joint'} <= set(msg.name[:len(msg.position)])

    def _depth(self, msg):
        self.has_depth |= msg.width > 0 and msg.height > 0 and bool(msg.data)

    def _shot(self, msg):
        if self.problem:
            return
        try:
            shot = Shot.parse(msg.data)
        except (KeyError, TypeError, ValueError) as exc:
            self.problem = f'Invalid evaluation shot telemetry: {exc}'
            return
        if shot == self.last_shot:
            return
        expected = 1 if self.last_shot is None else self.last_shot.shot_id + 1
        if shot.shot_id != expected or expected > SHOT_COUNT:
            self.problem = f'Expected shot {expected}/{SHOT_COUNT}, received shot {shot.shot_id}'
            return
        if self.last_shot is not None and shot.kick_time_ns <= self.last_shot.kick_time_ns:
            self.problem = f'Kick timestamp did not advance for shot {shot.shot_id}'
            return
        self.last_shot = shot
        self.pending.append(shot)

    def ready(self):
        if not (self.clock_ns and self.samples and self.has_joints):
            return False
        if not self.start.service_is_ready():
            return False
        controller = 'rl_control' if self.mode == 'rl' else 'goalkeeper_control'
        trajectory = '/model/goalkeeper_robot/joint_trajectory'
        publishers = self.get_publishers_info_by_topic(trajectory)
        if not (any(info.node_name == controller for info in publishers)
                and self.get_subscriptions_info_by_topic(trajectory)):
            return False
        if self.mode == 'oracle':
            return True
        planner = 'rl_policy' if self.mode == 'rl' else 'planner'
        subscribers = self.get_subscriptions_info_by_topic('/goalkeeper/shot_info')
        return self.has_depth and any(info.node_name == planner for info in subscribers)

    def results(self, *, flush_pending=False):
        while self.pending:
            shot = self.pending[0]
            end_ns = shot.kick_time_ns + SCORING_WINDOW_NS + DELIVERY_GRACE_NS
            if not flush_pending and self.clock_ns < end_ns:
                return
            self.pending.popleft()
            yield {**asdict(shot), **score_shot(self.samples, shot.kick_time_ns, shot.flight_time)}


def spin_until(recorder, process, predicate, deadline, description):
    while time.monotonic() < deadline:
        if recorder.problem:
            raise RuntimeError(recorder.problem)
        if process.poll() is not None:
            raise RuntimeError(f'Simulation exited before evaluation finished (status '
                               f'{process.returncode}). See launch.log.')
        if predicate():
            return
        rclpy.spin_once(recorder, timeout_sec=0.1)
    raise RuntimeError(f'Timed out {description}. See launch.log.')


def start_shooter(recorder, process):
    deadline = time.monotonic() + STARTUP_TIMEOUT_S
    spin_until(recorder, process, recorder.ready, deadline,
               'waiting for the simulator, shooter, and control nodes')
    while True:
        future = recorder.start.call_async(Trigger.Request())
        spin_until(recorder, process, future.done, deadline, 'waiting for the shooter to start')
        response = future.result()
        if response.success:
            return
        retry_at = time.monotonic() + 0.2
        spin_until(recorder, process, lambda: time.monotonic() >= retry_at, deadline,
                   f'starting the shooter ({response.message})')


def stop_simulation(process):
    if process is None or process.poll() is not None:
        return
    # Give ROS launch time to shut down its children before signaling its process group.
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=10)
        return
    except subprocess.TimeoutExpired:
        pass
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=5)
            return
        except subprocess.TimeoutExpired:
            pass


def launch_settings(args, mode, checkpoint, rl_control_mode, run_dir):
    domain = 30 + secrets.randbelow(70)
    child_env = os.environ.copy()
    child_env.update({
        'ROS_DOMAIN_ID': str(domain),
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
        'GZ_PARTITION': f'goalkeeper_eval_{secrets.token_hex(8)}',
        'ROS_LOG_DIR': str(run_dir / 'ros'),
        # The model comparison always uses camera observations.
        'GK_OBS_SOURCE': 'camera',
        'GK_DETECTOR': 'depth',
    })
    command = ['ros2', 'launch', 'goalkeeper_evaluation', 'evaluation.launch.py',
               f'mode:={mode}', f'random_seed:={args.seed}', f'shot_count:={SHOT_COUNT}',
               f'headless:={str(not args.gui).lower()}', f'control_mode:={rl_control_mode}']
    if checkpoint is not None:
        command.append(f'model_path:={checkpoint}')
    return domain, child_env, command


def run_evaluation(args, mode, checkpoint=None, rl_control_mode='hybrid'):
    checkpoint_hash = sha256(checkpoint.read_bytes()).hexdigest() if checkpoint else None
    output = args.output_dir.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    run_dir = Path(mkdtemp(prefix=f'{mode}-seed-{args.seed}-{stamp}-', dir=output))
    domain, child_env, command = launch_settings(args, mode, checkpoint, rl_control_mode, run_dir)
    print(f'Evaluation output: {run_dir}', flush=True)

    counts = Counter()
    process, recorder = None, None
    initialized = False
    error = None
    with (
        (run_dir / 'shots.csv').open('w', newline='') as csv_file,
        (run_dir / 'launch.log').open('wb') as log,
    ):
        empty_score = score_shot([], 0, 0.7)
        writer = csv.DictWriter(csv_file, fieldnames=[
            'seed', 'mode', *Shot.__dataclass_fields__, *empty_score,
        ])
        writer.writeheader()

        def record(row):
            writer.writerow({'seed': args.seed, 'mode': mode, **row})
            csv_file.flush()
            counts[row['outcome']] += 1
            print(f"Shot {row['shot_id']:3d}/{SHOT_COUNT} | {row['outcome']}", flush=True)

        try:
            for key in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_LOG_DIR'):
                os.environ[key] = child_env[key]
            rclpy.init(args=[], domain_id=domain)
            initialized = True
            recorder = Recorder(mode)
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True, env=child_env)
            start_shooter(recorder, process)
            while sum(counts.values()) < SHOT_COUNT:
                shot_count = sum(counts.values())

                def record_available():
                    for row in recorder.results():
                        record(row)
                    return sum(counts.values()) > shot_count

                deadline = time.monotonic() + PROGRESS_TIMEOUT_S
                spin_until(recorder, process, record_available, deadline,
                           f'waiting for shot {shot_count + 1} to finish')
        except (KeyboardInterrupt, ExternalShutdownException):
            error = 'Evaluation interrupted'
        except (OSError, RuntimeError, ValueError) as exc:
            error = str(exc)
        finally:
            if recorder is not None:
                for row in recorder.results(flush_pending=True):
                    record(row)
                recorder.destroy_node()
            if initialized:
                rclpy.try_shutdown()
            stop_simulation(process)

    scored = counts['goal'] + counts['saved']
    summary = {
        'mode': mode,
        'rl_control_mode': rl_control_mode if mode == 'rl' else None,
        'seed': args.seed,
        'checkpoint': str(checkpoint) if checkpoint else None,
        'checkpoint_sha256': checkpoint_hash,
        'requested_shots': SHOT_COUNT,
        'recorded_shots': sum(counts.values()),
        'scored_shots': scored,
        'goal': counts['goal'],
        'saved': counts['saved'],
        'unscored': counts['unscored'],
        'goal_rate': counts['goal'] / scored if scored else None,
        'complete': error is None and sum(counts.values()) == SHOT_COUNT,
        'error': error,
    }
    (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    if error:
        print(error, file=sys.stderr)
        return 1
    print(f"Goals: {counts['goal']}/{scored} scored shots. "
          f"Saved: {counts['saved']}. Unscored: {counts['unscored']}.")
    return 0
