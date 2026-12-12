#!/usr/bin/env python3
"""Shared sensor console and bounded probe; Rust owns the only chassis tty."""
import argparse
import base64
import collections
import copy
import fcntl
import functools
import gc
import hashlib
import hmac
import ipaddress
import io
import json
import math
import os
from pathlib import Path
import secrets
import select
import shutil
import signal
import socket
import socketserver
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit
import zipfile
from autonomy_live import (HEARTBEAT_S, QUALITY_CONFIRM_S, QUALITY_RECOVERY_STABLE_S, COAST_MAX_S, COAST_TIME_MARGIN_S, FRONT_BOUNDARY_LOSS_S, CONTROL_AGE_LIMIT_S, AUTO_CONTROL_HEALTH_S, QualityLatch, QualityRecovery, CorridorSteering, JunctionStop, RearLaunch, ApproachRamp,
                           FRONT_MAX_UNKNOWN, ClearanceReuse, corridor_walls, front_gap_evidence, probe_clearance,
                           probe_parameters)
from coast_motion import COAST_MIN_VALID_POINTS, CoastMotionWorker
from steer_calibration import NEUTRAL, SteerOutput
from stop_goal import FinalStopGoal, StopGoalConsumer, StopGoalContract, StopGoalError, read_local_json
from turn_motion import TurnMotion, parse_trial_goal, validate_initial_presteer_pwm, SERVO_MIN, SERVO_MAX, TRIAL_MOTOR, MAX_DRIVE_S, MAX_PRESTEER_S, STEERING_ALLOWANCE_S, SCAN_AGE_S, _valid_candidate, _number
from maneuver_sequence import (ManeuverSequence, PRESTEER_MAX_S as MANEUVER_PRESTEER_MAX_S, LANE_WALL_PLAY_PWM,
                               FIRST_LOOP_STEER_GAIN,
                               DEFAULT_INITIAL_PWM, RIGHT_EXIT_MIN_PWM, validate_maneuver_initial_pwm,
                               DRIVE_MOTORS, ROUTE_SLOW_MOTOR, START_LAUNCH_MOTOR, LIGHT_LAUNCH_MOTOR, LANE_BRAKE_MOTOR, STRAIGHT_MOTOR,
                               POST_PASS_STAGES, ROUTE_MAX_DRIVE_S,
                               OPEN_STAGES)
from route_engine import RouteEngine, RustManeuverSequence

# Either controller of a maneuver session: the Python sequence or, with
# --route-engine, its Rust port behind the same interface (round 96).
MANEUVER_TYPES = (ManeuverSequence, RustManeuverSequence)

ROOT = Path(__file__).resolve().parent
COMPACT_TARGET_TRIAL_SCOPE = 'first_lidar_compact_target_orbit_entry'
CONTROL_LOOP_LIMIT_S = .08
MANEUVER_CONTROL_LOOP_LIMIT_S = .12
# User-authorized manual endpoints; autonomous candidate limits stay separate.
MANUAL_SERVO_MIN = 1200
MANUAL_SERVO_MAX = 1800


# Autonomy control loop pacing (the .12 s control gap limit is unchanged).
AUTONOMY_TICK_S = .02
AUTONOMY_MIN_IDLE_S = .005
# A post-pass quality pause may wait this long for an in-flight steering ACK.
QUALITY_PAUSE_ACK_GRACE_S = .1

# Round 93 (car run 92): the live report carried every route event's full scan
# twice plus the pause snapshots: /api/state was 144 KB by 14.9 s, ~25 ms of
# json.dumps holding the GIL on the car per poll, and the control thread woke
# .042 s late (gap .120 s). While a run is active /api/state shows these
# evidence fields as summaries; the run's final result keeps them in full.
ACTIVE_SUMMARY_FIELDS = ('route_events', 'quality_wait_snapshot', 'quality_resume_snapshot',
                         'left_turn_pause_snapshot', 'left_turn_pause_resume_snapshot',
                         'post_pass_pause_resume_snapshot', 'recovery_hold_resume_snapshot')


def _evidence_summary(value):
    if not isinstance(value, dict):
        return value
    def seq(item):
        scan = item.get('scan') if isinstance(item, dict) else None
        return scan.get('seq') if isinstance(scan, dict) else None
    if all(isinstance(item, dict) and 'scan' in item for item in value.values()):  # route events
        return {'summarized': True, 'events': {name: {'scan_seq': seq(item)} for name, item in value.items()}}
    return {'summarized': True, 'keys': sorted(value), 'scan_seq': seq(value)}


def active_report_view(report):
    """Shallow view of a live report for /api/state; never mutates the report."""
    view = dict(report)
    for key in ACTIVE_SUMMARY_FIELDS:
        if isinstance(view.get(key), dict):
            view[key] = _evidence_summary(view[key])
    turn = view.get('turn')
    if isinstance(turn, dict):
        turn = dict(turn)
        if isinstance(turn.get('route_events'), dict):
            turn['route_events'] = _evidence_summary(turn['route_events'])
        avoid = turn.get('avoid_evidence')
        if isinstance(avoid, list) and len(avoid) > 2:
            turn['avoid_evidence'] = {'summarized': True, 'count': len(avoid), 'last': avoid[-2:]}
        view['turn'] = turn
    return view


class Console:
    def __init__(self, args):
        self.args = args
        self.lock = threading.RLock()
        self.send_lock = threading.Lock()
        self.stop = threading.Event()
        self.token = secrets.token_urlsafe(32)
        access = Path(args.access_file)
        if access.exists():
            existing = json.loads(access.read_text()).get('token')
            if not isinstance(existing, str) or not 8 <= len(existing) <= 128 or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-' for c in existing):
                raise ValueError('invalid stored access token')
            if access.stat().st_mode & 0o077:
                raise ValueError('access file must be private (chmod 600)')
            self.token = existing
        self.boot = secrets.token_urlsafe(16)
        self.owner = None
        self.control_mode = 'locked'
        self.control_epoch = 0
        self.auto_session = None
        self.auto_result = None
        self.coast_worker = None
        engine = getattr(args, 'route_engine', None)
        self.route_engine = RouteEngine(engine) if engine else None
        if self.route_engine is not None:
            self.route_engine.warm()  # a missing or broken binary fails the console start
        # Route steering calibration: bridge seq -> (nominal, physical) servo.
        self.steer_sent = {}
        self.stop_goal_source = getattr(args, 'stop_goal_source', None)
        self.stop_goal_contract = None
        self.stop_goal_registry = None
        self.stop_goal_processed = set()
        self.stop_goal_rejection = 'stop_goal_source_not_configured'
        self.trial_goal_registry = None
        contract_file = getattr(args, 'stop_goal_contract', None)
        if contract_file is not None:
            try:
                profile_file = getattr(args, 'stop_goal_vehicle_profile', None)
                profile = read_local_json(profile_file) if profile_file is not None else None
                self.stop_goal_contract = StopGoalContract(read_local_json(contract_file), real=not args.demo,
                                                         vehicle_profile=profile)
                self.stop_goal_rejection = 'stop_goal_not_received'
            except StopGoalError as error:
                self.stop_goal_rejection = str(error)
        self.perception_quality = QualityLatch()
        self.owner_at = 0
        self.arm_sequence = 0
        self.last_stop = None
        self.stop_latched = True
        self.stopped_tick = -1
        self.sequence = 0
        self.browser_sequence = -1
        self.status = {}
        self.control_at = 0
        self.scan = None
        self.scan_at = 0
        self.jpeg = None
        self.camera_at = 0
        self.camera_seq = 0
        self.vision = None
        self.vision_preview_until = 0.
        if getattr(args, 'vision_shadow', None):
            from vision_shadow import VisionShadow
            self.vision = VisionShadow(args.vision_shadow)
        self.errors = {}
        self.events = collections.deque(maxlen=2000)
        self.record = None
        self.record_error = None
        self.saving = False
        self.storage_lock = threading.Lock()
        self.processes = []
        self.output = Path(args.output).resolve()
        self.output.mkdir(parents=True, exist_ok=True, mode=0o700)
        os.chmod(self.output, 0o700)
        self.settings = {'forward': 1570, 'reverse': 1350, 'left': 1750, 'right': 1250}

    def spawn(self, mode):
        cmd = [self.args.bridge, mode]
        if not self.args.demo:
            # Resolve roles through the same Rust USB checks as the ROS 2 workers.
            # A USB reconnect may change tty numbering between rounds.
            engine = ROOT / 'route-engine'
            roles = json.loads(subprocess.check_output([str(engine), 'peripherals'], timeout=5))['roles']
            selected = roles[mode]
            if selected['state'] != 'present':
                raise RuntimeError(f"{mode} device unavailable: {selected['error']}")
            device = selected['node']
            check = subprocess.run(['fuser', device], capture_output=True, timeout=3)
            if check.returncode != 1:
                raise RuntimeError('device busy or owner check failed: ' + device)
            cmd += ['--device', device, '--execute']
            if mode == 'lidar':
                cmd += ['--lidar-calibration', str(ROOT / 'lidar-calibration.json')]
        if mode == 'control' and self.args.allow_reverse:
            cmd += ['--allow-reverse']
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os.set_blocking(proc.stdin.fileno(), False)
        self.processes.append(proc)
        return proc

    def start(self):
        # Start the idle fit worker before control loops, not during a coast tick.
        if self.coast_worker is None:
            self.coast_worker = CoastMotionWorker()
        if self.vision:
            self.vision.start()
        self.control = self.spawn('control')
        self.lidar = self.spawn('lidar')
        threading.Thread(target=self.read_bridge, args=(self.control, 'control'), daemon=True).start()
        threading.Thread(target=self.read_bridge, args=(self.lidar, 'lidar'), daemon=True).start()
        threading.Thread(target=self.camera, daemon=True).start()
        threading.Thread(target=self.recorder, daemon=True).start()
        threading.Thread(target=self.health_watch, daemon=True).start()
        threading.Thread(target=self.autonomy_watch, daemon=True).start()

    def read_bridge(self, proc, kind):
        try:
            # stdin stays unbuffered/nonblocking. Buffer only stdout: FileIO.readline
            # reads one byte per syscall and can delay entire scans under CPU load.
            reader = io.BufferedReader(proc.stdout, buffer_size=65536)
            while not self.stop.is_set():
                line = reader.readline(65537)
                if not line or len(line) > 65536:
                    raise RuntimeError(kind + ' bridge ended')
                value = json.loads(line)
                with self.lock:
                    if kind == 'control':
                        self.status = value = self.nominal_status(value)
                        self.control_at = time.monotonic()
                        control = value.get('control', {})
                        if self.owner and not control.get('armed') and control.get('seq', -1) >= self.arm_sequence:
                            self.halt('bridge_' + control.get('reason', 'locked'))
                    else:
                        self.accept_lidar(value, time.monotonic())
        except Exception as error:
            with self.lock:
                self.errors[kind] = str(error)
            self.halt('bridge_failure')

    def accept_lidar(self, value, now):
        """Receiving a repeated JSON line cannot refresh lidar observation age."""
        if not isinstance(value, dict) or type(value.get('seq')) is not int or value['seq'] < 0:
            raise ValueError('invalid_lidar_sequence')
        published = value.get('at_ms')
        if not self.args.demo and (type(published) is not int or published < 0):
            raise ValueError('invalid_lidar_publication_clock')
        if self.scan is not None:
            old_seq, old_publication = self.scan.get('seq'), self.scan.get('at_ms')
            if type(old_seq) is int and value['seq'] <= old_seq:
                return False
            if type(old_publication) is int and (type(published) is not int or published <= old_publication):
                return False
        self.scan, self.scan_at = value, now
        return True

    def healthy(self):
        now = time.monotonic()
        return (now - self.camera_at < 1 and now - self.scan_at < 1
                and now - self.control_at < .2 and not self.errors)

    def autonomy_healthy(self):
        # Perception quality waits neutrally inside the existing bounded session.
        return time.monotonic() - self.control_at < AUTO_CONTROL_HEALTH_S and not self.errors

    def turn_healthy(self):
        return (time.monotonic()-self.control_at < AUTO_CONTROL_HEALTH_S
                and not any(kind != 'camera' for kind in self.errors))

    def health_watch(self):
        while not self.stop.wait(.05):
            with self.lock:
                healthy = (self.turn_healthy() if self.auto_session and self.auto_session.get('turn_trial') is True
                           else self.autonomy_healthy() if self.auto_session else self.healthy())
                unsafe = not healthy or (self.owner is not None and time.monotonic() - self.owner_at > .35)
                armed = self.status.get('control', {}).get('armed', False)
                if unsafe and (armed or self.owner is not None):
                    self.halt('sensor_stale' if not healthy else 'browser_timeout')
                if self.auto_session is None:
                    # A normal 1-second boundary must not reset a continuous fault.
                    now = time.monotonic()
                    try:
                        clearance = probe_clearance(self.scan, self.sensor_ages(now), self.args.demo)
                        self.perception_quality.update(clearance['quality_issues'], now)
                    except ValueError:
                        pass  # A hard fault is not evidence of perception recovery.

    def output_servo(self, op, servo, sequence):
        """Physical servo for a route drive command; records the pair for feedback."""
        steer = (self.auto_session or {}).get('steer_output')
        if op != 'drive' or steer is None:
            return servo
        motion = (self.auto_session or {}).get('turn_motion')
        lane = isinstance(motion, MANEUVER_TYPES) and motion.lane_wall_output_active()
        command = servo
        if not lane and servo > NEUTRAL and isinstance(motion, MANEUVER_TYPES) and motion.first_loop_output_active():
            command = NEUTRAL+round((servo-NEUTRAL)/FIRST_LOOP_STEER_GAIN)  # round 107
        physical = steer.physical(command, LANE_WALL_PLAY_PWM if lane else None)
        self.steer_sent[sequence] = (servo, physical)
        for old in [k for k in self.steer_sent if k < sequence-64]:
            del self.steer_sent[old]
        return physical

    def nominal_status(self, value):
        """Bridge feedback of a calibrated route command, in nominal servo PWM.

        Only an exact (seq, physical) pair this console sent is translated; any
        other feedback stays as reported, so a mismatch still fails the checks.
        """
        control = value.get('control') if isinstance(value, dict) else None
        if not isinstance(control, dict) or not self.steer_sent:
            return value
        sent = self.steer_sent.get(control.get('seq'))
        if sent is None or control.get('servo') != sent[1]:
            return value
        return {**value, 'control': {**control, 'servo': sent[0], 'physical_servo': sent[1]}}

    def emit(self, op, motor=1500, servo=1500, tick=0):
        # Nonblocking writes: a blocked/killed bridge must never block the web watchdog.
        with self.send_lock:
            self.sequence += 1
            servo = self.output_servo(op, servo, self.sequence)
            row = {'op': op, 'seq': self.sequence, 'tick': tick, 'motor': motor, 'servo': servo}
            data = (json.dumps(row) + '\n').encode()
            try:
                if os.write(self.control.stdin.fileno(), data) != len(data):
                    raise RuntimeError('short bridge write')
            except Exception as error:
                self.errors['control_write'] = str(error)
                raise RuntimeError('control bridge unavailable') from error
            self.events.append({'unix_s': time.time(), 'request': row})

    def halt(self, reason):
        with self.lock:
            # Keep the first cause; late requests must not mask a watchdog stop.
            if not self.stop_latched or self.last_stop is None:
                self.last_stop = {'reason': reason, 'unix_s': time.time()}
            self.stop_latched = True
            self.control_epoch += 1
            self.control_mode = 'locked'
            if self.auto_session is not None:
                report = self.auto_session['report']
                formal_complete = (reason == 'formal_goal_complete' and report.get('formal_completion_evidence', False)
                                   and report.get('coast_neutral_ack', False) and report.get('observed_armed', False))
                self.auto_result = {**self.auto_session['report'], 'reason': reason,
                                    'completed': formal_complete or (not report.get('formal_stop_goal') and not report.get('turn_trial')
                                    and reason in ('probe_complete', 'left_junction_reached')
                                    and self.auto_session['report'].get('observed_armed', False)
                                    and (not self.auto_session['report'].get('centering')
                                         or self.auto_session['report'].get('standstill_confirmed', False)))}
                if formal_complete:
                    self.stop_goal_processed.add(self.auto_session['goal_consumer'].goal.identity)
            self.auto_session = None
            self.autonomy_gc_resume()
            self.steer_sent = {}
            if self.coast_worker is not None:
                self.coast_worker.reset()
            self.owner = None
            self.stopped_tick = self.status.get('control', {}).get('tick', -1)
            self.events.append({'unix_s': time.time(), 'stop_reason': reason})
            try:
                self.emit('stop')
            except Exception:
                pass

    def command(self, data):
        with self.lock:
            op = data.get('op')
            if op == 'stop':
                self.halt('operator_stop')
                return {'ok': True}
            if op == 'takeover':
                if data.get('boot') != self.boot or type(data.get('epoch')) is not int or data['epoch'] != self.control_epoch:
                    raise ValueError('stale_autonomy_generation')
                if self.auto_session is None:
                    raise ValueError('autonomy_session_ended')
                self.halt('manual_takeover')
                return {'ok': True}
            if self.stop.is_set():
                raise ValueError('server is shutting down')
            if data.get('boot') != self.boot:
                raise ValueError('server restarted; refresh state and unlock again')
            client = data.get('client')
            seq = data.get('seq')
            tick = data.get('tick')
            if not isinstance(client, str) or not 16 <= len(client) <= 80 or type(seq) is not int or type(tick) is not int:
                raise ValueError('invalid client/sequence/tick')
            if self.owner is not None and client != self.owner:
                raise ValueError('another tab owns control')
            if op == 'arm':
                if self.owner is not None or self.status.get('control', {}).get('armed'):
                    raise ValueError('already armed; stop first')
                if not self.healthy():
                    raise ValueError('camera/lidar/control not fresh')
                current_tick = self.status.get('control', {}).get('tick', -1)
                if not 0 <= current_tick - tick < 180 or tick <= self.stopped_tick:
                    raise ValueError('stale arm request')
                self.stop_latched = False
                self.owner = client
                self.control_mode = 'manual'
                self.browser_sequence = seq
                self.owner_at = time.monotonic()
                self.emit('arm', tick=tick)
                self.arm_sequence = self.sequence
            elif op == 'drive':
                if self.owner != client or seq <= self.browser_sequence:
                    self.halt('stale_or_unowned_request')
                    raise ValueError('stale/unowned request; unlock again')
                if not self.healthy():
                    self.halt('sensor_stale')
                    raise ValueError('sensors stale')
                keys = data.get('keys')
                if not isinstance(keys, list) or len(keys) > 4 or any(k not in ['up', 'down', 'left', 'right'] for k in keys):
                    self.halt('invalid_keys')
                    raise ValueError('invalid keys')
                if 'down' in keys and not self.args.allow_reverse:
                    self.halt('reverse_not_calibrated')
                    raise ValueError('reverse is disabled until calibrated')
                motor = 1500
                servo = 1500
                if ('up' in keys) != ('down' in keys):
                    motor = self.settings['forward' if 'up' in keys else 'reverse']
                if ('left' in keys) != ('right' in keys):
                    servo = self.settings['left' if 'left' in keys else 'right']
                self.browser_sequence = seq
                self.owner_at = time.monotonic()
                self.emit('drive', motor, servo, tick)
            else:
                raise ValueError('unknown control operation')
            return {'ok': True, 'bridge_seq': self.sequence, 'boot': self.boot,
                    'bridge_tick': self.status.get('control', {}).get('tick')}

    def sensor_ages(self, now):
        return {'camera': now - self.camera_at, 'lidar': now - self.scan_at,
                'control': now - self.control_at}

    def autonomy_status(self, initial_presteer_pwm=None, trial_mode='turn-left', continue_route=False):
        if trial_mode not in ('turn-left', 'turn-cone'):
            raise ValueError('invalid_maneuver_trial_mode')
        compact_target_trial = trial_mode == 'turn-cone'
        if type(continue_route) is not bool or (continue_route and not compact_target_trial):
            raise ValueError('invalid_continue_route')
        if compact_target_trial and initial_presteer_pwm is None:
            initial_presteer_pwm = DEFAULT_INITIAL_PWM
        if compact_target_trial:
            validate_maneuver_initial_pwm(initial_presteer_pwm)
        now = time.monotonic()
        owned = (self.owner is not None or self.auto_session is not None
                 or self.status.get('control', {}).get('armed'))
        if owned:
            # No admission is possible while another owner is active. Its
            # already computed clearance remains in active.clearance_current;
            # do not re-label that maneuver evidence as a fresh straight scan.
            clearance, ready, rejection = None, False, 'control_owned_or_unlocked'
        else:
            try:
                clearance = probe_clearance(self.scan, self.sensor_ages(now), self.args.demo)
                ready, rejection = self.autonomy_healthy(), None
            except ValueError as error:
                clearance, ready, rejection = getattr(error, 'clearance', None), False, str(error)
        formal_ready, formal_rejection, goal_summary = False, self.stop_goal_rejection, None
        if self.stop_goal_registry is not None:
            goal = self.stop_goal_registry.goal
            goal_summary = goal.summary()
            try:
                goal.check_fresh(now)
                if goal.identity in self.stop_goal_processed:
                    raise StopGoalError('stop_goal_already_completed')
                if owned:
                    raise StopGoalError('control_owned_or_unlocked')
                self.formal_preview(goal, 1580, now)
                formal_ready, formal_rejection = True, None
            except (StopGoalError, ValueError) as error:
                formal_rejection = str(error)
        turn_ready, turn_rejection, turn_preview, turn_clearance = False, None, None, None
        try:
            if owned:
                raise ValueError('control_owned_or_unlocked')
            _, turn_preview, turn_clearance = self.turn_preview(now,
                initial_presteer_pwm=initial_presteer_pwm, compact_target_trial=compact_target_trial,
                continue_route=continue_route)
            turn_ready = True
        except ValueError as error:
            turn_clearance = getattr(error, 'clearance', None)
            turn_rejection = str(error)
        trial_goal = dict(self.trial_goal_registry) if self.trial_goal_registry else None
        if trial_goal is not None:
            if now >= trial_goal['expires_monotonic_s']:
                trial_goal.update(execution_ready=False, execution_rejection='trial_goal_expired')
            elif trial_goal['goal_type'] == 'point_stop' or 'target_point_left_m' in trial_goal:
                trial_goal.update(execution_ready=False, execution_rejection='real_pose_missing')
            else:
                trial_goal.update(execution_ready=turn_ready, execution_rejection=None if turn_ready else turn_rejection)
        return {'mode': self.control_mode, 'epoch': self.control_epoch,
                'supported': ['straight_probe', 'straight_segment', 'to_left_junction', 'formal_straight_stop',
                              'bounded_left_turn_trial', 'bounded_first_compact_target_orbit_entry_trial'],
                'competition_supported': False,
                'quality_confirm_s': QUALITY_CONFIRM_S,
                'quality_self_recovery': True, 'quality_recovery_stable_s': QUALITY_RECOVERY_STABLE_S,
                'coast_max_s': COAST_MAX_S, 'front_boundary_loss_s': FRONT_BOUNDARY_LOSS_S,
                'control_age_limit_s': CONTROL_AGE_LIMIT_S, 'auto_control_health_s': AUTO_CONTROL_HEALTH_S,
                'control_loop_limit_s': MANEUVER_CONTROL_LOOP_LIMIT_S if compact_target_trial else CONTROL_LOOP_LIMIT_S,
                'probe_ready': ready, 'rejection': rejection, 'clearance': clearance,
                'formal_ready': formal_ready, 'formal_rejection': formal_rejection, 'final_stop_goal': goal_summary,
                'formal_max_drive_ms': self.stop_goal_contract.budget['max_drive_ms'] if self.stop_goal_contract else None,
                'turn_ready': turn_ready, 'turn_rejection': turn_rejection, 'turn_preview': turn_preview,
                'turn_clearance': turn_clearance,
                'route_controller': self.route_controller(),
                'trial_mode': trial_mode,
                'continue_route': continue_route,
                'trial_scope': COMPACT_TARGET_TRIAL_SCOPE if compact_target_trial else 'bounded_left_turn_trial',
                'turn_drive_max_s': MAX_DRIVE_S,
                'left_turn_servo_cap': SERVO_MAX,
                'turn_presteer_max_s': MANEUVER_PRESTEER_MAX_S if compact_target_trial else MAX_PRESTEER_S,
                'turn_steering_allowance_s': STEERING_ALLOWANCE_S,
                'turn_requires_operator_placement_confirmation': True,
                'steering_candidate_bounds': {'min': SERVO_MIN, 'max': SERVO_MAX, 'right_physically_validated': False},
                'right_exit_min_pwm': RIGHT_EXIT_MIN_PWM,
                'trial_goal': trial_goal,
                'active': active_report_view(self.auto_session['report']) if self.auto_session else None,
                'last_result': self.auto_result}

    def route_controller(self):
        """Which implementation decides compact-target (route) trials."""
        return 'python' if self.route_engine is None else 'rust_engine'

    def turn_preview(self, now, max_drive_s=MAX_DRIVE_S, initial_presteer_pwm=None,
                     compact_target_trial=False, continue_route=False):
        """Pure admission from this fresh scan; not an entrance/navigation certificate."""
        if type(continue_route) is not bool or (continue_route and not compact_target_trial):
            raise ValueError('invalid_continue_route')
        ages = self.sensor_ages(now)
        # A route starts forward from the start zone: returns behind the rear
        # face (the start-end wall) do not block it (user 2026-10-18).
        # Round 75: the right-front rays graze the right board at the start
        # (heading -2 deg: 4-5 nulls at 6-10 deg in 2 of 9 frames) and one
        # such frame refused the start; this frame's side boards explain them.
        route = compact_target_trial and continue_route
        clearance = probe_clearance(self.scan, ages, self.args.demo, centering=True, rear_launch=False,
                                    camera_required=False, clearance_profile='maneuver',
                                    rear_start=route, front_side_walls=route)
        try:
            if not self.turn_healthy() or not clearance['motion_ready']:
                raise ValueError('turn_sensor_unavailable')
            control = self.status.get('control', {})
            if (self.control_mode != 'locked' or control.get('armed') is not False
                    or control.get('motor') != 1500 or control.get('servo') != 1500):
                raise ValueError('turn_requires_fresh_neutral_lock')
            controller = (TurnMotion if not compact_target_trial else ManeuverSequence if self.route_engine is None
                          else functools.partial(RustManeuverSequence, self.route_engine))
            if compact_target_trial and initial_presteer_pwm is None:
                initial_presteer_pwm = DEFAULT_INITIAL_PWM
            options = {'continue_route': continue_route} if compact_target_trial else {}
            motion = controller(now, max_drive_s=max_drive_s, initial_presteer_pwm=initial_presteer_pwm, **options)
            scan = {**self.scan, 'received_at': self.scan_at} if compact_target_trial else self.scan
            decision = motion.update(scan, ages['lidar'], now, control)
            if compact_target_trial:
                decision = {**decision, 'trial_scope': COMPACT_TARGET_TRIAL_SCOPE, 'semantic_class': 'unknown',
                            'competition_supported': False, 'completed': False}
            if not decision['start_ready'] or decision['lock_requested']:
                raise ValueError(decision['reason'])
        except ValueError as error:
            error.clearance = clearance
            raise
        return motion, decision, clearance

    def start_turn_trial(self, data, compact_target_trial=False):
        allowed = {'op', 'boot', 'epoch', 'tick', 'placement_confirmed', 'max_drive_s',
                   'initial_presteer_pwm'}
        if compact_target_trial:
            allowed.add('continue_route')
        else:
            allowed.add('goal_id')
        continue_route = data.get('continue_route', False)
        if type(continue_route) is not bool or ('continue_route' in data and not compact_target_trial):
            raise ValueError('invalid_continue_route')
        if set(data)-allowed or data.get('placement_confirmed') is not True:
            raise ValueError('turn_trial_requires_operator_placement_confirmation')
        if self.stop.is_set() or self.owner is not None or self.auto_session is not None:
            raise ValueError('already_armed_or_shutting_down')
        initial_presteer_pwm = data.get('initial_presteer_pwm', DEFAULT_INITIAL_PWM if compact_target_trial else None)
        if compact_target_trial:
            validate_maneuver_initial_pwm(initial_presteer_pwm)
        else:
            if 'initial_presteer_pwm' in data and initial_presteer_pwm is None:
                raise ValueError('invalid_initial_presteer_pwm')
            validate_initial_presteer_pwm(initial_presteer_pwm)
        now = time.monotonic()
        limit = data.get('max_drive_s', MAX_DRIVE_S)
        trial_goal = None
        if 'goal_id' in data:
            trial_goal = self.trial_goal_registry
            if trial_goal is None or data['goal_id'] != trial_goal['goal_id']:
                raise ValueError('trial_goal_not_registered')
            if now >= trial_goal['expires_monotonic_s']:
                raise ValueError('trial_goal_expired')
            if trial_goal['goal_type'] == 'point_stop' or 'target_point_left_m' in trial_goal:
                raise ValueError('real_pose_missing')
            if type(limit) not in (int, float) or not math.isfinite(limit):
                raise ValueError('invalid_bounded_left_turn_trial')
            limit = min(limit, trial_goal['max_seconds'])
        motion, decision, clearance = self.turn_preview(now, limit, initial_presteer_pwm,
                                                      compact_target_trial, continue_route)
        tick = data.get('tick')
        current_tick = self.status['control'].get('tick', -1)
        if type(tick) is not int or not 0 <= current_tick-tick < 100 or tick <= self.stopped_tick:
            raise ValueError('stale_arm_request')
        run_id = secrets.token_urlsafe(18)
        report = {'run_id': run_id, 'epoch': self.control_epoch, 'pwm': TRIAL_MOTOR, 'servo': 1500,
            'duration_ms': round(1000*(motion.max_presteer_s+motion.max_drive_s)), 'phase': 'presteer',
            'turn_presteer_max_s': motion.max_presteer_s, 'turn_drive_max_s': motion.max_drive_s,
            'control_loop_limit_s': MANEUVER_CONTROL_LOOP_LIMIT_S if compact_target_trial else CONTROL_LOOP_LIMIT_S,
            'actual_gap_s': 0., 'max_actual_gap_s': 0.,
            'turn_stage': decision['turn_stage'],
            'drive_ticks': 0, 'motion_ticks': 0, 'presteer_ticks': 0, 'coast_ticks': 0, 'recovery_ticks': 0,
            'observed_pwm': False, 'observed_armed': False, 'steering_changes': 0, 'centering': True,
            'turn_trial': True, 'formal_stop_goal': False, 'endpoint': 'left_turn_trial',
            'operator_placement_confirmed': True, 'start_scope': 'operator_placed_mid_segment',
            'sensor_inputs': ['lidar', 'control'], 'camera_required': False,
            'trial_goal': dict(trial_goal) if trial_goal else None,
            'competition_navigation': False, 'wheel_motion_measured': False, 'current_pwm': 1500,
            'physical_steering_confirmed': False, 'turn_path_certified': False, 'entry_confirmed': False,
            'observed_alignment': False, 'turn': decision, 'walls': None, 'coast_motion': None,
            'standstill_confirmed': False, 'quality_issues': [], 'quality_counts': {},
            'clearance_profile': 'maneuver', 'clearance_profile_source': 'bounded_left_turn_trial',
            'clearance_start': clearance, 'clearance_current': clearance,
            'rear_launch_active': False, 'rear_launch_max_s': 0}
        if compact_target_trial:
            report.update(endpoint='first_compact_target_orbit_entry_trial',
                continue_route=continue_route, route_controller=self.route_controller(),
                left_turn_servo_cap=SERVO_MAX,
                trial_scope=COMPACT_TARGET_TRIAL_SCOPE, semantic_class='unknown', competition_supported=False,
                completed=False, compact_target=decision.get('compact_target'),
                handover_observed=bool(decision.get('handover_observed')),
                orbit_entry_elapsed_s=decision.get('orbit_entry_elapsed_s', 0.),
                clearance_profile_source='bounded_first_compact_target_orbit_entry_trial')
        self.auto_session = {'report': report, 'turn_trial': True, 'turn_motion': motion, 'phase': 'presteer',
            'deadline': now+motion.max_presteer_s+motion.max_drive_s, 'last_loop': now, 'heartbeat_seq': 0,
            'quality': self.perception_quality, 'recovery': QualityRecovery(), 'rear_launch': None,
            'motion_scan_seq': None, 'turn_last_servo': 1500, 'turn_servo_sequence': None}
        if compact_target_trial:
            self.auto_session['maneuver_sequence'] = True
            self.auto_session['continue_route'] = continue_route
            if continue_route:
                # The route reasons in nominal servo PWM; the bridge gets the
                # measured physical command (steer_calibration.py).
                self.auto_session['steer_output'] = SteerOutput()
                self.autonomy_gc_pause()
        self.auto_result = None
        self.owner, self.owner_at = 'auto-turn-'+run_id, now
        self.control_mode, self.stop_latched = ('auto_turn_cone_trial' if compact_target_trial else 'auto_turn_trial'), False
        try:
            self.emit('arm', tick=tick)
        except (RuntimeError, OSError):
            self.halt('turn_arm_failed')
            raise
        self.arm_sequence = self.sequence
        return {'ok': True, 'run_id': run_id, 'epoch': self.control_epoch}

    def formal_preview(self, goal, pwm, now):
        """Same admission for status and start, using an isolated preview consumer."""
        probe_clearance(self.scan, self.sensor_ages(now), self.args.demo, centering=True, rear_launch=True)
        if not self.autonomy_healthy():
            raise StopGoalError('probe_sensor_stale')
        consumer = StopGoalConsumer(goal, pwm)
        consumer.tick(now, 'drive', corridor_walls(self.scan))
        return consumer

    def accept_stop_goal(self, record, now=None):
        """Protected upstream adapter; a goal never arms, renews heartbeat or emits PWM."""
        now = time.monotonic() if now is None else now
        try:
            goal = FinalStopGoal(record, self.stop_goal_contract, now, real=not self.args.demo)
            with self.lock:
                active = self.auto_session is not None and self.auto_session['report'].get('formal_stop_goal')
                if self.stop_goal_registry is None or (not active and self.stop_goal_registry.goal.identity != goal.identity):
                    self.stop_goal_registry = StopGoalConsumer(goal, 1580)
                    updated = True
                else:
                    updated = self.stop_goal_registry.update(goal)
                self.stop_goal_rejection = None
                return {'updated': updated, 'reason': None if updated else 'repeat_source_not_refreshed',
                        'final_stop_goal': self.stop_goal_registry.goal.summary(), 'motion_requested': False}
        except (StopGoalError, KeyError, TypeError) as error:
            with self.lock:
                self.stop_goal_rejection = str(error)
                if self.auto_session is not None and self.auto_session['report'].get('formal_stop_goal'):
                    self.halt('formal_' + str(error))
                self.stop_goal_registry = None
            raise StopGoalError(str(error)) from error

    def refresh_stop_goal(self, data):
        # No arbitrary source paths or large inline goals can bypass the HTTP limit.
        if set(data) != {'op', 'boot', 'epoch'}:
            raise ValueError('stop_goal_refresh_accepts_no_paths_or_inline_goal')
        with self.lock:
            if data.get('boot') != self.boot or type(data.get('epoch')) is not int or data['epoch'] != self.control_epoch:
                raise ValueError('stale_autonomy_generation')
        if self.stop_goal_source is None:
            raise ValueError('stop_goal_source_not_configured')
        try:
            record = read_local_json(self.stop_goal_source)  # File IO is outside the control lock.
        except StopGoalError as error:
            with self.lock:
                self.stop_goal_rejection = str(error)
                if self.auto_session is not None and self.auto_session['report'].get('formal_stop_goal'):
                    self.halt(str(error))
            raise
        with self.lock:
            if data.get('boot') != self.boot or type(data.get('epoch')) is not int or data['epoch'] != self.control_epoch:
                raise ValueError('stale_autonomy_generation')
            return self.accept_stop_goal(record)

    def autonomy_command(self, data):
        if data.get('op') == 'stop_goal_refresh':
            return self.refresh_stop_goal(data)
        with self.lock:
            if data.get('boot') != self.boot or type(data.get('epoch')) is not int or data['epoch'] != self.control_epoch:
                raise ValueError('stale_autonomy_generation')
            op = data.get('op')
            if op == 'trial_goal_register':
                if set(data) != {'op', 'boot', 'epoch', 'goal'}:
                    raise ValueError('invalid_target_only_trial_registration')
                target = parse_trial_goal(data['goal'])
                now = time.monotonic()
                scan = self.scan or {}
                self.trial_goal_registry = {**target, 'reference_boot': self.boot,
                    'reference_scan_seq': scan.get('seq'), 'reference_publication_at_ms': scan.get('at_ms'),
                    'reference_frame': scan.get('frame_id'), 'received_monotonic_s': now,
                    'expires_monotonic_s': now+MAX_PRESTEER_S+target['max_seconds']+COAST_MAX_S}
                return {'registered': True, 'target_only': True, 'motion_requested': False,
                        'trial_goal': dict(self.trial_goal_registry)}
            if op in ('heartbeat', 'cancel'):
                session = self.auto_session
                if session is None or data.get('run_id') != session['report']['run_id']:
                    raise ValueError('autonomy_session_ended')
                if op == 'cancel':
                    self.halt('operator_stop')
                else:
                    # Sequence prevents a delayed heartbeat renewing a newer lease.
                    seq = data.get('seq')
                    if type(seq) is not int or seq <= session['heartbeat_seq']:
                        raise ValueError('stale_autonomy_heartbeat')
                    if time.monotonic() - self.owner_at >= HEARTBEAT_S:
                        self.halt('autonomy_heartbeat_timeout')
                        raise ValueError('autonomy_session_ended')
                    session['heartbeat_seq'] = seq
                    self.owner_at = time.monotonic()
                return {'ok': True}
            if op == 'turn_left_start':
                return self.start_turn_trial(data)
            if op == 'turn_cone_start':
                return self.start_turn_trial(data, compact_target_trial=True)
            formal = op == 'stop_goal_start'
            if op not in ('probe_start', 'straight_start', 'to_left_junction_start', 'stop_goal_start'):
                raise ValueError('only_bounded_straight_control_is_implemented')
            if self.stop.is_set() or self.owner is not None or self.status.get('control', {}).get('armed'):
                raise ValueError('already_armed_or_shutting_down')
            centering = op != 'probe_start'
            if formal:
                if set(data) != {'op', 'boot', 'epoch', 'tick', 'pwm'}:
                    raise ValueError('stop_goal_start_requires_registered_source_only')
                if self.stop_goal_registry is None:
                    raise ValueError(self.stop_goal_rejection or 'stop_goal_not_received')
                goal = self.stop_goal_registry.goal
                goal.check_fresh(time.monotonic())
                if goal.identity in self.stop_goal_processed:
                    raise ValueError('stop_goal_already_completed')
                duration = goal.contract.budget['max_drive_ms']
                pwm, _ = probe_parameters({'pwm': data.get('pwm'), 'duration_ms': 1000}, straight=True)
                consumer = self.formal_preview(goal, pwm, time.monotonic())
            else:
                pwm, duration = probe_parameters(data, straight=centering)
            if op == 'to_left_junction_start' and self.scan is not None and not all(k in self.scan for k in ['left_junction', 'front_boundary_m']):
                raise ValueError('native_junction_detector_not_installed')
            now = time.monotonic()
            clearance = probe_clearance(self.scan, self.sensor_ages(now), self.args.demo, centering,
                                        rear_launch=centering)
            if not self.autonomy_healthy():
                raise ValueError('probe_sensor_stale')
            tick = data.get('tick')
            current_tick = self.status.get('control', {}).get('tick', -1)
            if type(tick) is not int or not 0 <= current_tick - tick < 100 or tick <= self.stopped_tick:
                raise ValueError('stale_arm_request')
            run_id = secrets.token_urlsafe(18)
            report = {'run_id': run_id, 'pwm': pwm, 'servo': 1500,
                      'duration_ms': duration, 'drive_ticks': 0, 'observed_pwm': False, 'observed_armed': False,
                      'centering': centering, 'steering_changes': 0, 'walls': None,
                      'endpoint': 'final_stop_goal' if formal else 'left_junction' if op == 'to_left_junction_start' else None,
                      'formal_stop_goal': formal, 'formal_completion_evidence': False,
                      'junction_confirmations': 0, 'junction_geometry': None,
                      'rear_launch_active': centering, 'rear_launch_max_s': 1,
                      'current_pwm': pwm, 'approach_front_m': None, 'pwm_ramp_changes': 0,
                      'lane_correcting': False, 'lane_speed_limited': False,
                      'front_time_margin_s': COAST_TIME_MARGIN_S if centering else None,
                      'front_boundary_loss_s': FRONT_BOUNDARY_LOSS_S if centering else None,
                      'boundary_closing_mps': None, 'boundary_time_to_clearance_s': None, 'cruise_limited': False,
                      'motion_ticks': 0, 'recovery_ticks': 0,
                      'quality_issues': clearance['quality_issues'], 'quality_elapsed_ms': 0, 'quality_counts': {},
                      'quality_confirmed': False, 'perception_recovering': not clearance['motion_ready'], 'recovery_stable_ms': 0,
                      'phase': 'drive', 'coast_ticks': 0, 'coast_motion': None, 'standstill_confirmed': False,
                      'wheel_motion_measured': False, 'competition_navigation': False,
                      'clearance_profile': 'straight', 'clearance_profile_source': 'default_straight',
                      'control_loop_limit_s': CONTROL_LOOP_LIMIT_S, 'actual_gap_s': 0., 'max_actual_gap_s': 0.,
                      'clearance_start': clearance, 'clearance_current': clearance, 'epoch': self.control_epoch}
            self.auto_session = {'report': report, 'deadline': now + duration / 1000,
                                 'last_loop': now, 'heartbeat_seq': 0, 'quality': self.perception_quality, 'recovery': QualityRecovery(),
                                 'phase': 'drive', 'motion_scan_seq': None,
                                 'steering': CorridorSteering(), 'wall_scan_seq': None, 'junction': JunctionStop(),
                                 'rear_launch': RearLaunch() if centering else None,
                                 'ramp': ApproachRamp(pwm) if centering else None}
            if formal:
                self.stop_goal_registry = consumer
                self.auto_session['goal_consumer'] = consumer
                report['formal_goal'] = goal.summary()
            self.auto_session['quality'].update(clearance['quality_issues'], now)
            self.owner = 'auto-' + run_id
            self.owner_at = now
            self.control_mode = 'auto_goal' if formal else 'auto_probe'
            self.stop_latched = False
            try:
                self.emit('arm', tick=tick)
            except (RuntimeError, OSError):
                self.halt('autonomy_arm_failed')
                raise
            self.arm_sequence = self.sequence
            return {'ok': True, 'run_id': run_id, 'epoch': self.control_epoch}

    def autonomy_gc_pause(self):
        """Route run: no automatic cyclic collection (round 77: occasional
        .076-.115 s ticks against .01-.04 s typical; a full collection of the
        console's objects is ~1.6 ms on the Mac, tens of ms on the car).
        Reference counting still frees almost everything; runs last <= 40 s."""
        if not getattr(self, '_gc_paused', False):
            gc.freeze()
            gc.disable()
            self._gc_paused = True

    def autonomy_gc_resume(self):
        if getattr(self, '_gc_paused', False):
            self._gc_paused = False
            gc.unfreeze()
            gc.enable()

    def autonomy_watch(self):
        # Ticks start every 20 ms; a long tick is followed by at least 5 ms
        # (other threads, e.g. the heartbeat, get the lock) instead of a full
        # 20 ms more (round 74: a .100 s tick + 20 ms gave a .121 s gap). The
        # wait comes from the previous tick's own measured wall time.
        wait = AUTONOMY_TICK_S
        previous = None
        while not self.stop.wait(wait):
            wait = AUTONOMY_TICK_S
            lock_requested_at = time.monotonic()
            with self.lock:
                session = self.auto_session
                if session is None:
                    previous = None
                    continue
                now = time.monotonic()
                cpu = time.thread_time()
                try:
                    self.autonomy_tick(now)
                finally:
                    ended = time.monotonic()
                    cpu = time.thread_time()-cpu
                    # Round 86: a .1305 s gap after a tick of at most .088 s.
                    # The gap from the previous tick's start splits exactly into
                    # its wall time, the planned idle, the late wake-up and this
                    # lock wait; the thread CPU time separates computing from
                    # waiting for the GIL or a core.
                    breakdown = None
                    if previous is not None and previous[0] is session:
                        _, start0, end0, idle0, cpu0 = previous
                        breakdown = {'gap_s': now-start0, 'previous_tick_wall_s': end0-start0,
                                     'previous_tick_cpu_s': cpu0, 'planned_idle_s': idle0,
                                     'wake_late_s': lock_requested_at-(end0+idle0),
                                     'lock_wait_s': now-lock_requested_at}
                    self.record_tick_timing(session, now-lock_requested_at, ended-now, cpu, breakdown)
                    wait = max(AUTONOMY_MIN_IDLE_S, AUTONOMY_TICK_S-(ended-lock_requested_at))
                    previous = (session, now, ended, wait, cpu)

    def record_tick_timing(self, session, lock_wait_s, tick_wall_s, tick_cpu_s=None, breakdown=None):
        """Host wall timing includes scheduling/GIL waits, never a CPU benchmark."""
        report = session['report']
        timing = {'last_lock_wait_s': max(0., lock_wait_s), 'last_tick_compute_s': max(0., tick_wall_s),
            'max_lock_wait_s': max(report.get('max_lock_wait_s', 0.), lock_wait_s),
            'max_tick_compute_s': max(report.get('max_tick_compute_s', 0.), tick_wall_s),
            'control_tick_timing_basis': 'host_monotonic_wall_including_scheduling_and_waits'}
        if tick_cpu_s is not None:
            timing.update(last_tick_cpu_s=tick_cpu_s, max_tick_cpu_s=max(report.get('max_tick_cpu_s', 0.), tick_cpu_s),
                          tick_cpu_basis='control_thread_cpu_time', control_thread_native_id=threading.get_native_id())
        if breakdown is not None:
            timing['max_wake_late_s'] = max(report.get('max_wake_late_s', 0.), breakdown['wake_late_s'])
            if breakdown['gap_s'] > report.get('max_gap_breakdown', {}).get('gap_s', -1.):
                timing['max_gap_breakdown'] = breakdown
        report.update(timing)
        # halt snapshots the report before this finally block runs. Preserve
        # the final measured tick only on the same terminated run.
        if self.auto_result is not None and self.auto_result.get('run_id') == report['run_id']:
            self.auto_result.update(timing)

    def begin_coast(self, reason, now):
        """Normal planned neutral phase; retains only the existing owner's steering lease."""
        session = self.auto_session
        if session.get('phase') != 'coast':
            session['phase'] = 'coast'
            session['coast_since'] = now
            session['coast_deadline'] = now+COAST_MAX_S
            session['coast_reason'] = reason
            if session.get('turn_motion') is not None:
                session['turn_motion'].begin_coast(reason, now)
            if self.coast_worker is None:
                self.coast_worker = CoastMotionWorker()
            session['motion_generation'] = self.coast_worker.reset()
            session['motion_ready_for_coast'] = False
            session['motion_scan_seq'] = None
            session['coast_start_seq'] = self.scan['seq']
            session['coast_neutral_sequence'] = None
            session['coast_endpoint_verified'] = False
            session['coast_junction_scan_seq'] = None
            if session.get('goal_consumer') is not None:
                session['goal_consumer'].neutral_latched = True
                session['formal_coast_pose_at'] = session['goal_consumer'].goal.raw['pose_source_at']
                session['formal_neutral_after_ms'] = None
            if reason == 'left_junction_reached':
                session['junction'] = JunctionStop()
            if session.get('rear_launch'):
                session['rear_launch'].active = False
            session['report'].update(phase='coast', planned_stop_reason=reason,
                                      current_pwm=1500, coast_ticks=0, standstill_confirmed=False)

    def coast_tick(self, session, now, motion_ready, servo):
        report = session['report']
        if now >= session['coast_deadline']:
            self.halt('coast_standstill_unconfirmed')
            return
        if session.get('turn_motion') is not None:
            quality_hold = self.turn_quality_coast_active(session)
            if (getattr(session['turn_motion'], 'quality_coast_servo', None) is not None
                    and not quality_hold):
                raise ValueError('turn_quality_coast_feedback_changed')
            control = self.status['control']
            pending_servo = session['turn_servo_sequence']
            turn_control = {**control, 'command_acked': pending_servo is None or control.get('seq', -1) >= pending_servo}
            scan = {**self.scan, 'received_at': self.scan_at} if session.get('maneuver_sequence') else self.scan
            decision = session['turn_motion'].update(scan, report['sensor_ages']['lidar'], now,
                turn_control, safe=motion_ready or quality_hold)
            report['turn'] = decision
            report['physical_steering_confirmed'] = False
            report['observed_alignment'] = decision['observed_alignment']
            report['alignment_evidence'] = decision['alignment_evidence']
            report['entry_confirmed'] = decision['entry_confirmed']
            report['turn_stage'] = decision['turn_stage']
            self.record_compact_target_decision(session, decision)
            if decision['lock_requested']:
                self.halt(decision['reason'])
                return
            coast_min = (min(SERVO_MIN, RIGHT_EXIT_MIN_PWM)
                         if session.get('maneuver_sequence') else SERVO_MIN)
            if decision['motor'] != 1500 or not coast_min <= decision['servo'] <= SERVO_MAX:
                raise ValueError('invalid_turn_coast_output')
            servo = decision['servo']
        if (session['coast_reason'] == 'left_junction_reached'
                and (session['coast_junction_scan_seq'] != self.scan['seq'] or not motion_ready)):
            session['coast_endpoint_verified'] = session['junction'].update(
                self.scan, report['sensor_ages']['lidar'], now, motion_ready)
            session['coast_junction_scan_seq'] = self.scan['seq']
        control = self.status['control']
        neutral_ack = (session['coast_neutral_sequence'] is not None
                       and control.get('seq', -1) >= session['coast_neutral_sequence']
                       and control.get('motor') == 1500 and control.get('armed'))
        report['coast_neutral_ack'] = bool(neutral_ack)
        if session.get('goal_consumer') is not None:
            consumer = session['goal_consumer']
            if neutral_ack and session['formal_neutral_after_ms'] is None:
                session['formal_neutral_after_ms'] = consumer.goal.contract.now_interval(self.control_at)[1]
            cutoff = session['formal_neutral_after_ms']
            fresh_pose_after_neutral = (cutoff is not None
                and consumer.goal.raw['pose_source_at'] > max(cutoff, session['formal_coast_pose_at']))
            report['formal_plan'] = consumer.tick(now, 'coast' if neutral_ack and fresh_pose_after_neutral
                                                 else 'neutral_pending', report.get('walls'))
        if not motion_ready or not neutral_ack or self.scan['seq'] <= session['coast_start_seq']:
            if session['motion_ready_for_coast']:
                session['motion_generation'] = self.coast_worker.reset()
            session['motion_ready_for_coast'] = False
            session['motion_scan_seq'] = None
            report['coast_motion'] = self.coast_worker.unknown(
                'perception_unavailable' if not motion_ready else 'awaiting_neutral_and_new_scan')
        else:
            session['motion_ready_for_coast'] = True
            age, received = report['sensor_ages']['lidar'], self.scan_at
            generation = session['motion_generation']
            error = self.coast_worker.submit(generation, self.scan, age, received, now)
            report['coast_motion'] = (self.coast_worker.unknown(error) if error else
                                     self.coast_worker.result(generation, self.scan, age, received, now))
            if error:
                session['motion_generation'] = self.coast_worker.reset()
                session['motion_ready_for_coast'] = False
            session['motion_scan_seq'] = report['coast_motion'].get('source_scan_seq')
        motion = report.get('coast_motion') or {}
        if session.get('goal_consumer') is not None:
            report['standstill_confirmed'] = bool(motion.get('observable') and motion.get('stationary'))
            if (neutral_ack and report['formal_plan']['completed']
                    and session['coast_reason'] == 'formal_goal_neutral'):
                report['formal_completion_evidence'] = True
                self.halt('formal_goal_complete')
                return
        elif motion.get('observable') and motion.get('stationary'):
            report['standstill_confirmed'] = True
            reason = session['coast_reason']
            if reason == 'left_junction_reached' and not session['coast_endpoint_verified']:
                reason = 'left_junction_coast_position_unverified'
            self.halt(reason)
            return
        # No branch in coast may restore positive motor PWM.
        if servo != report.get('servo', 1500):
            report['steering_changes'] += 1
        report['servo'] = servo
        report['current_pwm'] = 1500
        self.emit('drive', 1500, servo, self.status['control']['tick'])
        if session.get('turn_motion') is not None and servo != session['turn_last_servo']:
            session['turn_last_servo'], session['turn_servo_sequence'] = servo, self.sequence
            session['turn_servo_sent_at'] = now
        if session['coast_neutral_sequence'] is None:
            session['coast_neutral_sequence'] = self.sequence
        report['coast_ticks'] += 1

    def autonomy_tick(self, now):
        """Caller holds the control lock. Clock injection permits fault-path tests."""
        session = self.auto_session
        if session is None:
            return
        report = session['report']
        # The mode comes only from the server's explicit sequence start path.
        limit = MANEUVER_CONTROL_LOOP_LIMIT_S if session.get('maneuver_sequence') is True else CONTROL_LOOP_LIMIT_S
        gap = now-session['last_loop']
        report.update(control_loop_limit_s=limit, actual_gap_s=gap,
                      max_actual_gap_s=max(report.get('max_actual_gap_s', 0.), gap))
        if now - self.owner_at >= HEARTBEAT_S:
            self.halt('autonomy_heartbeat_timeout')
            return
        if gap > limit:
            self.halt('autonomy_control_gap')
            return
        session['last_loop'] = now
        if session.get('phase') == 'coast' and now >= session['coast_deadline']:
            self.halt('coast_standstill_unconfirmed')
            return
        try:
            report = session['report']
            report['sensor_ages'] = self.sensor_ages(now)
            report['sensor_errors'] = dict(self.errors)
            control = self.status.get('control', {})
            rear = session.get('rear_launch')
            rear_active = rear.update(self.scan, now, bool(control.get('armed') and control.get('motor', 1500) > 1500
                                                         and control.get('seq', -1) >= self.arm_sequence)) if rear else False
            report['rear_launch_active'] = rear_active
            # Only this server's turn-start path sets the session mode. Camera
            # omission and request fields cannot select the maneuver envelope.
            turn_trial = session.get('turn_trial') is True
            relaxed_turn_left = (session.get('maneuver_sequence') is True
                and session.get('phase') == 'drive'
                and getattr(session.get('turn_motion'), 'phase', None) == 'drive'
                and (session.get('continue_route') is not True
                     or (getattr(session.get('turn_motion'), 'first_pass_evidence', None) is None
                         and getattr(session.get('turn_motion'), 'right_exit_since', None) is None
                         and getattr(session.get('turn_motion'), 'route_stage', None) == 'first_target'
                         and not getattr(session.get('turn_motion'), 'quality_resume_pending', False)))
                and control.get('armed') is True and control.get('motor') in DRIVE_MOTORS
                and type(control.get('servo')) is int and 1500 < control['servo'] <= SERVO_MAX)
            route_motion = session.get('turn_motion')
            route_contact = (turn_trial and session.get('continue_route') is True
                             and isinstance(route_motion, MANEUVER_TYPES) and route_motion.continue_route is True)
            clearance_scan = self.scan
            if route_contact:
                clearance_scan = {**self.scan, 'received_at': self.scan_at} if isinstance(self.scan, dict) else self.scan
            # The contact target, lane and start-zone flags only read state.
            front_lane, front_side_walls = self.turn_front_walls(session, now) if turn_trial else (None, False)
            probe_options = dict(rear_launch=rear_active, camera_required=not turn_trial,
                                 clearance_profile='maneuver' if turn_trial else 'straight',
                                 relaxed_turn_left=relaxed_turn_left,
                                 front_lane=front_lane, front_side_walls=front_side_walls,
                                 rear_start=self.turn_rear_start(session))
            if turn_trial and hasattr(route_motion, 'clearance_probe'):
                # Round 97: the route engine binds the contact target and runs
                # the same check (and its reuse) in one request.
                _, clearance, reused = route_motion.clearance_probe(
                    clearance_scan, now, route_contact, report['sensor_ages'], self.args.demo,
                    report.get('centering', False), **probe_options)
            else:
                contact_target = route_motion.current_contact_target(clearance_scan, now) if route_contact else None
                # Round 87: an unchanged scan with unchanged inputs is not re-checked
                # every 20 ms (ClearanceReuse); a raised check always runs again.
                reuse = session.setdefault('clearance_reuse', ClearanceReuse())
                clearance = reuse.probe(probe_clearance, clearance_scan, report['sensor_ages'], self.args.demo,
                                        report.get('centering', False), body_contact_target=contact_target,
                                        **probe_options)
                reused = reuse.reused
            report['clearance_reused_count'] = reused
            if clearance['body_proximity']['target_contact_tolerated']:
                report['target_contact_tolerated_count'] = report.get('target_contact_tolerated_count', 0)+1
            tolerable = [issue for issue in ('scan_incomplete', 'front_sparse')
                        if issue in clearance['quality_issues'] and clearance.get(issue+'_tolerable') is True]
            tolerance_scope = self.turn_route_quality_scope(session, now) if turn_trial and tolerable else None
            tolerated = tolerable if tolerance_scope else []
            if tolerated:
                # Reuse the existing bounded route envelope. Before handover
                # only an already-started left turn with current associated
                # geometry qualifies; preview/presteer admission stays strict.
                clearance['quality_tolerance_scope'] = tolerance_scope
                clearance['quality_issues'] = [i for i in clearance['quality_issues'] if i not in tolerated]
                for issue in tolerated:
                    clearance[issue+'_tolerated'] = True
                    report[issue+'_tolerated_count'] = report.get(issue+'_tolerated_count', 0)+1
                clearance['motion_ready'] = not any(i in clearance['quality_issues']
                                                    for i in ('camera_unavailable', 'lidar_late', 'scan_incomplete',
                                                              'front_sparse'))
            report['clearance_current'] = clearance
            report['relaxed_turn_left_clearance_active'] = relaxed_turn_left
            if not (self.turn_healthy() if turn_trial else self.autonomy_healthy()):
                raise ValueError('probe_sensor_unavailable')
            report['quality_issues'] = clearance['quality_issues']
            counts = report.setdefault('quality_counts', {})
            for issue in clearance['quality_issues']:
                counts[issue] = counts.get(issue, 0)+1
            confirmed = session['quality'].update(clearance['quality_issues'], now)
            report['quality_elapsed_ms'] = session['quality'].elapsed_ms(now)
            report['quality_confirmed'] = confirmed
            recovery = session.get('recovery')
            if recovery is None:
                recovery = session['recovery'] = QualityRecovery()
            motion_ready = recovery.update(clearance['motion_ready'], clearance['quality_issues'], self.scan['seq'], now)
            report['perception_recovering'] = recovery.waiting
            report['recovery_stable_ms'] = recovery.stable_ms(now)
            if session.get('turn_motion') is not None:
                self.turn_tick(session, now, motion_ready)
                return
            if session.get('phase') != 'coast' and now >= session['deadline']:
                if session.get('goal_consumer') is not None:
                    self.halt('formal_goal_deadline')
                    return
                reason = ('perception_recovery_deadline' if not motion_ready or not report.get('motion_ticks', 0) else
                          'left_junction_timeout' if report.get('endpoint') == 'left_junction' else 'probe_complete')
                if report.get('centering') and reason != 'perception_recovery_deadline':
                    self.begin_coast(reason, now)
                    rear_active = False
                else:
                    self.halt(reason)
                    return
            control = self.status.get('control', {})
            if not control.get('armed') or control.get('seq', -1) < self.arm_sequence:
                return
            report['observed_armed'] = True
            report['observed_pwm'] |= control.get('motor') == report['pwm']
            servo = 1500
            if report.get('centering'):
                if session['wall_scan_seq'] != self.scan['seq'] or not motion_ready:
                    report['walls'] = corridor_walls(self.scan) if motion_ready else None
                    session['wall_scan_seq'] = self.scan['seq']
                servo = session['steering'].update(report['walls'], self.scan['seq'], now,
                                                  motion_ready and not rear_active, self.scan.get('at_ms'))
            report['lane_correcting'] = bool(report.get('centering') and session['steering'].correcting)
            if session.get('phase') == 'coast':
                self.coast_tick(session, now, motion_ready, servo)
                return
            if session.get('goal_consumer') is not None:
                report['formal_plan'] = session['goal_consumer'].tick(now, 'drive', report.get('walls'))
                if report['formal_plan']['request_coast']:
                    self.begin_coast('formal_goal_neutral', now)
                    self.coast_tick(session, now, motion_ready, servo)
                    return
            ramp = session.get('ramp')
            if ramp:
                report['current_pwm'] = ramp.update(self.scan, report['sensor_ages']['lidar'], now,
                                                   report['lane_correcting'], motion_ready)
                report['approach_front_m'] = ramp.closest_front
                report['pwm_ramp_changes'] = ramp.changes
                report['lane_speed_limited'] = ramp.lane_limited
                report['boundary_closing_mps'] = ramp.closing_speed
                report['boundary_time_to_clearance_s'] = ramp.time_to_clearance
                report['cruise_limited'] = ramp.cruise_limited
            if report.get('endpoint') == 'left_junction':
                reached = session['junction'].update(self.scan, report['sensor_ages']['lidar'], now, motion_ready)
                report['junction_confirmations'] = session['junction'].count
                report['junction_geometry'] = session['junction'].previous
                if reached:
                    self.begin_coast('left_junction_reached', now)
                    self.coast_tick(session, now, motion_ready, servo)
                    return
            if ramp and ramp.stop_requested:
                self.begin_coast('front_boundary_stop', now)
                self.coast_tick(session, now, motion_ready, servo)
                return
            motor = report.get('current_pwm', report['pwm']) if motion_ready else 1500
            if session.get('goal_consumer') is not None:
                motor = min(motor, report['formal_plan']['motor_cap'])
            if servo != report.get('servo', 1500):
                report['steering_changes'] += 1
            report['servo'] = servo
            self.emit('drive', motor, servo, control['tick'])
            report['drive_ticks'] += 1
            report['motion_ticks' if motion_ready else 'recovery_ticks'] += 1
        except (ValueError, RuntimeError, OSError, KeyError) as error:
            obstacle_clearance = getattr(error, 'clearance', None)
            if obstacle_clearance is not None:
                session['report']['clearance_current'] = obstacle_clearance
            self.halt(str(error))

    @staticmethod
    def turn_rear_start(session):
        """Route start lane (presteer, drive, coast): rear returns do not stop it."""
        motion = session.get('turn_motion')
        return (session.get('turn_trial') is True and session.get('continue_route') is True
                and isinstance(motion, MANEUVER_TYPES) and motion.continue_route is True
                and motion.route_stage == 'start_lane' and motion.phase in ('presteer', 'drive', 'coast'))

    def turn_front_walls(self, session, now):
        """(native lane, side-wall flag) for route-lane grazing-return accounting.

        The current unique native lane when there is one; otherwise, in the
        same route lanes and freshness scope, this frame's own side boards
        (autonomy_live.side_wall_fit, round 72). Never a remembered lane.
        """
        lane = self.turn_front_lane(session, now)
        if lane is not None:
            return lane, False
        return None, self.turn_front_lane(session, now, scope_only=True)

    def turn_front_lane(self, session, now, scope_only=False):
        """Current unique native lane for route-lane grazing-return accounting.

        No remembered lane, compass-only estimate, or open-course approach
        qualifies. Raw returns and all body/freshness gates remain unchanged.
        ``scope_only``: True when only the stage/freshness scope holds.
        """
        motion, scan = session.get('turn_motion'), self.scan
        if (session.get('turn_trial') is not True or session.get('continue_route') is not True
                or not isinstance(motion, MANEUVER_TYPES) or motion.continue_route is not True
                or motion.entry_kind != 'lane' or motion.route_stage not in ('start_lane', 'light_lane')
                or not (session.get('phase') in ('drive', 'quality_wait') and motion.drive_since is not None
                        or scope_only and session.get('phase') == 'presteer' and motion.route_stage == 'start_lane')
                or session.get('phase') != motion.phase
                or not isinstance(scan, dict) or scan.get('frame_id') != 'lidar_origin_coarse_body_heading'
                or type(scan.get('seq')) is not int or scan['seq'] < 0
                or type(scan.get('at_ms')) is not int or scan['at_ms'] < 0
                or not 0 <= now-self.scan_at < SCAN_AGE_S
                or motion.last_seq is not None and scan['seq'] < motion.last_seq
                or motion.last_publication is not None and scan['at_ms'] < motion.last_publication):
            return False if scope_only else None
        if scope_only:
            return True
        candidates = scan.get('corridor_candidates')
        if (not isinstance(candidates, list) or len(candidates) > 24
                or any(not _valid_candidate(candidate) for candidate in candidates)):
            return None
        # Every candidate was validated above in this invocation. Avoid
        # repeating the same validation; no geometry or scope result is cached.
        forward = motion._forward_lanes(candidates, validated=True)
        return forward[0] if len(forward) == 1 else None

    def turn_route_quality_scope(self, session, now):
        """Current evidence for the route-only quality allowance, without state updates."""
        motion = session.get('turn_motion')
        if (session.get('continue_route') is not True or not isinstance(motion, MANEUVER_TYPES)
                or motion.continue_route is not True):
            return None
        if motion.handover_observed is True:
            return 'post_handover'
        if motion.entry_kind == 'lane' and motion.route_stage == 'start_lane':
            # Round 66: the start lane's own current native lane is the
            # evidence (open course; no left-turn geometry to probe).
            scan = self.scan
            if (session.get('phase') != 'drive' or not isinstance(scan, dict)
                    or scan.get('frame_id') != 'lidar_origin_coarse_body_heading'
                    or type(scan.get('seq')) is not int or scan['seq'] < 0
                    or type(scan.get('at_ms')) is not int or scan['at_ms'] < 0
                    or not 0 <= now-self.scan_at < SCAN_AGE_S):
                return None
            return 'start_lane_current_geometry' if motion.start_lane_quality_geometry(scan) else None
        if (motion.drive_since is None or motion.route_stage != 'first_target'
                or session.get('phase') != motion.phase
                or not (motion.phase == 'drive' or (motion.phase == 'quality_wait'
                        and motion.neutral_pause_kind == 'left_turn'))):
            return None
        scan = self.scan
        if (not isinstance(scan, dict) or scan.get('frame_id') != 'lidar_origin_coarse_body_heading'
                or type(scan.get('seq')) is not int or scan['seq'] < 0
                or type(scan.get('at_ms')) is not int or scan['at_ms'] < 0
                or not 0 <= now-self.scan_at < SCAN_AGE_S):
            return None
        candidates = scan.get('corridor_candidates')
        if (not isinstance(candidates, list) or len(candidates) > 24
                or any(not _valid_candidate(candidate) for candidate in candidates)):
            return None
        if (motion.last_geometry_seq is not None and scan['seq'] < motion.last_geometry_seq
                or motion.last_geometry_publication is not None
                and scan['at_ms'] < motion.last_geometry_publication):
            return None
        dt = (0 if motion.last_geometry_publication is None
              else (scan['at_ms']-motion.last_geometry_publication)/1000)
        try:
            # _measurement uses the existing native-ray and wall/corridor
            # association gates. Run it on an isolated adapter so this quality
            # check cannot refresh a live geometry lease or steering history.
            if hasattr(motion, 'probe_measurement'):
                # The Rust engine runs the same check on a copy of its state.
                motion.probe_measurement(scan, candidates, dt)
            else:
                probe = copy.copy(motion)
                for field in ('corridor', 'outer_wall', 'turn_goal', 'exit_width_change'):
                    setattr(probe, field, copy.deepcopy(getattr(motion, field)))
                probe._measurement(scan, candidates, dt)
        except (ValueError, KeyError, TypeError):
            return None
        return 'left_turn_current_geometry'

    @staticmethod
    def turn_neutral_scan_bounded(scan):
        """The existing neutral-wait floor also applies while requesting neutral."""
        ranges = scan.get('ranges')
        return (isinstance(ranges, list) and len(ranges) == 360
                and not any(r is not None and (type(r) not in (int, float)
                    or not math.isfinite(r) or not .02 <= r <= 12) for r in ranges)
                and sum(r is not None for r in ranges) >= COAST_MIN_VALID_POINTS)

    @staticmethod
    def turn_front_evidence_matches(scan, clearance, front_lane=None, side_walls=False):
        evidence = front_gap_evidence(scan['ranges'], bridge=True, front_lane=front_lane, side_walls=side_walls)
        if any(key in clearance and key not in evidence
               for key in ('front_wall_projected_bins', 'front_wall_projection')):
            return None
        return evidence if all(clearance.get(key) == value for key, value in evidence.items()) else None

    def turn_quality_hold_eligible(self, session, *, route_entry=False):
        """Quality may permit neutral steering continuity, never powered motion.

        A front gap may exceed the existing consecutive-gap limit only while
        its unbridged count meets the existing neutral-entry count limit.
        Default mode retains its original raw-count rule. Powered route quality
        separately permits at most 8 unbridged bins in runs of at most 5.
        Keep the failed quality report and motion_ready unchanged.
        """
        report = session['report']
        issues = set(report.get('quality_issues', []))
        clearance = report.get('clearance_current')
        scan = self.scan
        if (not isinstance(clearance, dict) or not isinstance(scan, dict)
                or type(scan.get('seq')) is not int or scan['seq'] < 0
                or type(clearance.get('scan_seq')) is not int
                or not issues <= {'scan_incomplete', 'front_sparse'}
                or clearance.get('scan_seq') != scan.get('seq')
                or set(clearance.get('quality_issues', [])) != issues):
            return False
        motion = session.get('turn_motion')
        route = (session.get('continue_route') is True and isinstance(motion, MANEUVER_TYPES)
                 and motion.continue_route is True)
        if route and not self.turn_neutral_scan_bounded(scan):
            return False
        if 'front_sparse' in issues:
            control = self.status.get('control', {})
            neutral_seq = session.get('coast_neutral_sequence')
            # Trial42 (explicit route only): front_sparse in drive may enter
            # the held-steering motor cut, and that coast may continue while
            # its neutral command is still pending; the alternative halt is
            # the same pending neutral but recenters while rolling. Otherwise
            # this narrower allowance only continues an adopted neutral.
            route_coast = (session.get('route_quality_coast') is True
                           and session.get('phase') == 'coast')
            if (not route_entry and not route_coast
                    and (session.get('phase') != 'coast' or type(neutral_seq) is not int
                         or control.get('motor') != 1500
                         or control.get('seq', -1) < neutral_seq)):
                return False
            ranges = scan.get('ranges')
            if not isinstance(ranges, list) or len(ranges) != 360:
                return False
            if route:
                evidence = self.turn_front_evidence_matches(scan, clearance,
                    *self.turn_front_walls(session, time.monotonic()))
                if evidence is None:
                    return False
                unknown = evidence['front_open_unknown_bins']
            else:
                unknown = [angle for angle in range(-30, 31) if ranges[angle % 360] is None]
                if unknown != clearance.get('front_unknown_bins'):
                    return False
            # Round 55 (Claude), explicit route only: entering a neutral wait
            # is not powered motion. Trial52 scan399 (7 open front bins, 13-bin
            # run, 333 returns) halted here once the orbited support was no
            # longer lost: the halt cuts the same power but recenters while
            # rolling and never recovers. The wait keeps power off until
            # quality is clean again; the 324-return floor still applies.
            if not route and len(unknown) > FRONT_MAX_UNKNOWN:
                return False
        return True

    def turn_quality_coast_active(self, session):
        """Eligible missing returns permit bounded neutral holding, never drive."""
        motion = session.get('turn_motion')
        held = getattr(motion, 'quality_coast_servo', None)
        control = self.status.get('control', {})
        neutral_seq = session.get('coast_neutral_sequence')
        return (session.get('maneuver_sequence') is True
                and session.get('phase') == getattr(motion, 'phase', None) == 'coast'
                and (getattr(motion, 'handover_observed', False) is True
                     or session.get('route_quality_coast') is True)
                and getattr(motion, 'first_pass_evidence', None) is None
                and getattr(motion, 'right_exit_since', None) is None
                and type(held) is int and 1500 < held <= SERVO_MAX
                and self.turn_quality_hold_eligible(session)
                and control.get('armed') is True and control.get('servo') == held
                and control.get('seq', -1) >= self.arm_sequence
                and (control.get('motor') == 1500
                     or (control.get('motor') in DRIVE_MOTORS
                         and (neutral_seq is None or control.get('seq', -1) < neutral_seq))))

    def turn_quality_wait_eligible(self, session):
        """Only current bounded missing-return evidence may retain neutral steering."""
        motion, control = session.get('turn_motion'), self.status.get('control', {})
        held = getattr(motion, 'quality_wait_servo', None)
        clearance, scan = session['report'].get('clearance_current'), self.scan
        issues = set(session['report'].get('quality_issues', []))
        neutral_seq = session.get('quality_wait_neutral_sequence')
        if (session.get('continue_route') is not True or not isinstance(motion, MANEUVER_TYPES)
                or getattr(motion, 'continue_route', False) is not True
                or session.get('phase') != 'quality_wait' or motion.phase != 'quality_wait'
                or not isinstance(clearance, dict) or not isinstance(scan, dict)
                or type(scan.get('seq')) is not int or scan['seq'] < 0
                or type(clearance.get('scan_seq')) is not int or clearance['scan_seq'] != scan['seq']
                or set(clearance.get('quality_issues', [])) != issues
                or not issues <= {'scan_incomplete', 'front_sparse'}
                or type(held) is not int
                or not (RIGHT_EXIT_MIN_PWM if session.get('quality_wait_kind') in ('post_pass_pause', 'recovery_hold')
                        else 1500) <= held <= SERVO_MAX
                or control.get('armed') is not True or not self.turn_wait_servo_matches(session, control)
                or control.get('seq', -1) < self.arm_sequence):
            return False
        neutral_ack = (type(neutral_seq) is int and control.get('seq', -1) >= neutral_seq
                       and control.get('motor') == 1500)
        # Pending neutral is tolerated only before its first ACK. Once ACKed,
        # positive motor feedback cannot be relabeled as continued waiting.
        # Round 58: a light-lane wait recorded by this service as entered
        # during a neutral coasting pulse already reads 1500 before its own
        # neutral command is ACKed; no other wait may use 1500 as pending.
        pending_motors = ((1500,)+DRIVE_MOTORS if session.get('quality_wait_entry_neutral') is True
                          else DRIVE_MOTORS)
        pending_neutral = (control.get('motor') in pending_motors  # 1550 after the first pass
                           and (neutral_seq is None or control.get('seq', -1) < neutral_seq))
        if not neutral_ack and not pending_neutral:
            return False
        # The same raw-return floor applies before and after neutral ACK.
        # Nulls remain unknown; neither this floor nor a bridge restores drive.
        if not self.turn_neutral_scan_bounded(scan):
            return False
        if 'front_sparse' in issues:
            evidence = self.turn_front_evidence_matches(scan, clearance,
                *self.turn_front_walls(session, time.monotonic()))
            if evidence is None:
                return False
            # Trial44: halting instead of a pending neutral would be the same
            # neutral but recentered while rolling. Round 55 (Claude): any
            # evidence-matched front gap may continue the wait (no power until
            # clean quality), entered on front_sparse or not.
        return True

    def turn_wait_servo_matches(self, session, control):
        """Actual servo equals the held wait command, or the one steering step
        before it while that newer command is still un-ACKed. Route waits may
        steer either way while the car still rolls (trial49/50), one step at
        a time inside the wait's held bounds; the motor stays at neutral."""
        motion = session.get('turn_motion')
        held = getattr(motion, 'quality_wait_servo', None)
        previous = getattr(motion, 'quality_wait_previous_servo', None)
        pending_seq = session.get('turn_servo_sequence')
        servo = control.get('servo')
        if type(held) is not int or type(servo) is not int:
            return False
        if servo == held:
            return True
        lower = RIGHT_EXIT_MIN_PWM if session.get('quality_wait_kind') in ('post_pass_pause', 'recovery_hold') else 1500
        return (type(previous) is int and servo == previous and previous != held
                and lower <= held <= SERVO_MAX and lower <= previous <= SERVO_MAX
                and session.get('continue_route') is True
                and type(pending_seq) is int and type(control.get('seq')) is int
                and control['seq'] < pending_seq)

    def turn_route_control(self, session, control):
        """Derive adoption from the current bridge feedback, never report flags."""
        neutral_seq = session.get('quality_wait_neutral_sequence')
        resume_seq = session.get('quality_resume_sequence')
        current = (control.get('armed') is True and type(control.get('seq')) is int
                   and control['seq'] >= self.arm_sequence and self.turn_wait_servo_matches(session, control))
        return {**control,
                'neutral_acked': bool(current and type(neutral_seq) is int
                                      and control['seq'] >= neutral_seq and control.get('motor') == 1500),
                'resume_acked': bool(current and type(resume_seq) is int
                                     and control['seq'] >= resume_seq and control.get('motor') == TRIAL_MOTOR)}

    def turn_quality_snapshot(self, session, control, now):
        """A bounded, exact scan at an event; no state/access data or per-tick log."""
        scan = self.scan
        return {'continue_route': True, 'observed_at': now,
                'scan': {'seq': scan['seq'], 'at_ms': scan['at_ms'], 'received_at': self.scan_at,
                         'frame_id': scan.get('frame_id'), 'ranges': list(scan['ranges'])},
                'control': {key: control.get(key) for key in ('tick', 'seq', 'motor', 'servo', 'armed',
                            'command_acked', 'neutral_acked', 'resume_acked')},
                'compact_target': copy.deepcopy(session['turn_motion'].compact_target),
                'clearance': copy.deepcopy(session['report'].get('clearance_current')),
                'drive_since': session['turn_motion'].drive_since,
                'session_deadline': session['deadline']}

    def turn_tick(self, session, now, motion_ready):
        """One trial owner; no rear exemption, segment restart or navigation completion."""
        report = session['report']
        control = self.status.get('control', {})
        motion = session['turn_motion']
        route = (session.get('continue_route') is True and isinstance(motion, MANEUVER_TYPES)
                 and getattr(motion, 'continue_route', False) is True)
        # Round y2: a wait at the traffic light (the car standing at neutral)
        # moves the total deadline on as it moves the drive clock.
        credit = (report.get('turn') or {}).get('light_wait_credit_s') or 0.
        if route and session.get('phase') != 'coast':
            # Waiting never starts a new segment budget or pauses the original
            # cumulative drive clock. A deadline wins over same-tick recovery.
            if now >= session['deadline']+credit:
                self.halt('turn_total_deadline')
                return
            if motion.drive_since is not None and now-motion.drive_since+1e-9 >= motion.max_drive_s:
                self.halt('maneuver_cumulative_drive_timeout')
                return
        neutral_wait = (not motion_ready and session.get('phase') == motion.phase == 'presteer'
            and control.get('armed') is True and control.get('seq', -1) >= self.arm_sequence
            and type(control.get('motor')) is int and control['motor'] == 1500
            and report.get('current_pwm') == 1500
            and set(report.get('quality_issues', [])) <= {'front_sparse'}
            and session['recovery'].waiting)
        if not motion_ready and not neutral_wait:
            pending_servo = session['turn_servo_sequence']
            turn_control = {**control, 'command_acked': pending_servo is None
                            or control.get('seq', -1) >= pending_servo}
            if route and session.get('phase') == motion.phase == 'quality_wait':
                if not self.turn_quality_wait_eligible(session):
                    self.halt('turn_perception_unavailable')
                    return
            elif (route and session.get('phase') == motion.phase == 'drive'
                    and control.get('seq', -1) >= self.arm_sequence
                    and set(report.get('quality_issues', []))
                    and set(report.get('quality_issues', [])) <= {'scan_incomplete', 'front_sparse'}
                    and self.turn_quality_hold_eligible(session, route_entry=True)
                    and motion.begin_quality_wait(now, turn_control,
                        scan={**self.scan, 'received_at': self.scan_at})):
                # Trial44: bounded front_sparse (front unknown <= limit) may also
                # use the single neutral wait after handover, not only scans
                # with missing returns elsewhere.
                session['phase'] = report['phase'] = 'quality_wait'
                session['quality_wait_neutral_sequence'] = None
                session['quality_resume_sequence'] = None
                session['quality_wait_kind'] = 'orbit_wait'
                session['quality_wait_entry_neutral'] = False
                session['quality_wait_front_sparse_entry'] = 'front_sparse' in report['quality_issues']
                report['quality_wait_trigger'] = {
                    'scan_seq': self.scan['seq'], 'source_at_ms': self.scan['at_ms'],
                    'quality_issues': list(report['quality_issues']), 'adopted_servo': control['servo'],
                    'control_tick': control['tick'], 'control_seq': control['seq'],
                    'motor_command': 1500, 'existing_arm_sequence': self.arm_sequence}
                report['quality_wait_snapshot'] = self.turn_quality_snapshot(session,
                    self.turn_route_control(session, turn_control), now)
            elif (route and session.get('phase') == motion.phase == 'drive'
                    and control.get('seq', -1) >= self.arm_sequence
                    and set(report.get('quality_issues', []))
                    and set(report.get('quality_issues', [])) <= {'scan_incomplete', 'front_sparse'}
                    and self.turn_quality_hold_eligible(session, route_entry=True)
                    and motion.begin_left_turn_quality_pause(now, turn_control,
                        scan={**self.scan, 'received_at': self.scan_at})):
                # Trial44: one bounded neutral pause before target handover; the
                # same server wait gates, neutral/resume ACKs and budgets apply.
                session['phase'] = report['phase'] = 'quality_wait'
                session['quality_wait_neutral_sequence'] = None
                session['quality_resume_sequence'] = None
                session['quality_wait_kind'] = 'left_turn_pause'
                session['quality_wait_entry_neutral'] = False
                session['quality_wait_front_sparse_entry'] = 'front_sparse' in report['quality_issues']
                report['left_turn_pause_trigger'] = {
                    'scan_seq': self.scan['seq'], 'source_at_ms': self.scan['at_ms'],
                    'quality_issues': list(report['quality_issues']), 'adopted_servo': control['servo'],
                    'control_tick': control['tick'], 'control_seq': control['seq'],
                    'motor_command': 1500, 'existing_arm_sequence': self.arm_sequence,
                    'front_unknown_bins': list((report.get('clearance_current') or {}).get('front_unknown_bins', []))}
                report['left_turn_pause_snapshot'] = self.turn_quality_snapshot(session,
                    self.turn_route_control(session, turn_control), now)
            elif (route and session.get('phase') == motion.phase == 'drive'
                    and control.get('seq', -1) >= self.arm_sequence
                    and set(report.get('quality_issues', []))
                    and set(report.get('quality_issues', [])) <= {'scan_incomplete', 'front_sparse'}
                    and self.turn_quality_hold_eligible(session, route_entry=True)
                    and motion.begin_post_pass_quality_pause(now, turn_control,
                        scan={**self.scan, 'received_at': self.scan_at})):
                # Self-recovery after the first pass: pause at neutral holding
                # the ACKed command, re-check, resume; no halt on one bad frame.
                session['phase'] = report['phase'] = 'quality_wait'
                session['quality_wait_neutral_sequence'] = None
                session['quality_resume_sequence'] = None
                session['quality_wait_kind'] = 'post_pass_pause'
                session['quality_wait_entry_neutral'] = ((motion.route_stage == 'light_lane'
                                                          or (motion.route_stage == 'light_entry'
                                                              and (report.get('turn') or {}).get('light_stop_active') is True))
                                                         and control.get('motor') == 1500)
                session['quality_wait_front_sparse_entry'] = 'front_sparse' in report['quality_issues']
                report['post_pass_pause_trigger'] = {
                    'scan_seq': self.scan['seq'], 'source_at_ms': self.scan['at_ms'],
                    'quality_issues': list(report['quality_issues']), 'adopted_servo': control['servo'],
                    'route_stage': motion.route_stage, 'control_seq': control['seq']}
            elif (route and session.get('phase') == motion.phase == 'drive'
                    and control.get('seq', -1) >= self.arm_sequence
                    and set(report.get('quality_issues', []))
                    and set(report.get('quality_issues', [])) <= {'scan_incomplete', 'front_sparse'}
                    and self.turn_quality_hold_eligible(session, route_entry=True)
                    and motion.begin_route_quality_coast(now, turn_control)):
                # Trial41/42: a refused wait or front_sparse halted and centered
                # while rolling, in orbit entry and in the left turn. Cut motor,
                # hold the adopted left; no resume (terminal coast). Front
                # unknowns above the existing count limit still halt.
                session['route_quality_coast'] = True
                self.begin_coast('turn_perception_unavailable', now)
                report['quality_coast_trigger'] = {
                    'scan_seq': self.scan['seq'], 'source_at_ms': self.scan['at_ms'],
                    'quality_issues': list(report['quality_issues']),
                    'adopted_servo': control['servo'], 'control_tick': control['tick'],
                    'control_seq': control['seq'], 'motor_command': 1500,
                    'hold_max_s': COAST_MAX_S, 'positive_motor_restore_allowed': False,
                    'route_wait_refusal': copy.deepcopy(getattr(motion, 'quality_wait_refusal', None)),
                    'handover_observed': motion.handover_observed,
                    'front_unknown_bins': list((report.get('clearance_current') or {}).get('front_unknown_bins', []))}
            elif (not route and session.get('maneuver_sequence') is True
                    and session.get('phase') == motion.phase == 'drive'
                    and control.get('seq', -1) >= self.arm_sequence
                    and set(report.get('quality_issues', [])) == {'scan_incomplete'}
                    and self.turn_quality_hold_eligible(session)
                    and motion.begin_quality_coast(now, turn_control)):
                # Trial20 centered immediately on incomplete returns while the
                # vehicle could still be coasting. Keep only its already ACKed
                # left steering and cut motor now. Other faults still halt.
                self.begin_coast('turn_perception_unavailable', now)
                report['quality_coast_trigger'] = {
                    'scan_seq': self.scan['seq'], 'source_at_ms': self.scan['at_ms'],
                    'quality_issues': list(report['quality_issues']),
                    'adopted_servo': control['servo'], 'control_tick': control['tick'],
                    'control_seq': control['seq'], 'motor_command': 1500,
                    'hold_max_s': COAST_MAX_S, 'positive_motor_restore_allowed': False}
            elif (route and session.get('phase') == motion.phase == 'drive'
                    and motion.route_stage in POST_PASS_STAGES and motion.first_pass_evidence is not None
                    and turn_control.get('command_acked') is not True
                    and _number(session.get('turn_servo_sent_at'))
                    and 0 <= now-session['turn_servo_sent_at'] < QUALITY_PAUSE_ACK_GRACE_S
                    and set(report.get('quality_issues', []))
                    and set(report.get('quality_issues', [])) <= {'scan_incomplete', 'front_sparse'}
                    and self.turn_quality_hold_eligible(session, route_entry=True)):
                # Round 76: the post-pass pause needs the steering command
                # ACKed; the bad frame came while the last 40 PWM step was in
                # flight and the route halted. Wait for that ACK (no new
                # command, no halt) up to the grace, then pause or halt.
                report['quality_pause_ack_wait'] = {'scan_seq': self.scan['seq'],
                    'pending_sequence': session.get('turn_servo_sequence'),
                    'pending_age_s': now-session['turn_servo_sent_at'],
                    'quality_issues': list(report['quality_issues'])}
                return
            elif not self.turn_quality_coast_active(session):
                self.halt('turn_perception_unavailable')
                return
        if session.get('phase') == 'coast':
            self.coast_tick(session, now, motion_ready, report['servo'])
            return
        if route and session.get('phase') == 'quality_wait' and not self.turn_quality_wait_eligible(session):
            self.halt('turn_quality_wait_feedback_changed')
            return
        if now >= session['deadline']+credit:
            self.halt('turn_total_deadline')
            return
        if not control.get('armed') or control.get('seq', -1) < self.arm_sequence:
            if route and (session.get('phase') != 'presteer' or report.get('observed_armed')
                          or getattr(motion, 'handover_observed', False)):
                self.halt('turn_bridge_locked_or_arm_feedback_lost')
            return
        report['observed_armed'] = True
        report['observed_pwm'] |= control.get('motor') == TRIAL_MOTOR
        pending_servo = session['turn_servo_sequence']
        turn_control = {**control, 'command_acked': pending_servo is None or control.get('seq', -1) >= pending_servo}
        scan = {**self.scan, 'received_at': self.scan_at} if session.get('maneuver_sequence') else self.scan
        update_options = {}
        if route:
            turn_control = self.turn_route_control(session, turn_control)
            if session.get('quality_resume_sequence') is not None:
                report['quality_resume_ack'] = turn_control['resume_acked']
            clearance = report.get('clearance_current') or {}
            update_options = {'quality_clear': bool(clearance.get('motion_ready') is True
                              and not report.get('quality_issues') and clearance.get('scan_seq') == self.scan['seq']),
                              'quality_resume_ready': motion_ready is True}
        decision = motion.update(scan, report['sensor_ages']['lidar'], now, turn_control,
                                 safe=True, presteer_wait=neutral_wait, **update_options)
        report['turn'] = decision
        report['physical_steering_confirmed'] = False
        report['observed_alignment'] = decision['observed_alignment']
        report['alignment_evidence'] = decision['alignment_evidence']
        report['entry_confirmed'] = decision['entry_confirmed']
        report['turn_stage'] = decision['turn_stage']
        self.record_compact_target_decision(session, decision)
        if decision['lock_requested']:
            self.halt(decision['reason'])
            return
        if neutral_wait and (decision['phase'] != 'presteer' or decision['motor'] != 1500
                             or decision['servo'] != report['servo']):
            raise ValueError('invalid_turn_presteer_wait_output')
        if decision['stop_requested']:
            self.begin_coast(decision['reason'], now)
            self.coast_tick(session, now, True, decision['servo'])
            return
        if route and session.get('phase') == 'drive' and decision['phase'] == 'quality_wait':
            # Motion-initiated self-recovery (target lost in the orbit, or a
            # recoverable stop after the first pass): the same neutral wait
            # gates, ACK sequences and output checks apply from this tick.
            session['quality_wait_neutral_sequence'] = None
            session['quality_resume_sequence'] = None
            session['quality_wait_kind'] = ('recovery_hold' if getattr(motion, 'neutral_pause_kind', None) == 'recovery'
                                            else 'orbit_wait')
            session['quality_wait_entry_neutral'] = ((getattr(motion, 'route_stage', None) == 'light_lane'
                                                      or (getattr(motion, 'route_stage', None) == 'light_entry'
                                                          and decision.get('light_stop_active') is True))
                                                     and control.get('motor') == 1500)
            session['quality_wait_front_sparse_entry'] = False
            report['recovery_hold_trigger'] = {'scan_seq': self.scan['seq'], 'reason': decision.get('reason'),
                'route_stage': decision.get('route_stage'), 'held_servo': decision['servo'],
                'recovery_count': decision.get('recovery_count')}
        session['phase'] = report['phase'] = decision['phase']
        motor, servo = decision['motor'], decision['servo']
        right_exit = (session.get('maneuver_sequence') is True and isinstance(motion, MANEUVER_TYPES)
                      and motion.first_pass_evidence is not None
                      and motion.right_exit_center_ack is not None
                      and decision['turn_stage'] == 'right_exit')
        route_center = decision.get('route_center_ack')
        route_stage = decision.get('route_stage')
        route_right = (route and decision['phase'] == 'drive' and motion.phase == 'drive'
            and route_stage == getattr(motion, 'route_stage', None)
            and decision.get('route_right_output_authorized') is True
            and decision.get('quality_resume_pending') is False
            and type(control.get('servo')) is int and control['servo'] <= 1500
            and isinstance(route_center, dict)
            and route_center.get('servo') == 1500
            # Round 82: the coasting light lane may prove centre at neutral
            # (car runs 80/81: right blocked while coasting, left-board contact).
            and (route_center.get('motor') in DRIVE_MOTORS
                 or (route_stage == 'light_lane' and route_center.get('motor') == 1500)
                 # Round y2: the light stop coasts from the light entry on.
                 or (route_stage == 'light_entry' and decision.get('light_stop_active') is True
                     and route_center.get('motor') == 1500))
            and type(route_center.get('seq')) is int
            and self.arm_sequence <= route_center['seq'] <= control.get('seq', -1)
            and type(route_center.get('tick')) is int and 0 <= route_center['tick'] <= control.get('tick', -1)
            and ((motion.first_pass_evidence is not None
                  and ((route_stage in ('right_align', 'corridor_follow') and motion.right_exit_center_ack is not None)
                       or (route_stage == 'second_orbit' and getattr(motion, 'second_center_ack', None) is not None)
                       or route_stage in ('light_turn', 'light_lane')
                       # Round 64: open-course stages after the first loop.
                       or (route_stage in OPEN_STAGES and getattr(motion, 'entry_kind', None) == 'lane')))
                 # Round 64: start-lane wall corrections (start-zone entry only).
                 or (route_stage == 'start_lane' and getattr(motion, 'entry_kind', None) == 'lane'
                     and motion.first_pass_evidence is None and not motion.handover_observed)))
        # New route output always uses its current continuous center proof;
        # the legacy first-exit ACK cannot authorize a later phase on its own.
        right_exit = route_right if route else right_exit
        # A post-pass pause / recovery hold keeps (and may steer within) its
        # held bounds, which already include the route's right range.
        right_hold = (route and decision['phase'] == 'quality_wait'
                      and session.get('quality_wait_kind') in ('post_pass_pause', 'recovery_hold'))
        # Round 64: the resume ACK step of such a pause keeps that same held
        # command (checked below against quality_wait_servo with 1560); a held
        # right command must not turn a valid resume into a halt.
        right_hold = right_hold or (route and decision.get('quality_resume_pending') is True
                                    and session.get('quality_wait_kind') in ('post_pass_pause', 'recovery_hold')
                                    and servo == getattr(motion, 'quality_wait_servo', None))
        minimum_servo = RIGHT_EXIT_MIN_PWM if right_exit or right_hold else 1500
        # Route mode after the first pass drives at the operator's manual
        # forward PWM (slow section); every other output keeps 1500/1560.
        slow_allowed = (route and decision['phase'] == 'drive'
                        and ((route_stage in POST_PASS_STAGES and motion.first_pass_evidence is not None)
                             or (route_stage == 'first_target' and motion.handover_observed is True)
                             or (route_stage == 'start_lane' and getattr(motion, 'entry_kind', None) == 'lane'))
                        and decision.get('quality_resume_pending') is False)
        # Round 100: the start-zone lane launch may use 1600, before any
        # handover or pass and outside a resume only.
        launch_allowed = (route and decision['phase'] == 'drive' and route_stage == 'start_lane'
                          and getattr(motion, 'entry_kind', None) == 'lane'
                          and motion.first_pass_evidence is None and not motion.handover_observed
                          and decision.get('quality_resume_pending') is False)
        # Round y18: the launch after green in the light lane may use 1580 (y20: 1600), while it lasts.
        light_launch_allowed = (route and decision['phase'] == 'drive' and route_stage == 'light_lane'
                                and getattr(motion, '_light_launch_until', None) is not None
                                and decision.get('quality_resume_pending') is False)
        # Round y22: the finish brake after the light (light lane only).
        brake_allowed = (route and decision['phase'] == 'drive' and route_stage == 'light_lane'
                         and isinstance(getattr(motion, 'light_stop_evidence', None), dict)
                         and 'go' in motion.light_stop_evidence
                         and decision.get('quality_resume_pending') is False)
        allowed_motors = (1500, TRIAL_MOTOR, ROUTE_SLOW_MOTOR) if slow_allowed else (1500, TRIAL_MOTOR)
        if launch_allowed:
            allowed_motors += (START_LAUNCH_MOTOR, STRAIGHT_MOTOR)  # round y23: the start lane's straight
        # Round y23: the transfer's straight push.
        if (route and decision['phase'] == 'drive' and route_stage == 'open_transfer'
                and decision.get('quality_resume_pending') is False):
            allowed_motors += (STRAIGHT_MOTOR,)
        if light_launch_allowed:
            allowed_motors += (LIGHT_LAUNCH_MOTOR,)
        if brake_allowed:
            allowed_motors += (LANE_BRAKE_MOTOR,)
        if motor not in allowed_motors or not minimum_servo <= servo <= SERVO_MAX:
            raise ValueError('invalid_turn_trial_output')
        if route and decision['phase'] == 'quality_wait' and (motor != 1500 or servo != motion.quality_wait_servo):
            raise ValueError('invalid_turn_quality_wait_output')
        if route and decision.get('quality_resume_pending') is True and (
                motor != TRIAL_MOTOR or servo != motion.quality_wait_servo):
            raise ValueError('invalid_turn_quality_resume_output')
        resume_key = {'left_turn_pause': 'left_turn_pause_resume_snapshot',
                      'post_pass_pause': 'post_pass_pause_resume_snapshot',
                      'recovery_hold': 'recovery_hold_resume_snapshot'}.get(session.get('quality_wait_kind'),
                                                                            'quality_resume_snapshot')
        if (route and turn_control['resume_acked'] and session.get('quality_resume_sequence') is not None
                and resume_key not in report and not decision.get('lock_requested')):
            report[resume_key] = self.turn_quality_snapshot(session, turn_control, now)
        changed = servo != session['turn_last_servo']
        if changed:
            report['steering_changes'] += 1
        report['servo'], report['current_pwm'] = servo, motor
        self.emit('drive', motor, servo, control['tick'])
        if route and decision['phase'] == 'quality_wait':
            if session.get('quality_wait_neutral_sequence') is None:
                session['quality_wait_neutral_sequence'] = self.sequence
            report['quality_wait_neutral_ack'] = turn_control['neutral_acked']
        if route and decision.get('quality_resume_pending') is True:
            if session.get('quality_resume_sequence') is None:
                session['quality_resume_sequence'] = self.sequence
            report['quality_resume_ack'] = turn_control['resume_acked']
        if changed:
            session['turn_last_servo'], session['turn_servo_sequence'] = servo, self.sequence
            session['turn_servo_sent_at'] = now
        if neutral_wait:
            report['recovery_ticks'] += 1
        if decision['phase'] == 'presteer':
            report['presteer_ticks'] += 1
        elif motor > 1500:
            report['motion_ticks'] += 1
        if motor > 1500:
            report['drive_ticks'] += 1

    @staticmethod
    def record_compact_target_decision(session, decision):
        if session.get('maneuver_sequence'):
            session['report'].update(trial_scope=COMPACT_TARGET_TRIAL_SCOPE, semantic_class='unknown',
                left_turn_servo_cap=SERVO_MAX,
                competition_supported=False, completed=False, compact_target=decision.get('compact_target'),
                handover_observed=bool(decision.get('handover_observed')),
                orbit_entry_elapsed_s=decision.get('orbit_entry_elapsed_s', 0.))
            if session.get('continue_route') is True:
                for key in ('continue_route', 'route_stage', 'quality_wait_active', 'quality_wait_servo',
                            'quality_wait_evidence', 'quality_wait_used', 'quality_resume_pending', 'second_target',
                            'left_turn_pause_used', 'left_turn_pause_evidence', 'left_turn_pause_geometry_error',
                            'role_distinct_evidence', 'route_right_output_authorized',
                            'route_center_ack', 'route_alignment_evidence', 'second_center_ack',
                            'second_pass_evidence', 'second_acquisition_reason', 'route_events',
                            'two_target_observed_pass_complete'):
                    session['report'][key] = decision.get(key)

    def configure(self, data):
        with self.lock:
            if self.owner or self.status.get('control', {}).get('armed'):
                raise ValueError('stop and lock before editing PWM')
            ranges = {'forward': (1500, 1620), 'reverse': (1350, 1500), 'left': (1500, MANUAL_SERVO_MAX), 'right': (MANUAL_SERVO_MIN, 1500)}
            if set(data) != set(ranges):
                raise ValueError('four PWM settings required')
            for k, (lo, hi) in ranges.items():
                if type(data[k]) is not int or not lo <= data[k] <= hi:
                    raise ValueError(k + ' is outside server limits')
            self.settings = dict(data)
            return self.settings

    def camera(self):
        cap = None
        try:
            if not self.args.demo:
                check = subprocess.run(['fuser', self.args.camera], capture_output=True, timeout=3)
                if check.returncode != 1:
                    raise RuntimeError('camera busy or owner check failed')
                import cv2
                cap = cv2.VideoCapture(self.args.camera, cv2.CAP_V4L2)
                if not cap.isOpened():
                    raise RuntimeError('camera open failed')
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            last_capture = 0.
            while not self.stop.is_set():
                if cap is not None:
                    if not cap.grab():
                        raise RuntimeError('camera read failed')
                    captured_at = time.monotonic()
                    # Drain the USB stream but only decode frames the console publishes.
                    if captured_at - last_capture < .1:
                        continue
                    ok, frame = cap.retrieve()
                    if not ok:
                        raise RuntimeError('camera read failed')
                    ok, image = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    if not ok:
                        raise RuntimeError('JPEG failed')
                    image = image.tobytes()
                else:
                    image = b'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="480"><rect width="640" height="480" fill="#162d35"/><text x="130" y="250" font-size="32" fill="#76e7c0">DEMO / NO VEHICLE</text></svg>'
                    time.sleep(.1)
                    captured_at = time.monotonic()
                with self.lock:
                    self.jpeg = image
                    self.camera_at = captured_at
                    self.camera_seq += 1
                    sequence = self.camera_seq
                    diagnostic_frame = (self.vision and cap is not None and self.owner is None
                                        and self.auto_session is None and captured_at < self.vision_preview_until)
                if diagnostic_frame:
                    self.vision.submit(image, captured_at, sequence)
                last_capture = captured_at
        except Exception as error:
            self.camera_failure(error)
        finally:
            if cap is not None:
                cap.release()

    def camera_failure(self, error):
        with self.lock:
            self.errors['camera'] = str(error)
            if self.auto_session is None or self.auto_session.get('turn_trial') is not True:
                self.halt('camera_failed')

    def saved_files(self):
        return sorted(x.name for x in self.output.iterdir() if x.suffix in ('.zip', '.jpg', '.png', '.svg'))[-30:]

    def control_state(self):
        """Small browser reply; no route preview, image or scan serialization."""
        with self.lock:
            now = time.monotonic()
            control = self.status.get('control', {})
            return {'demo': self.args.demo, 'boot': self.boot,
                    'status': {'control': {k: control[k] for k in ('armed', 'motor', 'servo', 'tick', 'seq', 'reason') if k in control}},
                    'settings': dict(self.settings), 'reverse_enabled': self.args.allow_reverse,
                    'healthy': self.healthy(), 'owner': self.owner, 'last_stop': self.last_stop,
                    'ages': {'camera': now-self.camera_at, 'lidar': now-self.scan_at, 'control': now-self.control_at},
                    'errors': dict(self.errors), 'recording': self.record is not None,
                    'saving': self.saving, 'record_error': self.record_error,
                    'autonomy': {'mode': self.control_mode, 'epoch': self.control_epoch}}

    def vision_preview(self):
        if not self.vision:
            return {'enabled': False}
        with self.lock:
            if self.owner is not None or self.auto_session is not None:
                return {'enabled': True, 'paused': True, 'result': None}
            # The open diagnostic panel polls twice a second. A closed tab needs no inference.
            self.vision_preview_until = time.monotonic() + 2.
        return self.vision.snapshot()

    def camera_preview(self):
        """Low-bandwidth display; photo() still saves the original JPEG."""
        with self.lock:
            image, age = self.jpeg, time.monotonic()-self.camera_at
        if image is None or age >= 1:
            raise ValueError('camera stale')
        if self.args.demo:
            return image, 'image/svg+xml'
        import cv2
        import numpy as np
        frame = cv2.imdecode(np.frombuffer(image, dtype=np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if frame is None:
            raise ValueError('camera JPEG decode failed')
        frame = cv2.resize(frame, (240, 180), interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 45])
        if not ok:
            raise ValueError('camera preview encode failed')
        return encoded.tobytes(), 'image/jpeg'

    def state(self, initial_presteer_pwm=None, trial_mode='turn-left', continue_route=False):
        # Directory I/O has no control-state authority and must not delay the
        # shared sensor/control lock used by the autonomous watchdog.
        files = self.saved_files()
        with self.lock:
            now = time.monotonic()
            return {'demo': self.args.demo, 'boot': self.boot, 'status': self.status, 'settings': self.settings,
                    'reverse_enabled': self.args.allow_reverse, 'healthy': self.healthy(),
                    'ages': {'camera': now - self.camera_at, 'lidar': now - self.scan_at, 'control': now - self.control_at},
                    'errors': dict(self.errors), 'recording': self.record is not None, 'saving': self.saving,
                    'record_error': self.record_error, 'owner': self.owner, 'last_stop': self.last_stop,
                    'autonomy': self.autonomy_status(initial_presteer_pwm=initial_presteer_pwm,
                                                    trial_mode=trial_mode, continue_route=continue_route),
                    'files': files}

    def storage_available(self):
        total = sum(x.stat().st_size for x in self.output.rglob('*') if x.is_file())
        return total < 2 * 1024**3 and shutil.disk_usage(self.output).free > 512 * 1024**2

    def start_record(self):
        with self.lock:
            if self.record or self.saving:
                raise ValueError('recording or saving already active')
            if not self.healthy():
                raise ValueError('sensors not ready')
            if not self.storage_available():
                raise ValueError('recording storage full; download and clear old files on vehicle')
            name = time.strftime('%Y%m%d-%H%M%S') + '-' + secrets.token_hex(3)
            folder = self.output / name
            folder.mkdir(mode=0o700)
            self.record = {'folder': folder, 'started': time.monotonic(), 'frames': 0, 'bytes': 0, 'last_camera': -1, 'last_scan': -1}
            self.record_error = None
            return {'name': name}

    def finish_record(self):
        with self.lock:
            rec = self.record
            if not rec:
                return {'ok': True}
            self.record = None
            self.saving = True
            saved_events = list(self.events)
            saved_settings = dict(self.settings)
        try:
            with self.storage_lock:
                folder = rec['folder']
                (folder / 'control-events.json').write_text(json.dumps(saved_events, ensure_ascii=False))
                (folder / 'metadata.json').write_text(json.dumps({'created_unix_s': time.time(), 'duration_s': time.monotonic() - rec['started'], 'frames': rec['frames'], 'camera_format': 'SVG demo' if self.args.demo else 'JPEG sequence at up to 10 fps', 'lidar': 'raw visualization bins, NOT navigation-certified', 'clock': 'host receive monotonic; not hardware synchronized', 'settings': saved_settings, 'record_error': self.record_error}, ensure_ascii=False, indent=2))
                temporary = self.output / (folder.name + '.zip.part')
                with zipfile.ZipFile(temporary, 'w', compression=zipfile.ZIP_STORED) as z:
                    for file in folder.iterdir():
                        z.write(file, file.name)
                final = temporary.with_suffix('')
                temporary.rename(final)
                shutil.rmtree(folder)
            return {'file': final.name}
        except Exception as error:
            self.record_error = str(error)
            raise
        finally:
            self.saving = False

    def recorder(self):
        while not self.stop.wait(.1):
            finish = False
            try:
                with self.storage_lock:
                    with self.lock:
                        rec = self.record
                        if rec is None:
                            continue
                        image, seq, scan = self.jpeg, self.camera_seq, self.scan
                        camera_at, scan_at = self.camera_at, self.scan_at
                    now = time.monotonic()
                    if image and seq != rec['last_camera'] and now - camera_at < 1:
                        ext = 'svg' if self.args.demo else 'jpg'
                        (rec['folder'] / f'camera-{rec["frames"]:06d}.{ext}').write_bytes(image)
                        with (rec['folder'] / 'frames.jsonl').open('a') as f:
                            f.write(json.dumps({'frame': rec['frames'], 'seq': seq, 'received_monotonic_s': camera_at}) + '\n')
                        rec['frames'] += 1
                        rec['bytes'] += len(image)
                        rec['last_camera'] = seq
                    if scan and scan['seq'] != rec['last_scan'] and now - scan_at < 1:
                        row = json.dumps({'received_monotonic_s': scan_at, **scan}) + '\n'
                        with (rec['folder'] / 'lidar.jsonl').open('a') as f:
                            f.write(row)
                        rec['bytes'] += len(row)
                        rec['last_scan'] = scan['seq']
                    finish = now - rec['started'] >= 60 or rec['bytes'] >= 250 * 1024**2
                    if rec['frames'] % 20 == 0 and not self.storage_available():
                        self.record_error = 'storage quota / free space limit'
                        finish = True
            except Exception as error:
                self.record_error = str(error)
                finish = True
            if finish:
                try:
                    self.finish_record()
                except Exception:
                    pass

    def snapshot(self):
        with self.lock:
            if not self.healthy():
                raise ValueError('no fresh sensor data')
            image, scan, status = self.jpeg, dict(self.scan), dict(self.status)
        name = time.strftime('snapshot-%Y%m%d-%H%M%S-') + secrets.token_hex(3) + '.zip'
        with self.storage_lock:
            if not self.storage_available():
                raise ValueError('storage full')
            temporary = self.output / (name + '.part')
            with zipfile.ZipFile(temporary, 'w') as z:
                z.writestr('camera.svg' if self.args.demo else 'camera.jpg', image)
                z.writestr('lidar.json', json.dumps(scan))
                z.writestr('status.json', json.dumps(status))
                dots = []
                for angle, distance in enumerate(scan['ranges']):
                    if distance is not None:
                        # Display forward up, left left; N10 factory y=-r*sin(angle).
                        x = 320 + math.sin(math.radians(angle)) * distance * 24
                        y = 320 - math.cos(math.radians(angle)) * distance * 24
                        dots.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2" fill="#68e6be"/>')
                z.writestr('lidar.svg', '<svg xmlns="http://www.w3.org/2000/svg" width="640" height="640"><rect width="640" height="640" fill="#10252d"/>' + ''.join(dots) + '</svg>')
            temporary.rename(self.output / name)
        return {'file': name}

    def photo(self, kind):
        if kind == 'vision':
            state = self.vision.snapshot() if self.vision else None
            result = state.get('result') if state else None
            if not result or state.get('error') or result['age_ms'] >= 1500:
                raise ValueError('vision result unavailable or stale')
            payload = base64.b64decode(result['jpeg_base64'], validate=True)
            return self.write_photo('vision-' + str(result['sequence']), 'jpg', payload)
        if kind not in ('camera', 'lidar', 'combined'):
            raise ValueError('unknown photo type')
        with self.lock:
            now = time.monotonic()
            if kind != 'lidar' and (self.jpeg is None or now - self.camera_at >= 1):
                raise ValueError('camera frame stale')
            if kind != 'camera' and (self.scan is None or now - self.scan_at >= 1):
                raise ValueError('lidar frame stale')
            image, scan = self.jpeg, self.scan
        ext = 'jpg' if kind == 'camera' else 'png'
        if self.args.demo:
            if kind != 'camera':
                raise ValueError('PNG rendering requires vehicle OpenCV; demo camera SVG is available')
            ext = 'svg'
            payload = image
        elif kind == 'camera':
            payload = image
        else:
            import cv2
            import numpy as np
            radar = np.full((480, 640, 3), (36, 28, 13), dtype=np.uint8)
            for radius in range(2, 13, 2):
                cv2.circle(radar, (320, 255), radius * 18, (77, 65, 41), 1)
                cv2.putText(radar, str(radius) + 'm', (325, 255-radius*18+14), cv2.FONT_HERSHEY_SIMPLEX, .4, (158, 146, 120), 1)
            cv2.line(radar, (320, 20), (320, 465), (77, 65, 41), 1)
            cv2.line(radar, (30, 255), (610, 255), (77, 65, 41), 1)
            for angle, distance in enumerate(scan['ranges']):
                if distance is not None:
                    x = round(320 + math.sin(math.radians(angle))*distance*18)
                    y = round(255 - math.cos(math.radians(angle))*distance*18)
                    cv2.circle(radar, (x, y), 2, (188, 226, 114), -1)
            cv2.putText(radar, 'FRONT', (296, 18), cv2.FONT_HERSHEY_SIMPLEX, .45, (188, 226, 114), 1)
            cv2.circle(radar, (320, 255), 5, (188, 226, 114), -1)
            result = radar
            if kind == 'combined':
                camera = cv2.imdecode(np.frombuffer(image, dtype=np.uint8), cv2.IMREAD_COLOR)
                if camera is None:
                    raise ValueError('camera JPEG decode failed')
                result = np.vstack((np.full((40, 1280, 3), (36, 28, 13), dtype=np.uint8), np.hstack((cv2.resize(camera, (640,480)), radar))))
                cv2.putText(result, 'XT-STCAR | CAMERA + LIDAR | '+time.strftime('%Y-%m-%d %H:%M:%S'), (18,27), cv2.FONT_HERSHEY_SIMPLEX, .55, (230,240,240), 1)
            ok, encoded = cv2.imencode('.png', result)
            if not ok:
                raise ValueError('PNG encoding failed')
            payload = encoded.tobytes()
        return self.write_photo(kind, ext, payload)

    def write_photo(self, kind, ext, payload):
        name = kind+'-'+time.strftime('%Y%m%d-%H%M%S')+'-'+secrets.token_hex(3)+'.'+ext
        with self.storage_lock:
            if not self.storage_available():
                raise ValueError('storage full')
            temporary = self.output/(name+'.part')
            temporary.write_bytes(payload)
            temporary.rename(self.output/name)
        return {'file': name}

    def close(self):
        self.stop.set()
        self.halt('server_shutdown')
        if self.coast_worker is not None:
            self.coast_worker.close()
        if self.vision:
            self.vision.close()
        if hasattr(self, 'control'):
            self.control.stdin.close()  # Bridge independently observes EOF and sends neutral frames.
            try:
                self.control.wait(timeout=3)
            except subprocess.TimeoutExpired:
                pass  # Never kill the neutral-sending owner as an automatic fallback.
        if hasattr(self, 'lidar'):
            self.lidar.terminate()
        try:
            self.finish_record()
        except Exception:
            pass


def lan_read_paused(client_host, auto_session):
    """While an autonomous run owns the car, reads from LAN clients wait.

    User 2026-10-17 ("你跑脚本测试的时候可以屏蔽驾驶台"): the web page polls
    state/lidar/camera about 30 times a second; on the car one state reply
    takes 60-120 ms and shares the control lock and interpreter with the
    20 ms control ticks, which starved the run's heartbeat in round 64.
    Loopback clients (the run's CLI and evidence observer) are unaffected,
    and every POST (the page's stop button) is still served.
    """
    try:
        loopback = ipaddress.ip_address(client_host).is_loopback
    except ValueError:
        loopback = False
    return auto_session is not None and not loopback


def serve(args):
    app = Console(args)
    limiter = threading.BoundedSemaphore(12)

    class Handler(BaseHTTPRequestHandler):
        # Reuse browser connections; a new TCP handshake must not be required
        # between a fresh state sample and its bounded control request.
        protocol_version = 'HTTP/1.1'

        def log_message(self, *_):
            pass  # URLs may contain the access token; never log them.

        def setup(self):
            super().setup()
            self.connection.settimeout(3)
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        def reply(self, status, body, content='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', content)
            self.send_header('Content-Length', str(len(body)))
            if self.close_connection:
                self.send_header('Connection', 'close')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Referrer-Policy', 'no-referrer')
            self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' blob:; style-src 'self'; script-src 'self'; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            supplied = self.headers.get('X-Control-Token', '') or parse_qs(urlsplit(self.path).query).get('token', [''])[0]
            return hmac.compare_digest(supplied, app.token)

        def do_GET(self):
            # GET has no body reader. Never parse an unexpected body as the
            # next request on a persistent connection.
            if self.headers.get('Transfer-Encoding') is not None or self.headers.get('Content-Length') is not None:
                self.close_connection = True
            if not limiter.acquire(False):
                self.reply(503, {'error': 'busy'})
                return
            try:
                path = urlsplit(self.path).path
                if path in ['/', '/app.js', '/style.css']:
                    file = ROOT / {'/': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css'}[path]
                    kind = {'/': 'text/html; charset=utf-8', '/app.js': 'text/javascript', '/style.css': 'text/css'}[path]
                    self.reply(200, file.read_bytes(), kind)
                    return
                if not self.authorized():
                    self.reply(403, {'error': 'access token required'})
                    return
                # A handler without a peer address counts as remote (paused).
                browser_read = self.headers.get('X-Console-Viewer') == '1'
                paused = lan_read_paused(getattr(self, 'client_address', ('',))[0], app.auto_session)
                if path != '/api/control-state' and (paused or (browser_read and app.auto_session is not None)):
                    self.reply(503, {'error': 'console_paused_during_autonomy'})
                    return
                if path == '/api/control-state':
                    self.reply(200, app.control_state())
                elif path == '/api/files':
                    self.reply(200, {'files': app.saved_files()})
                elif path == '/api/state':
                    query = parse_qs(urlsplit(self.path).query, keep_blank_values=True)
                    initial = query.get('initial_presteer_pwm')
                    mode = query.get('trial_mode')
                    route = query.get('continue_route')
                    if mode is not None and (len(mode) != 1 or mode[0] not in ('turn-left', 'turn-cone')):
                        self.reply(400, {'error': 'invalid_maneuver_trial_mode'})
                        return
                    if route is not None and (len(route) != 1 or route[0] not in ('true', 'false')
                                              or mode != ['turn-cone']):
                        self.reply(400, {'error': 'invalid_continue_route'})
                        return
                    if initial is None and mode is None and route is None:
                        self.reply(200, app.state())
                    else:
                        try:
                            initial_pwm = None
                            if initial is not None:
                                if len(initial) != 1 or not initial[0].isascii() or not initial[0].isdigit():
                                    raise ValueError('invalid_initial_presteer_pwm')
                                initial_pwm = validate_initial_presteer_pwm(int(initial[0]))
                                if mode is not None and mode[0] == 'turn-cone':
                                    initial_pwm = validate_maneuver_initial_pwm(initial_pwm)
                        except ValueError as error:
                            self.reply(400, {'error': str(error)})
                            return
                        self.reply(200, app.state(initial_presteer_pwm=initial_pwm,
                                                  trial_mode=mode[0] if mode is not None else 'turn-left',
                                                  continue_route=route == ['true']))
                elif path == '/api/vision':
                    self.reply(200, app.vision_preview())
                elif path == '/api/lidar':
                    with app.lock:
                        snapshot = {'scan': app.scan, 'age_s': time.monotonic() - app.scan_at}
                    if parse_qs(urlsplit(self.path).query).get('preview') == ['1'] and snapshot['scan']:
                        scan = snapshot['scan']
                        snapshot['scan'] = {k: scan.get(k) for k in ('seq', 'ranges', 'valid_fraction', 'calibration')}
                    self.reply(200, snapshot)
                elif path == '/camera-preview.jpg':
                    try:
                        image, content = app.camera_preview()
                        self.reply(200, image, content)
                    except ValueError as error:
                        self.reply(503, {'error': str(error)})
                elif path == '/camera.jpg':
                    with app.lock:
                        image, age = app.jpeg, time.monotonic() - app.camera_at
                    if image is None or age > 1:
                        self.reply(503, {'error': 'camera stale'})
                    else:
                        self.reply(200, image, 'image/svg+xml' if args.demo else 'image/jpeg')
                elif path.startswith('/download/'):
                    name = path[len('/download/'):]
                    if '/' in name or '\\' in name or Path(name).suffix not in ('.zip', '.jpg', '.png', '.svg') or name.startswith('.'):
                        self.reply(404, {'error': 'not found'})
                        return
                    file = app.output / name
                    if not file.is_file():
                        self.reply(404, {'error': 'not found'})
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', {'.zip':'application/zip', '.jpg':'image/jpeg', '.png':'image/png', '.svg':'image/svg+xml'}[file.suffix])
                    self.send_header('Content-Length', str(file.stat().st_size))
                    if self.close_connection:
                        self.send_header('Connection', 'close')
                    self.send_header('Content-Disposition', 'attachment; filename="' + name + '"')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    with file.open('rb') as f:
                        shutil.copyfileobj(f, self.wfile, 65536)
                else:
                    self.reply(404, {'error': 'not found'})
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                self.close_connection = True
            finally:
                limiter.release()

        def do_POST(self):
            # Rejecting before consuming the entire body must also close the
            # stream, otherwise its remaining bytes become a second request.
            requested_close = self.close_connection
            self.close_connection = True
            if not self.authorized():
                self.reply(403, {'error': 'access token required'})
                return
            origin = self.headers.get('Origin')
            if origin and origin != 'http://' + self.headers.get('Host', ''):
                self.reply(403, {'error': 'cross-origin request rejected'})
                return
            try:
                lengths = self.headers.get_all('Content-Length', [])
                if self.headers.get('Transfer-Encoding') is not None or len(lengths) != 1:
                    raise ValueError('one Content-Length and no Transfer-Encoding required')
                size = int(lengths[0])
                if not 0 < size <= 2048 or self.headers.get('Content-Type') != 'application/json':
                    raise ValueError('bounded JSON body required')
                body = self.rfile.read(size)
                if len(body) != size:
                    raise ValueError('incomplete JSON body')
                data = json.loads(body)
                if not isinstance(data, dict):
                    raise ValueError('JSON object required')
                self.close_connection = requested_close
                path = urlsplit(self.path).path
                if path == '/api/control': result = app.command(data)
                elif path == '/api/autonomy': result = app.autonomy_command(data)
                elif path == '/api/settings': result = app.configure(data)
                elif path == '/api/snapshot': result = app.snapshot()
                elif path == '/api/photo': result = app.photo(data.get('kind'))
                elif path == '/api/record/start': result = app.start_record()
                elif path == '/api/record/stop': result = app.finish_record()
                else: raise ValueError('unknown action')
                self.reply(200, result)
            except (ValueError, RuntimeError, OSError) as error:
                self.reply(400, {'error': str(error)})

    class Server(ThreadingHTTPServer):
        daemon_threads = True
        request_queue_size = 8
        def server_bind(self):
            # Avoid reverse DNS lookup delaying startup on offline vehicle networks.
            socketserver.TCPServer.server_bind(self)
            self.server_name = self.server_address[0]
            self.server_port = self.server_address[1]
        def process_request(self, request, client_address):
            # Bound thread creation, not just route work. Reserve capacity for stop.
            if not self.slots.acquire(False):
                request.close()
                return
            try:
                super().process_request(request, client_address)
            except Exception:
                self.slots.release()
                raise
        def process_request_thread(self, request, client_address):
            try:
                super().process_request_thread(request, client_address)
            finally:
                self.slots.release()

    servers = []
    try:
        for address in dict.fromkeys([args.bind] + ([args.lan_bind] if args.lan_bind else [])):
            server = Server((address, args.port), Handler)
            server.slots = threading.BoundedSemaphore(20)
            server.timeout = .2
            servers.append(server)
    except Exception:
        for server in servers:
            server.server_close()
        raise
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: app.stop.set())
    access = Path(args.access_file)
    access.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(access, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    os.fchmod(fd, 0o600)
    with os.fdopen(fd, 'w') as f:
        json.dump({'token': app.token, 'port': args.port, 'pid': os.getpid()}, f)
    try:
        app.start()
        print(f'Console listening on {args.bind}:{args.port}; credentials in {access}', flush=True)
        while not app.stop.is_set():
            for ready in select.select(servers, [], [], .2)[0]:
                ready.handle_request()
    finally:
        app.close()
        for server in servers:
            server.server_close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bridge', required=True)
    p.add_argument('--bind', default='127.0.0.1')
    p.add_argument('--lan-bind', help='Additional explicit private IPv4 address for LAN browsers')
    p.add_argument('--port', type=int, default=8081)
    p.add_argument('--camera', default='/dev/video20')
    p.add_argument('--output', default='./recordings')
    p.add_argument('--access-file', default='./access.json')
    p.add_argument('--demo', action='store_true')
    p.add_argument('--route-engine', help='Rust route engine binary (route-engine/), or "python" for the Python '
                   'sequence; default: the route-engine binary next to this file if deployed, else Python')
    vision_group = p.add_mutually_exclusive_group()
    vision_group.add_argument('--vision-config', type=Path, help='optional persistent shadow configuration JSON')
    vision_group.add_argument('--vision-shadow', nargs=5, metavar=('BIN', 'ROAD_CONFIG', 'MODEL', 'ORT_LIB', 'MODEL_SPEC'), help='optional perception-only process; reuses camera frames, never drives')
    p.add_argument('--allow-reverse', action='store_true', help='Only after supervised ESC reverse calibration')
    p.add_argument('--stop-goal-source', type=Path, help='Explicit local upstream final-goal file; HTTP cannot choose a path')
    p.add_argument('--stop-goal-contract', type=Path, help='Verified clock/origin/errors/measured stopping contract')
    p.add_argument('--stop-goal-vehicle-profile', type=Path, help='Explicit measured vehicle profile; current unverified profile blocks real goals')
    args = p.parse_args()
    # Round 96: deploying the engine binary beside server.py selects it, so
    # the service's launch command stays unchanged; removing it, or
    # --route-engine python, returns to the Python sequence.
    if args.route_engine is None and (ROOT/'route-engine').is_file():
        args.route_engine = str(ROOT/'route-engine')
    elif args.route_engine == 'python':
        args.route_engine = None
    if args.vision_config:
        from vision_shadow import load_config
        try:
            args.vision_shadow = load_config(args.vision_config)
        except (OSError, ValueError) as error:
            p.error(str(error))
    if args.demo and args.vision_shadow:
        p.error('demo SVG camera cannot feed JPEG perception; use recorded JPEG IPC for offline tests')
    for bind in [args.bind] + ([args.lan_bind] if args.lan_bind else []):
        address = ipaddress.ip_address(bind)
        if address.version != 4 or address.is_unspecified or address.is_multicast or not (address.is_private or address.is_loopback):
            p.error('explicit private/loopback IPv4 bind required')
    lock = open('/tmp/xt-stcar-console-demo-' + str(args.port) + '.lock' if args.demo else '/tmp/xt-stcar-console.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    serve(args)


if __name__ == '__main__':
    main()
