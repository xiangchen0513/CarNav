import math
import time
import uuid
from .enable_operation import EnableOperation
from .configuration import checked_gripper_speed


class Rejected(ValueError):
    pass


def vector(value, length):
    if not isinstance(value, list) or len(value) != length:
        raise Rejected(f'Expected {length} velocity components')
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise Rejected('Velocity must be finite numeric values')
    return [float(x) for x in value]


def limit(values, maximum):
    norm = math.hypot(*values)
    return [x * min(1.0, maximum / norm) for x in values] if norm else list(values)


class MotionGuard:
    """Single-threaded command arbiter; all input and tick calls are serialized."""

    def __init__(self, backend, config, publish_base, clock=time.monotonic):
        self.backend, self.config = backend, config
        self.publish_base, self.clock = publish_base, clock
        self.owner = None
        self.mobile = False
        self.base_only = False
        self.enabled = False
        self.last_input = 0.0
        self.sequence = -1
        self.arm = [0.0] * 6
        self.base = [0.0] * 3
        self.message = 'Read-only startup. Acquire control, then explicitly Enable.'
        self.last_state = None
        self.gripper_active = False
        self.stop_ok = True
        self.velocity_count = 0
        self.last_velocity = None
        self.enabling = False
        self.enable_operation = None
        self.enable_deadline = 0.0
        self.stop_pending = False

    def feedback(self, allow_error=False):
        state = self.backend.snapshot()
        self.last_state = state
        age = self.clock() - state['received']
        if not state['connected'] or not 0 <= age <= self.config['feedback_timeout_sec']:
            raise RuntimeError('Controller feedback disconnected or stale')
        if state['error'] and not allow_error:
            raise RuntimeError(f"Controller error {state['error']}; remove cause before Num5")
        return state

    @staticmethod
    def require_stopped(state, allow_stop_preparation=False):
        allowed_states = (0, 2, 4, 5) if allow_stop_preparation else (0, 2, 4)
        if not state['stationary'] or state['state'] not in allowed_states or state['queued']:
            reasons = []
            if not state['stationary']:
                reasons.append('feedback motion has not settled')
            if state['state'] not in allowed_states:
                reasons.append('unsupported controller state; request STOP and wait for fresh state=4'
                               if state['state'] == 5 else 'controller state is not eligible for recovery')
            if state['queued']:
                reasons.append('command queue is not empty')
            raise Rejected('Arm must be stationary with an empty command queue: '
                           f"stationary={state['stationary']}, mode={state['mode']}, "
                           f"state={state['state']}, queued={state['queued']}; " + '; '.join(reasons))

    def disarm(self, reason, release=False, force_stop=False, keep_base=False):
        was_enabled = self.enabled or self.enabling or self.gripper_active or force_stop
        self.base_only = keep_base and self.mobile and (self.enabled or self.base_only)
        self.enabling = False
        self.enabled = self.gripper_active = False
        self.arm = [0.0] * 6
        if not self.base_only:
            self.base = [0.0] * 3
        self.message = reason
        if was_enabled:
            self.stop_ok = True
        if self.mobile and not keep_base:
            try:
                self.publish_base([0.0] * 3)
            except Exception as exc:
                # ROS may already be shut down on SIGINT; still stop the SDK below.
                self.stop_ok = False
                self.message += f'; base zero publication failed: {exc}'
        if release:
            self.owner = None
            self.mobile = False
        if self.enable_operation is not None:
            if self.enable_operation.cancel():
                # Never issue SDK STOP concurrently with an in-flight enable call.
                self.stop_pending = True
                return
        if was_enabled:
            try:
                self.backend.stop()
            except Exception as exc:
                self.stop_ok = False
                self.message += f'; controller stop failed: {exc}. USE PHYSICAL ESTOP.'
                if self.base_only:
                    self.base_only = False
                    self.base = [0.0] * 3
                    self.publish_base(self.base)

    def poll_enable(self):
        operation = self.enable_operation
        if operation is None or not operation.done.is_set():
            return
        result = operation.result
        self.enable_operation = None
        pending = self.stop_pending
        self.stop_pending = False
        if result['stop_error']:
            self.enabled = self.enabling = False
            self.stop_ok = False
            self.message += f'; enable cleanup STOP failed: {result["stop_error"]}. USE PHYSICAL ESTOP.'
        elif not result['ready']:
            if self.enabling:
                self.message = f'Enable failed: {result["error"]}; stopped, explicit Enable required'
            self.enabled = self.enabling = False
        elif self.enabling and not pending:
            # Recheck live feedback/ownership on the ROS thread before granting motion.
            try:
                state = self.feedback()
                if (not self.owner or self.clock() > self.enable_deadline or state['mode'] != 5
                        or state['state'] not in (0, 1, 2) or state['queued']):
                    raise RuntimeError('Enable completion no longer valid')
            except Exception as exc:
                self.disarm(str(exc))
                return
            self.enabling = False
            self.enabled = True
            self.stop_ok = True
            self.arm, self.base = [0.0] * 6, [0.0] * 3
            self.message = 'ENABLED: release keys before jogging; physical ESTOP required'

    def finish_shutdown(self):
        """Only shutdown waits: keep the SDK connection until late calls are stopped."""
        if self.enable_operation is not None:
            self.enable_operation.join()
            self.poll_enable()

    def expire(self):
        if self.owner and self.clock()-self.last_input > self.config['command_timeout_sec']:
            self.disarm(f'Input timeout: age={self.clock()-self.last_input:.3f}s, '
                        f'limit={self.config["command_timeout_sec"]:.3f}s; reacquire and enable explicitly', release=True)

    def command(self, command, other_base_publishers=False):
        self.expire()
        if not isinstance(command, dict):
            raise Rejected('Command must be an object')
        session = command.get('session')
        try:
            if not isinstance(session, str) or str(uuid.UUID(session)) != session:
                raise ValueError()
        except ValueError:
            raise Rejected('Invalid session UUID') from None
        seq, stamp = command.get('seq'), command.get('sent_at')
        if type(seq) is not int or seq < 0 or type(stamp) not in (float, int) or not math.isfinite(stamp):
            raise Rejected('Invalid sequence or monotonic timestamp')
        # GUI and driver run on the same NUC, including when using X11 over SSH.
        if not 0 <= self.clock()-stamp <= self.config['command_timeout_sec']:
            raise Rejected('Expired command (GUI must run on the same host)')
        action = command.get('action')
        if action == 'claim':
            if self.enable_operation is not None:
                raise Rejected('Enable/STOP cleanup pending; wait before acquiring control')
            if self.owner is not None:
                raise Rejected('Control already acquired; release or wait for timeout')
            if type(command.get('mobile')) is not bool:
                raise Rejected('mobile must be a boolean')
            if command['mobile'] and other_base_publishers:
                raise Rejected('Other /cmd_vel publisher detected; stop navigation/teleop first')
            self.feedback(allow_error=True)
            self.owner, self.mobile = session, command['mobile']
            self.sequence, self.last_input = seq, self.clock()
            self.message = 'Control acquired, DISARMED. Verify TCP/load, then Enable.'
            return
        if session != self.owner:
            raise Rejected('No control lease for this session')
        if seq <= self.sequence:
            raise Rejected('Repeated or out-of-order command')
        self.sequence = seq
        if action not in ('jog', 'enable', 'stop', 'base_stop', 'arm_stop', 'release', 'clear_error', 'open', 'close'):
            raise Rejected('Unknown action')
        if self.mobile and other_base_publishers:
            self.disarm('Another /cmd_vel publisher appeared; disable other controllers')
            raise Rejected(self.message)
        if action == 'base_stop':
            if not self.mobile:
                raise Rejected('Not a mobile session')
            self.base = [0.0] * 3
            self.publish_base(self.base)
            self.last_input = self.clock()
            return
        if action == 'arm_stop':
            self.last_input = self.clock()
            self.disarm('Arm software stop; explicit Enable required for arm',
                        force_stop=True, keep_base=True)
            return
        if action in ('stop', 'release'):
            self.last_input = self.clock()
            self.disarm('Software stop; release keys and Enable to resume',
                        release=action == 'release', force_stop=action == 'stop')
            return
        if action == 'jog':
            try:
                arm, base = vector(command.get('arm'), 6), vector(command.get('base'), 3)
                if not self.mobile and any(base):
                    raise Rejected('Arm-only session cannot drive chassis')
            except Rejected:
                self.disarm('Invalid velocity input; explicit Enable required')
                raise
            if self.base_only and any(arm):
                raise Rejected('Arm stopped: explicitly Enable before jogging arm')
            if not self.enabled and not self.base_only:
                if any(arm + base):
                    raise Rejected('DISARMED: release keys and explicitly Enable')
                self.last_input = self.clock()
                return
            self.arm = limit(arm[:3], self.config['linear_speed_m_s']) + limit(
                arm[3:], self.config['angular_speed_rad_s'])
            self.base = limit(base[:2], self.config['base_linear_speed_m_s']) + [
                max(-self.config['base_angular_speed_rad_s'],
                    min(self.config['base_angular_speed_rad_s'], base[2]))]
            self.last_input = self.clock()
            return
        if action == 'clear_error':
            if self.enable_operation is not None:
                raise Rejected('Enable/STOP pending; stop and wait before clearing errors')
            # Num5 never doubles as a stop key. Reject while any motion is requested.
            if any(self.arm + self.base):
                raise Rejected('Num5 is clear-error only; release motion keys first')
            state = self.feedback(allow_error=True)
            if state['state'] == 5 and not state['error'] and not state.get('warning', 0):
                raise Rejected('No controller error/warning to clear; state=5 is not an error code. '
                               'Once stationary, explicitly Enable to prepare STOP then enable')
            self.require_stopped(state)
            self.enabled = False
            self.base_only = False
            self.backend.clear_error()
            self.last_input = self.clock()
            self.message = 'Clear-error request sent. Still DISARMED; verify feedback, then Enable.'
            return
        if action == 'enable':
            if self.enabled:
                return
            if self.enable_operation is not None:
                raise Rejected('Enable/STOP already pending; wait for completion')
            if not self.config['allow_motion']:
                raise Rejected('allow_motion=false: inspect TCP/load before permitting motion')
            state = self.feedback()
            self.require_stopped(state, allow_stop_preparation=True)
            if self.base_only:
                self.publish_base([0.0] * 3)
                self.base_only = False
            self.enabling = True
            self.stop_ok = True
            self.last_input = self.clock()
            self.enable_deadline = self.clock() + self.config['enable_timeout_sec']
            self.arm, self.base = [0.0] * 6, [0.0] * 3
            prepare_stop = state['state'] == 5
            self.message = ('ENABLING: state=5; preparing STOP and fresh stationary state=4 before enable'
                            if prepare_stop else
                            'ENABLING: motion inhibited; waiting for controller, Stop can cancel')
            self.enable_operation = EnableOperation(
                self.backend, prepare_stop=prepare_stop,
                feedback_timeout=self.config['feedback_timeout_sec'], clock=self.clock)
            try:
                self.enable_operation.start()
            except Exception:
                self.enable_operation = None
                self.disarm('Could not start enable worker')
                raise
            return
        if not self.enabled:
            raise Rejected('Enable required for gripper motion')
        try:
            speed = checked_gripper_speed(self.config, command.get('speed', self.config['gripper_default_speed']))
        except ValueError as exc:
            raise Rejected(str(exc)) from None
        self.feedback()
        self.gripper_active = True
        self.backend.gripper(action == 'open', speed=speed)
        self.last_input = self.clock()
        self.message = f'Gripper target accepted, speed={speed} (not a completion or grasp-success report)'

    def tick(self, other_base_publishers=False):
        self.expire()
        try:
            state = self.feedback(allow_error=not (self.enabled or self.enabling or self.base_only))
            if self.enabling:
                if self.mobile and other_base_publishers:
                    raise RuntimeError('Competing /cmd_vel publisher during enable')
                if self.clock() > self.enable_deadline:
                    raise RuntimeError('Enable handshake timeout; cancelling and stopping')
                if state['queued'] or state['state'] == 3:
                    raise RuntimeError('Controller queue/pause changed during enable')
            was_enabling = self.enabling
            self.poll_enable()
            if was_enabling and self.enabled:
                # The report read before polling may predate the completed handshake.
                return
            if self.base_only:
                if other_base_publishers:
                    raise RuntimeError('Competing /cmd_vel publisher')
                self.publish_base(self.base)
                return
            if not self.enabled:
                return
            if self.mobile and other_base_publishers:
                raise RuntimeError('Competing /cmd_vel publisher')
            if state['mode'] != 5 or state['state'] not in (0, 1, 2) or state['queued']:
                raise RuntimeError('Controller mode/state changed or command queue is not empty: '
                                   f"mode={state['mode']}, state={state['state']}, queued={state['queued']}")
            low, high = self.config['workspace_min_m'], self.config['workspace_max_m']
            if low:
                horizon = self.config['controller_duration_sec']
                current = [x / 1000 for x in state['pose_mm_rad'][:3]]
                predicted = [x + v * horizon for x, v in zip(current, self.arm[:3])]
                if any(not a <= p <= b or not a <= q <= b
                       for a, p, q, b in zip(low, current, predicted, high)):
                    raise RuntimeError('TCP workspace box limit reached')
            self.last_velocity = dict(sent_at=self.clock(), arm=list(self.arm), result='pending')
            try:
                code = self.backend.velocity(self.arm)
            except Exception as exc:
                self.last_velocity['result'] = f'failed: {exc}'
                raise
            self.velocity_count += 1
            self.last_velocity['result'] = f'code={code}' if code is not None else 'accepted'
            if self.mobile:
                self.publish_base(self.base)
        except Exception as exc:
            self.disarm(str(exc))
            # Failed/stale feedback must not prevent collecting a completed STOP.
            self.poll_enable()

    def status(self):
        return dict(owner=self.owner, enabled=self.enabled, mobile=self.mobile, base_only=self.base_only,
                    enabling=self.enabling, stop_pending=self.stop_pending, stop_ok=self.stop_ok,
                    message=self.message, feedback=self.last_state,
                    diagnostics=dict(sequence=self.sequence, requested_arm=list(self.arm),
                                     requested_base=list(self.base), velocity_count=self.velocity_count,
                                     last_velocity=self.last_velocity),
                    limits={key: self.config[key] for key in (
                        'linear_speed_m_s', 'angular_speed_rad_s', 'base_linear_speed_m_s',
                        'base_angular_speed_rad_s', 'command_timeout_sec', 'gripper_speed')},
                    workspace_guard=bool(self.config['workspace_min_m']),
                    allow_motion=self.config['allow_motion'])
