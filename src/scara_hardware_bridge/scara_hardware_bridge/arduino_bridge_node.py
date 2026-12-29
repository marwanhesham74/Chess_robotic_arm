import math
import json
import re
import queue
import threading
import time

import os
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import MultiThreadedExecutor
from .mega_transport import MegaTransport
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger


class ArduinoBridgeNode(Node):

    STEPS_DEG = 2560.0 / 360.0
    MAX_STEP_RATE = 300
    Z_MAX_STEP_RATE = 160
    Z_STEPS_M = 8000.0
    Z_HOME_M = 0.125579
    Z_MIN_STEPS = -761

    def __init__(self, arm, transport):
        super().__init__(arm + '_arduino_bridge_node')
        self.arm = arm
        self.transport = transport

        self.declare_parameter(
            'port',
            '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_24238313635351910130-if00'
        )

        self.declare_parameter('baud', 115200)
        self.declare_parameter('hardware_enabled', False)
        self.declare_parameter('detailed_logging', False)

        self.serial = None
        self.rx = bytearray()
        self.home = False
        self.enabled = False
        self.busy = False
        self.link_fault = False

        self.position = (0, 0, 0)
        self.gripper_state = "UNKNOWN"

        self.declare_parameter(
            'gripper_open_angle',
            40 if arm == 'robot1' else 5
        )
        self.declare_parameter(
            'gripper_close_angle',
            140 if arm == 'robot1' else 132
        )

        self.lock = threading.Lock()
        self.jobs = queue.Queue()
        self.cancel = threading.Event()
        self.shutdown_event = threading.Event()

        self.serial = transport.channel(
            'R1' if arm == 'robot1' else 'R2'
        )

        self.create_subscription(
            JointTrajectory,
            f'/{self.arm}/trajectory',
            self.trajectory_cb,
            10
        )

        self.create_subscription(
            Float64MultiArray,
            f'/{self.arm}/manual_angle',
            self.manual_cb,
            10
        )

        for name in (
            'set_home', 'enable', 'disable', 'stop',
            'gripper_open', 'gripper_close', 'gripper_status', 'motion_status'
        ):
            self.create_service(
                Trigger,
                f'/{self.arm}/arduino/' + name,
                self.service_callback(name)
            )

        self.worker = threading.Thread(
            target=self.worker_loop,
            daemon=True
        )

        self.execution_status = ("", "IDLE", "")
        self.start_event = threading.Event()

        self.status_pub = self.create_publisher(
            String, f'/{self.arm}/execution_status', 10
        )

        self.create_subscription(
            JointTrajectory,
            f'/{self.arm}/prepare_trajectory',
            self.prepare_cb, 10
        )

        self.create_subscription(
            String,
            f'/{self.arm}/start_trajectory',
            self.start_cb, 10
        )

        self.create_timer(0.05, self.publish_status)

        self.worker.start()

        mode = 'HARDWARE' if self.serial else 'DRY RUN'
        self.get_logger().info(f'Bridge ready: {mode}')

    # ================= ANGLE CONVERSION =================

    def publish_status(self):
        channel = 'R1' if self.arm == 'robot1' else 'R2'

        if self.transport.faults[channel]:
            self.link_fault = True
            self.home = False
            self.enabled = False
            self.cancel.set()

        token, state, detail = self.execution_status
        self.status_pub.publish(String(data=json.dumps({
            "id": token,
            "state": state,
            "detail": detail
        })))

    def set_status(self, token, state, detail=""):
        if token:
            self.execution_status = (token, state, detail)
            self.get_logger().info(
                f'Execution {token[:8]}: {state} {detail}'
            )

    def prepare_cb(self, msg):
        token = msg.header.frame_id

        if not re.fullmatch(r"[0-9a-f]{32}", token):
            self.get_logger().error("Invalid execution ID")
            return

        self.trajectory_cb(msg, token=token)

    def start_cb(self, msg):
        with self.lock:
            token, state, _ = self.execution_status

            if (
                self.busy
                and not self.cancel.is_set()
                and state == "READY"
                and msg.data == token
            ):
                self.start_event.set()

    def to_steps(self, angle):
        value = angle * self.STEPS_DEG

        return int(math.copysign(
            math.floor(abs(value) + 0.5),
            value
        ))

    def validate(self, j2, j3, duration):
        if not all(math.isfinite(x)
                   for x in (j2, j3, duration)):
            raise ValueError('Nonfinite value')

        if not -235 <= j2 <= 55:
            raise ValueError('J2 outside hardware limits')

        if not -155 <= j3 <= 155:
            raise ValueError('J3 outside hardware limits')

        if not 0 < duration <= 60:
            raise ValueError('Invalid duration')

    def z_steps(self, j1):
        if not math.isfinite(j1):
            raise ValueError('Invalid J1')
        if abs(j1 - self.Z_HOME_M) <= 0.000001:
            return 0

        if self.arm not in ('robot1', 'robot2'):
            raise ValueError('Invalid robot')

        if os.environ.get('SCARA_ENABLE_BOTH_Z') != '1':
            raise ValueError('Z not enabled')

        descent = self.Z_HOME_M - j1

        if not 0 < descent <= 0.095183334:
            raise ValueError('Z travel exceeded')

        value = int(round(
            (j1 - self.Z_HOME_M) * self.Z_STEPS_M
        ))

        if not -761 <= value <= 0:
            raise ValueError('Z step limit exceeded')

        return value

    def validate_speed(self, start, target, duration):
        if abs(target[2] - start[2]) / duration > self.Z_MAX_STEP_RATE:
            raise ValueError('Z step rate exceeded')

        if target[:2] != start[:2] and (start[2] != 0 or target[2] != 0):
            raise ValueError('Raise Z before XY motion')

        distance = max(
            abs(target[0] - start[0]),
            abs(target[1] - start[1])
        )

        if distance / duration > self.MAX_STEP_RATE:
            raise ValueError('Maximum step rate exceeded')

    # ================= SERIAL =================

    def read_line(self, deadline, interruptible):
        while time.monotonic() < deadline:

            if interruptible and (
                self.cancel.is_set() or
                self.shutdown_event.is_set()
            ):
                raise InterruptedError('Motion cancelled')

            if b'\n' in self.rx:
                line, _, rest = self.rx.partition(b'\n')
                self.rx = bytearray(rest)
                return line.decode(errors='replace').strip()

            data = self.serial.read(
                min(64, max(1, self.serial.in_waiting))
            )

            if data:
                self.rx.extend(data)

            if len(self.rx) > 256:
                raise RuntimeError('Serial buffer overflow')

        raise TimeoutError('Arduino response timeout')

    def send(self, command, duration=None):
        detailed = self.get_parameter(
            'detailed_logging'
        ).value

        if detailed:
            self.get_logger().info(f'TX {command}')

        # Simulated execution without physical communication
        if self.serial is None:
            if duration is not None:
                if self.cancel.wait(duration):
                    raise InterruptedError('Motion cancelled')

            return

        self.serial.write((command + '\n').encode())

        expected = 'DONE' if duration is not None else 'ACK'

        deadline = time.monotonic() + (
            duration + 5 if duration is not None else 2
        )

        while True:
            reply = self.read_line(
                deadline,
                interruptible=duration is not None
            )

            if detailed:
                self.get_logger().info(f'RX {reply}')

            if reply == expected:
                return

            if reply == 'READY':
                self.link_fault = True
                raise RuntimeError('Arduino reset detected')

            # DONE may already be in transit when STOP is sent
            if command in ('STOP', 'DISABLE'):
                if reply == 'DONE' or reply.startswith('FAULT'):
                    continue

            raise RuntimeError(reply or 'Unexpected reply')

    # ================= SERVICES =================

    def service_callback(self, name):

        def callback(request, response):

            urgent = name in ('stop', 'disable')

            # Read-only services must not reserve the motion queue.
            if name in ('motion_status', 'gripper_status'):
                with self.lock:

                    if self.link_fault:
                        response.success = False
                        response.message = 'Restart bridge required'
                        return response

                    if name == 'motion_status':
                        response.success = True
                        response.message = json.dumps({
                            'home': self.home,
                            'enabled': self.enabled,
                            'position': list(self.position),
                            'serial': self.serial is not None,
                            'busy': self.busy,
                            'cancelled': self.cancel.is_set()
                        })
                    else:
                        response.success = True
                        response.message = self.gripper_state

                    return response

            with self.lock:
                if self.busy and not urgent:
                    response.success = False
                    response.message = 'Bridge busy'
                    return response

                if not urgent:
                    self.busy = True
                else:
                    self.cancel.set()

                job = {
                    'type': 'control',
                    'name': name,
                    'event': threading.Event(),
                    'cancelled': threading.Event(),
                    'success': False,
                    'message': ''
                }

                self.jobs.put(job)

            if not job['event'].wait(6):
                job['cancelled'].set()
                self.cancel.set()

                with self.lock:
                    self.link_fault = True
                    self.home = False
                    self.enabled = False

                response.success = False
                response.message = 'Control timeout; restart required'
                return response

            response.success = job['success']
            response.message = job['message']

            return response

        return callback

    def execute_control(self, job):
        name = job['name']

        try:
            if job['cancelled'].is_set():
                raise RuntimeError('Control request expired')

            if self.link_fault and name not in ('stop', 'disable'):
                raise RuntimeError('Restart bridge required')

            if name == 'set_home':
                if self.enabled:
                    raise ValueError('Disable motors before SET_HOME')

                self.send('SET_HOME')
                self.gripper_state = 'UNKNOWN'
                self.position = (0, 0, 0)
                self.home = True
                self.send('ENABLE')
                self.enabled = True

            elif name == 'enable':
                if not self.home:
                    raise ValueError('SET_HOME required')

                self.send('ENABLE')
                self.enabled = True

            elif name == 'motion_status':
                job['success'] = True
                job['message'] = json.dumps({
                    'home': self.home, 'enabled': self.enabled,
                    'position': list(self.position), 'serial': self.serial is not None
                })
                return

            elif name == 'gripper_status':
                job['success'] = True
                job['message'] = self.gripper_state
                return

            elif name in ('gripper_open', 'gripper_close'):

                if not self.home or not self.enabled:
                    raise ValueError('Home and Enable required')

                if name == 'gripper_close' and self.position[2] == 0:
                    raise ValueError('Lower Z before gripping')

                if job['cancelled'].is_set():
                    raise RuntimeError('Gripper request cancelled')

                parameter = (
                    'gripper_open_angle'
                    if name == 'gripper_open'
                    else 'gripper_close_angle'
                )

                angle = int(
                    self.get_parameter(parameter).value
                )

                if not 0 <= angle <= 180:
                    raise ValueError('Invalid gripper angle')

                self.gripper_state = "UNKNOWN"

                self.send(f'GRIP {angle}')

                if job['cancelled'].wait(0.8):
                    raise RuntimeError('Gripper request cancelled')

                self.gripper_state = (
                    "OPEN" if name == 'gripper_open' else "CLOSED"
                )

                self.get_logger().info(
                    f'GRIPPER: {self.gripper_state} ({angle} deg)'
                )

            elif name in ('stop', 'disable'):
                self.gripper_state = "UNKNOWN"
                self.send(name.upper())
                self.enabled = False
                self.home = False

            if job['cancelled'].is_set():
                raise RuntimeError('Control request expired')

            job['success'] = True
            job['message'] = name + ' completed'

        except Exception as e:
            job['message'] = str(e)

            if not isinstance(e, ValueError):
                self.home = False
                self.enabled = False
                self.link_fault = True

                try:
                    self.send('STOP')
                except Exception:
                    pass

        finally:
            with self.lock:
                self.busy = False

                if not self.link_fault:
                    self.cancel.clear()

            job['event'].set()

    # ================= TRAJECTORY =================

    def submit(self, rows, initial=None, token=None):
        with self.lock:
            if self.busy or self.cancel.is_set():
                raise ValueError('Bridge busy')

            if self.link_fault:
                raise ValueError('Restart bridge required')

            if not self.home or not self.enabled:
                raise ValueError('SET_HOME and ENABLE required')

            current = self.position

            if initial is not None:
                start = (
                    self.to_steps(initial[0]),
                    self.to_steps(initial[1]),
                    self.z_steps(initial[2])
                )

                if max(
                    abs(start[0] - current[0]),
                    abs(start[1] - current[1]),
                    abs(start[2] - current[2])
                ) > 1:
                    raise ValueError('Start position mismatch')

            if len(rows) > 128:
                raise ValueError('Trajectory exceeds 128 segments')

            # Validate ALL segments before sending anything
            for j2, j3, j1, duration in rows:
                self.validate(j2, j3, duration)

                target = (
                    self.to_steps(j2),
                    self.to_steps(j3),
                    self.z_steps(j1)
                )

                self.validate_speed(current, target, duration)
                current = target

            if not rows:
                if token:
                    raise ValueError('No motion required')
                self.get_logger().info('No motion required')
                return

            self.busy = True

            if token:
                self.start_event.clear()
                self.set_status(token, "PREPARING")

            self.jobs.put({
                'type': 'motion',
                'rows': rows,
                'token': token
            })

    def manual_cb(self, msg):
        try:
            if len(msg.data) != 3:
                raise ValueError('Expected J2, J3, duration')

            j2, j3, duration = map(float, msg.data)

            self.validate(j2, j3, duration)

            duration = round(duration * 1000) / 1000

            raise ValueError('Legacy manual motion disabled in XYZ mode')

        except Exception as e:
            self.get_logger().error(f'Manual rejected: {e}')

    def trajectory_cb(self, msg, token=None):
        # Legacy unbuffered commands must not bypass simulation-first replay.
        if token is None:
            self.get_logger().error('Untokened trajectory rejected; use prepare/start')
            return
        try:
            names = list(msg.joint_names)

            if len(names) not in (2, 3) or set(names) not in (
                {f'{self.arm}_joint2', f'{self.arm}_joint3'},
                {f'{self.arm}_joint1', f'{self.arm}_joint2', f'{self.arm}_joint3'}
            ):
                raise ValueError('Invalid joint names')

            i2 = names.index(f'{self.arm}_joint2')
            i3 = names.index(f'{self.arm}_joint3')

            rows = []
            initial = None
            previous_ns = 0
            previous_ms = 0

            if not msg.points:
                raise ValueError('Empty trajectory')

            for i, point in enumerate(msg.points):

                if len(point.positions) != len(names):
                    raise ValueError('Invalid positions')

                j1 = (
                    float(point.positions[names.index(f'{self.arm}_joint1')])
                    if f'{self.arm}_joint1' in names else self.Z_HOME_M
                )
                self.z_steps(j1)

                j2 = math.degrees(point.positions[i2])
                j3 = math.degrees(point.positions[i3])

                if not all(math.isfinite(a) for a in (j2, j3)):
                    raise ValueError('Invalid angle')

                # Floating-point tolerance at joint boundaries
                if not (-145.000001 <= j2 <= 145.000001 and
                        -155.000001 <= j3 <= 155.000001):
                    raise ValueError('Model joint limits exceeded')

                j2 = min(145.0, max(-145.0, j2)) - 90.0
                j3 = min(155.0, max(-155.0, j3))

                sec = point.time_from_start.sec
                ns = point.time_from_start.nanosec

                if sec < 0 or not 0 <= ns < 1000000000:
                    raise ValueError('Invalid timestamp')

                timestamp_ns = sec * 1000000000 + ns

                # Initial position, not a movement command
                if i == 0 and timestamp_ns == 0:
                    initial = (j2, j3, j1)
                    continue

                if timestamp_ns <= previous_ns:
                    raise ValueError('Non-increasing timestamp')

                timestamp_ms = (timestamp_ns + 500000) // 1000000

                # Preserve strictly increasing millisecond timestamps.
                timestamp_ms = max(timestamp_ms, previous_ms + 1)

                duration_ms = timestamp_ms - previous_ms

                rows.append((
                    j2,
                    j3,
                    j1,
                    duration_ms / 1000
                ))

                previous_ns = timestamp_ns
                previous_ms = timestamp_ms

            if token and initial is None:
                raise ValueError('Initial position required')

            self.submit(rows, initial, token)

        except Exception as e:
            self.get_logger().error(f'Trajectory rejected: {e}')

            if token:
                self.status_pub.publish(String(data=json.dumps({
                    "id": token,
                    "state": "REJECTED",
                    "detail": str(e)
                })))

    # ================= MOTION WORKER =================

    def execute_motion(self, rows, token=None):

        total = sum(row[3] for row in rows)
        target = rows[-1]
        done_detail = None

        self.get_logger().info(
            f'Buffered trajectory: {len(rows)} segments | '
            f'Target J2={target[0]:.3f}, '
            f'J3={target[1]:.3f} | '
            f'Expected={total:.3f}s'
        )

        try:
            if len(rows) > 128:
                raise ValueError('Trajectory exceeds 128 segments')

            preload_start = time.monotonic()

            self.send(f'BEGIN {len(rows)}')

            for j2, j3, j1, duration in rows:

                if self.cancel.is_set():
                    raise InterruptedError('Motion cancelled')

                x = self.to_steps(j2)
                y = self.to_steps(j3)
                ms = round(duration * 1000)

                z = self.z_steps(j1)
                command = f'SEG {x} {y} {z} {ms}'

                self.get_logger().info(
                    f'SEGMENT TX: {command}'
                )

                self.send(command)

                self.get_logger().info(
                    f'SEGMENT ACK: {command}'
                )

            preload_time = time.monotonic() - preload_start

            self.get_logger().info(
                f'BUFFER READY | Load time={preload_time:.3f}s'
            )

            if self.cancel.is_set():
                raise InterruptedError('Motion cancelled')

            if token:
                self.set_status(token, "READY")

                deadline = time.monotonic() + 20.0

                while not self.start_event.wait(0.02):

                    if (
                        self.cancel.is_set()
                        or self.shutdown_event.is_set()
                    ):
                        raise InterruptedError('Motion cancelled')

                    if time.monotonic() >= deadline:
                        raise TimeoutError('START timeout')

                if self.cancel.is_set():
                    raise InterruptedError('Motion cancelled')

                self.set_status(token, "RUNNING")

            started = time.monotonic()

            self.send('RUN', total)

            self.position = (
                self.to_steps(target[0]),
                self.to_steps(target[1]),
                self.z_steps(target[2])
            )

            elapsed = time.monotonic() - started

            done_detail = f"{elapsed:.3f}s"

            self.get_logger().info(
                f'DONE | Expected={total:.3f}s | '
                f'Actual={elapsed:.3f}s | '
                f'Error={elapsed-total:.3f}s'
            )

        except Exception as e:

            self.home = False
            self.enabled = False

            if not isinstance(e, InterruptedError):
                self.link_fault = True

            try:
                self.send('STOP')
            except Exception:
                self.link_fault = True

            self.gripper_state = "UNKNOWN"
            self.set_status(token, "FAILED", str(e))

            self.get_logger().error(f'Motion failed: {e}')

        finally:
            with self.lock:
                self.busy = False
                if done_detail is not None:
                    self.set_status(token, "DONE", done_detail)

    def worker_loop(self):
        try:
            while not self.shutdown_event.is_set():
                try:
                    job = self.jobs.get(timeout=0.1)
                except queue.Empty:
                    continue

                try:
                    if job['type'] == 'motion':
                        self.execute_motion(
                            job['rows'], job.get('token')
                        )
                    else:
                        self.execute_control(job)
                finally:
                    self.jobs.task_done()

        finally:
            if self.serial:
                try:
                    self.send('STOP')
                except Exception:
                    pass

                self.serial.close()

    def destroy_node(self):
        self.cancel.set()
        self.shutdown_event.set()
        self.worker.join(timeout=7)

        return super().destroy_node()


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    shutdown_requested = threading.Event()

    def request_shutdown(signum, frame):
        shutdown_requested.set()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)

    transport = None
    nodes = []
    executor = MultiThreadedExecutor(num_threads=4)

    try:
        port = os.environ.get('SCARA_MEGA_PORT')

        if not port:
            raise RuntimeError('SCARA_MEGA_PORT is required')

        transport = MegaTransport(port, 115200)

        for arm in ('robot1', 'robot2'):
            node = ArduinoBridgeNode(arm, transport)
            nodes.append(node)

            # Require an acknowledged STOP at startup.
            node.send('STOP')

            executor.add_node(node)

        print(
            "BRIDGE_CONNECTION_READY",
            flush=True
        )

        while rclpy.ok() and not shutdown_requested.is_set():

            executor.spin_once(timeout_sec=0.1)

            if any(
                node.link_fault for node in nodes
            ) or any(transport.faults.values()):

                for node in nodes:
                    node.cancel.set()
                    node.home = False
                    node.enabled = False

                print(
                    "BRIDGE_INTERNAL_FAULT",
                    flush=True
                )

                break

    except KeyboardInterrupt:
        pass

    finally:
        for node in nodes:
            node.cancel.set()
            node.shutdown_event.set()

        executor.shutdown()

        for node in nodes:
            node.destroy_node()

        if transport is not None:
            transport.close()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
