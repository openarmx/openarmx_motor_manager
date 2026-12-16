"""ROS service work stays on this thread; Qt widgets never block on DDS."""
from collections import deque
import math
import queue
import time
import uuid
import xml.etree.ElementTree as ET

from PyQt5.QtCore import QThread, pyqtSignal
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import GetParameters, ListParameters, SetParametersAtomically
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from openarmx_interfaces.msg import JointReference7, MitFullCommand7
from std_msgs.msg import Float32, Float64MultiArray, String
from .monitor import decode_state, decode_ik, decode_qp, decode_fd, decode_trace, named_state, finite


def full_name(namespace, name):
    return '/' + '/'.join(x.strip('/') for x in (namespace, name) if x.strip('/'))


def equal(a, b):
    if isinstance(a, (list, tuple)):
        return isinstance(b, (list, tuple)) and len(a) == len(b) and all(equal(x, y) for x, y in zip(a, b))
    if isinstance(a, float):
        return isinstance(b, (int, float)) and math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12)
    return type(a) == type(b) and a == b


class RosWorker(QThread):
    graph = pyqtSignal(object)
    result = pyqtSignal(object)
    telemetry = pyqtSignal(object)
    observations = pyqtSignal(object)
    error = pyqtSignal(str)

    def __init__(self, *, observe_streams: bool = True, telemetry_interval_s: float = 0.5, spin_timeout_s: float = 0.015):
        super().__init__()
        self.observe_streams = bool(observe_streams)
        self.telemetry_interval_s = float(telemetry_interval_s)
        self.spin_timeout_s = float(spin_timeout_s)
        self.commands = queue.Queue()
        self.namespace = ''
        self.pending = {}
        self.clients = {}
        self.samples = {}
        self.details = {}
        self.subscriptions = []
        self.events = deque(maxlen=10000)
        self.event_drops = 0
        self._last_state_sample = {}

    def observe(self, key, value):
        if len(self.events) == self.events.maxlen:
            self.event_drops += 1
        self.events.append(dict(key=key, at=time.monotonic(), value=value))

    def submit(self, action, **payload):
        token = uuid.uuid4().hex
        self.commands.put(dict(action=action, token=token, **payload))
        return token

    def client(self, service, target):
        key = (service.__name__, target)
        if key not in self.clients:
            self.clients[key] = self.node.create_client(service, target)
        return self.clients[key]

    def call(self, service, target, request, callback, failed):
        client = self.client(service, target)
        if not client.service_is_ready():
            failed('服务不可用：' + target)
            return
        token = uuid.uuid4().hex
        future = client.call_async(request)
        self.pending[token] = (time.monotonic() + 5., future, callback, failed)

    def read(self, job, after=None, report=None):
        report = report or self.result.emit
        def done(response, names):
            values = {}
            for name, value in zip(names, response.values):
                if value.type == 0:
                    continue
                val = Parameter.from_parameter_msg(ParameterMsg(name=name, value=value)).value
                values[name] = list(val) if hasattr(val, 'typecode') else val
            if after:
                after(values)
            else:
                report(dict(job, success=True, values=values))
        def listed(response):
            # Some C++ nodes abort the entire GetParameters request on an
            # undeclared name. Installed YAML may be newer than a live binary.
            names = [name for name in job['names'] if name in response.result.names]
            self.call(GetParameters, job['target'] + '/get_parameters',
                      GetParameters.Request(names=names), lambda response: done(response, names),
                      lambda reason: report(dict(job, success=False, reason=reason)))
        self.call(ListParameters, job['target'] + '/list_parameters',
                  ListParameters.Request(depth=0), listed,
                  lambda reason: report(dict(job, success=False, reason=reason)))

    def set(self, job, report=None):
        report = report or self.result.emit
        def done(response):
            if not response.result.successful:
                report(dict(job, success=False, reason=response.result.reason))
                return
            def checked(values):
                ok = all(k in values and equal(v, values[k]) for k, v in job['values'].items())
                report(dict(job, success=ok, values=values,
                    reason='' if ok else '服务接受了写入，但读回不一致；请刷新实际值'))
            self.read(dict(job, names=list(job['values'])), checked, report)
        try:
            params = [Parameter(k, value=v).to_parameter_msg() for k, v in job['values'].items()]
            self.call(SetParametersAtomically, job['target'] + '/set_parameters_atomically',
                      SetParametersAtomically.Request(parameters=params), done,
                      lambda reason: report(dict(job, success=False, reason=reason)))
        except Exception as error:
            report(dict(job, success=False, reason=str(error)))

    def bilateral(self, job):
        results = {}
        def received(target, result):
            results[target] = result
            if len(results) != len(job['targets']):
                return
            ok = all(r['success'] for r in results.values())
            details = '\n'.join(target + ': ' + ('成功并读回' if r['success'] else r.get('reason', '失败'))
                                for target, r in results.items())
            values = {t: r.get('values', {}) for t, r in results.items()}
            self.result.emit(dict(job, success=ok, per_target=values, reason=details))
        for target in job['targets']:
            child = dict(job, target=target)
            callback = lambda result, target=target: received(target, result)
            if job['action'] == 'set_both':
                self.set(child, report=callback)
            else:
                self.read(child, report=callback)

    def watch(self):
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)
        self.subscriptions.clear()
        self.samples.clear()
        self.details.clear()
        self.events.clear()
        self.event_drops = 0
        self.observations.emit([dict(reset=True)])
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        def sub(kind, topic, callback, qos=1):
            self.subscriptions.append(self.node.create_subscription(
                kind, full_name(self.namespace, topic), callback, qos))
        def arrival(key):
            entries = self.samples.setdefault(key, deque(maxlen=1000))
            entries.append(time.monotonic())
        for side in ('left', 'right'):
            def pose(msg, side=side):
                arrival(side + '_pose')
                if self.observe_streams:
                    self.observe(side + '_pose', dict(
                        xyz=[finite(v) for v in (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)],
                        stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))
            sub(PoseStamped, 'pico_' + side + '_controller/pose',
                pose, sensor)
            sub(Float32, 'pico_' + side + '_controller/grip',
                lambda msg, side=side: self.details.update({side + '_grip': (float(msg.data), time.monotonic())}))
            for suffix in ('forward_position_controller', 'forward_velocity_controller'):
                def state(msg, side=side, suffix=suffix):
                    now = time.monotonic()
                    if not self.observe_streams:
                        # Throttle high-rate (250 Hz) FPC state storage to 4 Hz when observations are unused.
                        if now - self._last_state_sample.get(side, 0.0) < 0.25:
                            return
                        self._last_state_sample[side] = now
                        self.details[side + '_state'] = (list(msg.data), now, side + '_' + suffix)
                        return
                    data = list(msg.data)
                    self.details[side + '_state'] = (data, now, side + '_' + suffix)
                    self.observe(side + '_fpc', dict(decode_state(data), controller=side + '_' + suffix))
                sub(Float64MultiArray, side + '_' + suffix + '/state',
                    state, sensor)
                if self.observe_streams:
                    sub(Float64MultiArray, side + '_' + suffix + '/commands',
                        lambda msg, side=side: self.observe(side + '_simple', dict(values=[finite(v) for v in msg.data])), sensor)
                    for kind, topic, key in ((JointReference7, 'joint_reference', 'reference'),
                                             (MitFullCommand7, 'mit_full_commands', 'full')):
                        sub(kind, side + '_' + suffix + '/' + topic,
                            lambda msg, side=side, key=key: self.observe(side + '_' + key, dict(
                                named_state(msg.joint_names, msg.position, msg.velocity)[side],
                                sequence=msg.sequence, active=msg.active)), sensor)
        def joints(msg):
            arrival('joints')
            if self.observe_streams:
                self.observe('joints', named_state(msg.name, msg.position, msg.velocity))
        sub(JointState, 'joint_states', joints, sensor)
        if self.observe_streams:
            for side in ('left', 'right'):
                sub(Float64MultiArray, side + '_cartesian_controller/diagnostics',
                    lambda msg, side=side: self.observe(side + '_cartesian_rt', dict(values=[finite(v) for v in msg.data])),
                    sensor)
        def model(msg):
            try:
                plugins = [h.findtext('plugin', '') for h in ET.fromstring(msg.data).findall('./ros2_control/hardware')]
                self.details['hardware_plugins'] = plugins
            except ET.ParseError:
                self.details.pop('hardware_plugins', None)
        sub(String, 'robot_description', model, latched)

    def publish_telemetry(self):
        now = time.monotonic()
        values = dict(self.details)
        for key, entries in self.samples.items():
            if not entries:
                continue
            count = 0
            newest = oldest = entries[-1]
            for x in reversed(entries):
                if now - x >= 3.:
                    break
                oldest = x
                count += 1
            values[key] = dict(age=now - entries[-1],
                hz=(count - 1) / (newest - oldest) if count > 1 and newest > oldest else 0.)
        self.telemetry.emit(values)

    def run(self):
        context = Context()
        try:
            rclpy.init(args=[], context=context)
            self.node = rclpy.create_node('openarmx_pipeline_gui_' + uuid.uuid4().hex[:8], context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(self.node)
            self.watch()
            last = last_observation = 0.
            while not self.isInterruptionRequested():
                executor.spin_once(timeout_sec=self.spin_timeout_s)
                while not self.commands.empty():
                    job = self.commands.get_nowait()
                    try:
                        if job['action'] == 'read':
                            self.read(job)
                        elif job['action'] == 'set':
                            self.set(job)
                        elif job['action'] in ('read_both', 'set_both'):
                            self.bilateral(job)
                        elif job['action'] == 'namespace':
                            self.namespace = job['value'].strip('/')
                            self.watch()
                        elif job['action'] == 'preflight':
                            nodes = [full_name(ns, name) for name, ns in self.node.get_node_names_and_namespaces()]
                            self.result.emit(dict(job, success=True, nodes=nodes))
                        elif job['action'] == 'controllers':
                            self.call(ListControllers, job['target'] + '/list_controllers',
                                ListControllers.Request(),
                                lambda response, job=job: self.result.emit(dict(job, success=True,
                                    controllers={c.name: c.state for c in response.controller})),
                                lambda reason, job=job: self.result.emit(dict(job, success=False, reason=reason)))
                    except Exception as error:
                        self.result.emit(dict(job, success=False, reason=str(error)))
                now = time.monotonic()
                if self.observe_streams and now - last_observation >= .1:
                    last_observation = now
                    batch = list(self.events)
                    self.events.clear()
                    if self.event_drops:
                        batch.append(dict(dropped=self.event_drops))
                        self.event_drops = 0
                    self.observations.emit(batch)
                for token, (deadline, future, done, failed) in list(self.pending.items()):
                    if future.done():
                        del self.pending[token]
                        try:
                            done(future.result())
                        except Exception as error:
                            failed(str(error))
                    elif now > deadline:
                        del self.pending[token]
                        future.cancel()
                        failed('参数服务超时；没有确认成功，请刷新实际值')
                if now - last >= self.telemetry_interval_s:
                    last = now
                    nodes = [full_name(ns, name) for name, ns in self.node.get_node_names_and_namespaces()]
                    self.graph.emit(nodes)
                    self.publish_telemetry()
        except Exception as error:
            self.error.emit(str(error))
        finally:
            if hasattr(self, 'node'):
                self.node.destroy_node()
            if context.ok():
                context.shutdown()
