"""OpenSeeFace messages to calibrated, independently rendered side displays."""
from array import array
import json
import math
from pathlib import Path
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.node import Node
from interface_pkg.msg import FacialExpression, Image, OSFData
from interface_pkg.srv import ControlRequest
from std_msgs.msg import String
import sys
try:
    import prootface
    from prootface.demo import DemoApplication
    from prootface.metrics import Metrics

    from prootface.offscreen import OffscreenRenderer
    from prootface.ros_input import measurement_from_ros
    from prootface.runtime import RenderWorker
    from prootface.server import Application, TRACKING_TIMEOUT, start_http
    from prootface.timing import ANIMATION_FPS
except ModuleNotFoundError as exc:
    if exc.name and (exc.name=='prootface' or exc.name.startswith('prootface.')):
        origin=getattr(sys.modules.get('prootface'),'__file__',None)
        raise RuntimeError(
            f"Current Prootface core is unavailable to {sys.executable}. "
            f"Loaded prootface from {origin!r}; missing {exc.name!r}. "
            "Update the core checkout, source ROS, then prepend ~/prootface "
            "to PYTHONPATH, or install the core with this exact interpreter "
            "inside its ROS-compatible virtual environment. "
            "See prootface_pkg/README.md: Single-panel setup."
        ) from exc
    raise



class ProotfaceNode(Node):
    def __init__(self, **kwargs):
        super().__init__('prootface_node', **kwargs)
        self.worker = None
        self.http = None
        self.http_thread = None
        self._closed = False
        self.metrics = Metrics()
        self.previous_tick = None
        try:
            self.get_logger().info('Prootface core: '+str(prootface.__file__)+'; Python: '+sys.executable)
            defaults = dict(
                character_path='', profile_path='~/.local/share/prootface/calibration.json',
                style_path='', face_id=0, side_width=256, side_height=144,
                presentation_fps=24, egl_platform='auto', web_host='127.0.0.1',
                web_port=8080, input_topic='osf_data',
                expression_topic='facial_expression', expression_transition=.2,
                input_mode='live', replay_path='',
            )
            for key, value in defaults.items():
                self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
            value = lambda key: self.get_parameter(key).value
            rate = value('presentation_fps')
            if rate not in (6, 12, 24):
                raise ValueError('presentation_fps must be 6, 12 or 24')
            if value('face_id') < 0:
                raise ValueError('face_id must be nonnegative')
            self.stride = ANIMATION_FPS // rate
            mode=value('input_mode')
            if mode not in ('live','demo','replay'):
                raise ValueError('input_mode must be live, demo or replay')
            bundled=Path(prootface.__file__).resolve().parent.parent/'assets/current'
            character = Path(value('character_path')).expanduser() if value('character_path') else bundled/'character.json'
            if not character.is_file():
                raise ValueError('Set character_path to a compiled character JSON or use an editable core checkout with assets/current')
            profile=Path(value('profile_path')).expanduser()
            if mode=='replay':
                replay=Path(value('replay_path')).expanduser() if value('replay_path') else character.with_name('poses.json')
                self.app=DemoApplication(profile,json.loads(replay.read_text()),value('face_id'))
            else:
                self.app=Application(profile,value('face_id'))
            self.app.configure_character(json.loads(character.read_text()))
            self.app.mode = mode
            self.expression_transition = value('expression_transition')
            if not math.isfinite(self.expression_transition) or not 0 <= self.expression_transition <= 2:
                raise ValueError('expression_transition must be finite and in [0,2]')
            self.expression_rejected = 0
            style=Path(value('style_path')).expanduser() if value('style_path') else (
                bundled/'style.json' if character.resolve()==(bundled/'character.json').resolve() else None)
            if style is not None:
                self.app.command('/api/style',json.loads(style.read_text()))
            width, height = value('side_width'), value('side_height')
            platform = value('egl_platform')
            self.worker = RenderWorker(
                lambda: OffscreenRenderer(character, width, height, platform)
            )
            self.app.performance_extra=self.performance_snapshot
            self.get_logger().info('Offscreen graphics: ' + json.dumps(self.worker.info))
            if value('web_port') >= 0:
                self.http, self.http_thread = start_http(
                    self.app, value('web_host'), value('web_port'), character
                )
                self.get_logger().info(
                    f'Calibration UI: http://{value("web_host")}:{self.http.server_port}'
                )
            self.publisher = self.create_publisher(Image, 'request_screen_display', 1)
            self.performance_pub=self.create_publisher(String,'prootface/performance',1)
            self.performance_timer=self.create_timer(1.,self.publish_performance,
                clock=Clock(clock_type=ClockType.STEADY_TIME))
            # One UDP datagram can contain 39 faces. Depth 1 can evict the
            # selected face before the callback gets to filter by face_id.
            self.subscription = self.create_subscription(
                OSFData, value('input_topic'), self.on_measurement, 39
            )
            self.expression_subscription = self.create_subscription(
                FacialExpression, value('expression_topic'), self.on_expression, 10
            )
            self.control = self.create_client(ControlRequest, 'request_screen_control')
            self.sender = self.get_fully_qualified_name()
            self.has_grant = False
            self.request = None
            self.last_request = -1e9
            self.request_finished = False
            self.rejected = 0
            self.published = 0
            self.timer = self.create_timer(
                1 / ANIMATION_FPS, self.tick,
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )
        except BaseException:
            self.destroy_node()
            raise

    def on_measurement(self, message):
        try:
            self.app.ingest(measurement_from_ros(message, time.monotonic()))
        except ValueError:
            with self.app.lock:
                self.app.rejected += 1
            self.rejected += 1

    def request_control(self, now):
        if self.request_finished:
            return
        if self.request is not None:
            if not self.request.done():
                return
            try:
                response = self.request.result()
                self.has_grant = bool(response.success)
                self.request_finished = True
                if not self.has_grant:
                    self.get_logger().error('Screen control denied: ' + response.message)
            except Exception as exc:
                self.get_logger().warning('Screen control request failed: ' + str(exc))
            self.request = None
            return
        if now - self.last_request >= 1 and self.control.service_is_ready():
            message = ControlRequest.Request()
            message.sender = self.sender
            self.request = self.control.call_async(message)
            self.last_request = now

    def on_expression(self, message):
        part = {'emotion': 'face', 'face': 'face', 'mouth': 'mouth', 'eyes': 'eyes'}.get(message.type)
        if part is None:
            return
        name = {'idle': 'neutral', 'smile': 'happy'}.get(message.expression, message.expression)
        try:
            self.app.select_expression(name, part=part, hold=message.override_time,
                                       transition=self.expression_transition)
        except ValueError as exc:
            self.expression_rejected += 1
            self.get_logger().warning('Expression command rejected: ' + str(exc))

    def performance_snapshot(self):
        return dict(**self.worker.performance_snapshot(),pipeline=self.metrics.snapshot())

    def publish_performance(self):
        message=String();message.data=json.dumps(self.app.performance_snapshot())
        self.performance_pub.publish(message)

    def tick(self):
        started=time.perf_counter()
        now = time.monotonic()
        if self.previous_tick is not None:
            self.metrics.observe('callback_interval',(now-self.previous_tick)*1000)
        self.previous_tick=now
        self.request_control(now)
        with self.app.lock:
            now = time.monotonic()
            self.app.tick(now)
        completed = self.worker.poll()
        age=time.monotonic()-completed.pose_time if completed is not None else None
        if completed is not None:
            self.metrics.observe('pose_age',max(0.,age*1000))
            if age<0 or age>TRACKING_TIMEOUT:
                self.metrics.event('stale_dropped')
        if (completed is not None and self.has_grant
                and 0 <= age <= TRACKING_TIMEOUT):
            packing=time.perf_counter()
            frame = Image()
            frame.sender = self.sender
            frame.height, frame.width = completed.pixels.shape[:2]
            frame.flip_second_screen = False
            frame.data = array('B', completed.pixels.tobytes())
            packed=time.perf_counter()
            self.publisher.publish(frame)
            self.metrics.observe('packing',(packed-packing)*1000)
            self.metrics.observe('publish',(time.perf_counter()-packed)*1000)
            self.metrics.event('published')
            self.published += 1
        with self.app.lock:
            sequence = self.app.sequence
            pose = dict(self.app.snapshot['pose'])
        if (sequence - 1) % self.stride == 0:
            self.worker.submit(sequence, now, pose)
        self.metrics.observe('callback_work',(time.perf_counter()-started)*1000)
        self.metrics.event('ticks')

    def destroy_node(self):
        if self._closed:
            return
        self._closed = True
        try:
            if hasattr(self, 'timer'):
                self.timer.cancel()
            if hasattr(self, 'performance_timer'):
                self.performance_timer.cancel()
            if hasattr(self, 'app'):
                self.app.stop.set()
            if self.http is not None:
                try:
                    self.http.shutdown()
                finally:
                    self.http.server_close()
                    self.http_thread.join(2)
        finally:
            try:
                if self.worker is not None:
                    self.worker.close()
            finally:
                super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ProotfaceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
