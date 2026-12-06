"""Dense WS panel output with an explicit map; legacy display entry stays intact."""
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.node import Node
from interface_pkg.msg import Image
from std_msgs.msg import String
import json
from prootface.metrics import Metrics
from .atlas_mapping import AtlasMap
from .driver_check import check_smi_devices,driver_strip_count,check_init_result,enable_fault_trace


class AtlasDisplay(Node):
    def __init__(self, *, driver=None, **kwargs):
        super().__init__('prootface_atlas_display_node', **kwargs)
        self.started = False
        self.driver = None
        self.last_frame = None
        self.cleared = False
        self._closed = False
        self.rejected = 0
        self.metrics = Metrics()
        self.previous_frame = None
        try:
            defaults = dict(
                panel_map='', brightness=3, driver_strips=8, stale_timeout=1.0,
                expected_side_width=0, expected_side_height=0,check_smi_devices=True,
            )
            for key, value in defaults.items():
                self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
            path = self.get_parameter('panel_map').value
            if not path:
                raise ValueError('panel_map must name the actual dense-WS LED coordinate file')
            self.mapping = AtlasMap.load(path)
            for key, actual in [('expected_side_width', self.mapping.width),
                                ('expected_side_height', self.mapping.height)]:
                expected = self.get_parameter(key).value
                if expected and expected != actual:
                    raise ValueError('Panel map does not match renderer ' + key)
            if self.mapping.num_strips != self.get_parameter('driver_strips').value:
                raise ValueError('Panel-map strip count must match the installed smileds driver build')
            self.stale_timeout = float(self.get_parameter('stale_timeout').value)
            if not math.isfinite(self.stale_timeout) or self.stale_timeout <= 0:
                raise ValueError('stale_timeout must be finite and positive')
            enable_fault_trace()
            if driver is None and self.get_parameter('check_smi_devices').value:
                self.get_logger().info('SMI preflight: checking /dev/mem and /dev/vcio access')
                check_smi_devices()
            if driver is None:
                self.get_logger().info('SMI stage: importing smileds')
                import smileds
                driver = smileds
            self.driver = driver
            self.get_logger().info('SMI driver: '+str(getattr(driver,'__file__','module path unavailable')))
            actual=driver_strip_count(driver,self.mapping.num_strips)
            if actual is None:
                self.get_logger().warning('Driver has no leds_num_strips API; using the explicitly configured strip count')
            else:
                self.get_logger().info('SMI driver compiled strips: '+str(actual))
            self.get_logger().info('SMI stage: leds_init')
            result=self.driver.leds_init(self.mapping.leds_per_strip,
                                         self.get_parameter('brightness').value)
            check_init_result(result)
            self.started = True
            self.get_logger().info(f'SMI ready: {self.mapping.num_strips} strips x {self.mapping.leds_per_strip} LEDs')
            self.subscription = self.create_subscription(Image, 'screen_display', self.on_frame, 1)
            self.performance_pub=self.create_publisher(String,'prootface/display_performance',1)
            self.performance_timer=self.create_timer(1.,self.publish_performance,
                clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.timer = self.create_timer(
                .1, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME)
            )
        except BaseException:
            self.destroy_node()
            raise

    def publish_performance(self):
        message=String();message.data=json.dumps(self.metrics.snapshot())
        self.performance_pub.publish(message)

    def on_frame(self, message):
        started=time.perf_counter()
        self.metrics.event('received')
        try:
            payload = self.mapping.rgb_bytes(
                message.data, message.width, message.height, message.flip_second_screen
            )
        except (ValueError, TypeError):
            self.rejected += 1
            self.metrics.event('rejected')
            return
        mapped=time.perf_counter()
        self.driver.leds_set(payload)
        loaded=time.perf_counter()
        self.driver.leds_send()
        sent=time.perf_counter()
        self.metrics.observe('mapping',(mapped-started)*1000)
        self.metrics.observe('leds_set',(loaded-mapped)*1000)
        self.metrics.observe('leds_send',(sent-loaded)*1000)
        self.metrics.observe('callback_work',(sent-started)*1000)
        self.metrics.event('sent')
        self.last_frame = time.monotonic()
        if self.previous_frame is not None:
            self.metrics.observe('frame_interval',(self.last_frame-self.previous_frame)*1000)
        self.previous_frame=self.last_frame
        self.cleared = False

    def watchdog(self):
        if (self.last_frame is not None and not self.cleared
                and time.monotonic() - self.last_frame > self.stale_timeout):
            self.driver.leds_clear()
            self.cleared = True

    def destroy_node(self):
        if self._closed:
            return
        self._closed = True
        try:
            if hasattr(self,'performance_timer'):
                self.performance_timer.cancel()
            if self.started:
                self.started = False
                self.driver.leds_clear()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AtlasDisplay()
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
