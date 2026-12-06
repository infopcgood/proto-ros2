"""Check real ROS routing and optional visible LEDs, without changing user profiles."""
from array import array
import argparse
from collections import deque
from datetime import datetime
import importlib.util
import json
import os
from pathlib import Path
import socket
import struct
import sys
import tempfile
import time
import traceback
from urllib.request import urlopen
import zlib

from .driver_check import environment_report

STRIP_END_LEDS = 6
TAIL_PROBE_LEDS = 6


def strip_pattern(strip_index, strip_count, leds_per_strip, mark_ends=False, extra_tail=0):
    """Return full driver-order RGB bytes with just one strip selected."""
    if mark_ends:
        inner_leds = leds_per_strip - 2 * STRIP_END_LEDS
        if inner_leds < 0:
            raise ValueError('The strip-end test needs at least 12 LEDs per strip')
        selected = (
            bytes((0, 255, 0)) * STRIP_END_LEDS
            + bytes(3 * inner_leds)
            + bytes((0, 0, 255)) * STRIP_END_LEDS
        )
    else:
        selected = bytes((0, 0, 255)) * leds_per_strip
    selected += bytes((255, 0, 0)) * extra_tail
    stride = 3 * (leds_per_strip + extra_tail)
    return bytes(strip_index * stride) + selected + bytes((strip_count - strip_index - 1) * stride)


class Report:
    def __init__(self, directory):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.data = dict(started=datetime.now().astimezone().isoformat(), checks=[],
                         scope='Diagnostic graph; only the LED helper may be elevated. '
                               'Physical light requires human observation; no photon latency is measured. '
                               'The live boundary is existing OSFData; camera/Hailo internals are not instrumented.')

    def add(self, stage, status, detail, **values):
        self.data['checks'].append(dict(stage=stage, status=status, detail=detail, **values))
        print(f'[{status}] {stage}: {detail}', flush=True)
        self.save()

    def save(self):
        path = self.directory/'report.json'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(self.data, indent=2, default=str)+'\n')
        temporary.replace(path)

    def finish(self):
        statuses = [item['status'] for item in self.data['checks']]
        code = 1 if 'FAIL' in statuses else 2 if 'UNVERIFIED' in statuses else 0
        self.data['result'] = 'FAIL' if code == 1 else 'INCOMPLETE' if code == 2 else (
            'PASS_WITH_WARNINGS' if 'WARN' in statuses else 'PASS')
        self.data['finished'] = datetime.now().astimezone().isoformat()
        self.save()
        print(f'\n{self.data["result"]}: {self.directory/"report.json"}', flush=True)
        for status in ('FAIL','UNVERIFIED'):
            names=[item['stage'] for item in self.data['checks'] if item['status']==status]
            if names:print(status+': '+', '.join(names),flush=True)
        return code


class RecordingDriver:
    """Explicit software fallback; never reported as physical output."""
    __file__ = 'diagnostic recording driver (NO PHYSICAL OUTPUT)'
    def __init__(self, strips):
        self.strips = strips
        self.last_stats = {}
    def leds_num_strips(self): return self.strips
    def leds_init(self, leds, brightness): return True
    def leds_set(self, data): self.data = bytes(data)
    def leds_send(self):
        self.last_stats = dict(bytes=len(self.data), crc32=zlib.crc32(self.data), nonzero=any(self.data))
    def leds_clear(self): pass
    def close(self): pass


def synthetic_packet(profile, phase, face_id=0):
    """Original, generated landmarks/features; no private tracking recording."""
    opening = 0. if phase == 0 else .85
    width = .9 if phase == 2 else -.9 if phase == 3 else 0.
    scaled = lambda name, value: profile.ranges[name].rest+value*(
        profile.ranges[name].positive-profile.ranges[name].rest if value >= 0 else
        profile.ranges[name].rest-profile.ranges[name].negative)
    gap = 0. if phase == 0 else 100*profile.open_aperture
    points = [(0., 0.)]*68
    points[58], points[62] = (100., 200.), (200., 200.)
    for upper, lower, x in ((59,65,120.), (60,64,150.), (61,63,180.)):
        points[upper], points[lower] = (x, 200-gap/2), (x, 200+gap/2)
    names = ('eye_l','eye_r','eyebrow_steepness_l','eyebrow_updown_l','eyebrow_quirk_l',
             'eyebrow_steepness_r','eyebrow_updown_r','eyebrow_quirk_r',
             'mouth_corner_updown_l','mouth_corner_inout_l','mouth_corner_updown_r',
             'mouth_corner_inout_r','mouth_open','mouth_wide')
    values = dict.fromkeys(names, 0.)
    values.update(eye_l=1., eye_r=1., mouth_open=scaled('open', opening),
                  mouth_wide=scaled('width', width),
                  mouth_corner_updown_l=profile.ranges['corner_left'].rest,
                  mouth_corner_updown_r=profile.ranges['corner_right'].rest,
                  eyebrow_updown_l=profile.ranges['brow_left'].rest,
                  eyebrow_updown_r=profile.ranges['brow_right'].rest)
    header = struct.pack('<di4fBf4f3f3f', time.monotonic(), face_id, 640.,480.,1.,1.,1,.01,
                         0.,0.,0.,1.,0.,0.,0.,0.,0.,0.)
    return (header+struct.pack('<68f', *([1.]*68))+
            struct.pack('<136f', *(v for point in points for v in point))+
            struct.pack('<210f', *([0.]*210))+
            struct.pack('<14f', *(values[name] for name in names)))


def observe(report, stage, question, physical, non_interactive):
    if not physical:
        report.add(stage, 'SKIP', 'No active physical driver; software calls are not visible-light proof')
        return
    if non_interactive or not sys.stdin.isatty():
        report.add(stage, 'UNVERIFIED', 'Driver calls completed; no human observation was supplied')
        return
    answer = input(question+' [y/n/Enter=unverified] ').strip().lower()
    report.add(stage, 'PASS' if answer == 'y' else 'FAIL' if answer == 'n' else 'UNVERIFIED',
               'Human observed the expected output' if answer == 'y' else
               'Expected output was not observed' if answer == 'n' else 'No physical confirmation')


def probe_strip_tail(args, report, mapping, spin):
    """Send a longer frame with the original end and the extra slots marked."""
    from ._pipeline_driver import DriverLink

    spec = importlib.util.find_spec('smileds')
    if spec is None or not spec.origin:
        raise RuntimeError('smileds is not installed for '+sys.executable)
    strip = args.probe_strip_tail
    original_length = mapping.leds_per_strip
    probe_length = original_length + TAIL_PROBE_LEDS
    frame = strip_pattern(strip-1, mapping.num_strips, original_length,
                          mark_ends=True, extra_tail=TAIL_PROBE_LEDS)
    driver = DriverLink(
        spec.origin, report.directory/'native-driver.log', mapping.num_strips,
        probe_length, args.brightness, args.sudo_driver,
        not args.non_interactive and sys.stdin.isatty(),
    )
    try:
        driver.leds_init(probe_length, args.brightness)
        print(f'Strip {strip}, {probe_length} slots per driver output. Watch now.', flush=True)
        print(f'Green: 1–{STRIP_END_LEDS}. Blue: {original_length-STRIP_END_LEDS+1}–{original_length}. '
              f'Red: {original_length+1}–{probe_length}. Other strips are dark.', flush=True)
        deadline = time.monotonic() + args.pattern_seconds
        while time.monotonic() < deadline:
            driver.leds_set(frame)
            driver.leds_send()
            spin(min(.1, max(0., deadline - time.monotonic())))
        driver.leds_clear()
        report.add(
            'tail_probe_send', 'PASS', 'Longer diagnostic frame sent',
            strip=strip, map_length=original_length, driver_length=probe_length,
            blue_slots=[original_length-STRIP_END_LEDS+1, original_length],
            red_slots=[original_length+1, probe_length], driver=driver.last_stats,
        )
    finally:
        driver.close()
    observe(report, 'physical_tail_probe', 'Did you see the green or blue markers on the selected strip?',
            True, args.non_interactive)


def run(args, report, supplied_driver=None, physical_override=False):
    report.data['environment'] = environment_report()
    report.save()
    import numpy as np
    from prootface.calibration import Profile
    from .atlas_mapping import AtlasMap
    from ._pipeline_driver import DriverLink

    report.data['configuration'] = dict(core_root=args.core_root, panel_map=args.panel_map,
                                         fps=args.fps, software_only=args.software_only,
                                         live_topic=args.live_topic, strip_ends=args.strip_ends,
                                         probe_strip_tail=args.probe_strip_tail)
    report.save()
    mapping = AtlasMap.load(args.panel_map)
    if (args.strip_ends or args.probe_strip_tail is not None) and mapping.leds_per_strip < 2 * STRIP_END_LEDS:
        raise ValueError('Strip marker tests need at least 12 LEDs per strip')
    if args.probe_strip_tail is not None and not 1 <= args.probe_strip_tail <= mapping.num_strips:
        raise ValueError(f'--probe-strip-tail must be between 1 and {mapping.num_strips}')
    if args.profile:
        profile = Profile.from_dict(json.loads(args.profile.read_text()))
    else:
        profile = Profile()
    # Always use a separate diagnostic copy; the user's profile is never written.
    descriptor,name=tempfile.mkstemp(prefix='diagnostic-profile-',suffix='.json',dir=report.directory)
    profile_path=Path(name)
    with os.fdopen(descriptor,'w') as output:
        json.dump(profile.to_dict(),output,indent=2)
    report.add('environment_and_map', 'PASS', 'Core, render dependencies and explicit map loaded',
               python=sys.executable, slots=mapping.leds_per_strip*mapping.num_strips,
               strips=mapping.num_strips, leds_per_strip=mapping.leds_per_strip,
               side_size=[mapping.width,mapping.height])

    driver, physical = supplied_driver, physical_override
    nodes, executor, context = [], None, None
    try:
        # ROS preflight precedes GPIO ownership or privileged-child startup.
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.parameter import Parameter
            from interface_pkg.msg import Image, OSFData, FacialExpression
            from interface_pkg.srv import ControlRequest
            from screen_dispatcher_pkg.screen_dispatcher import ScreenDispatcherNode
        except (ImportError, OSError) as exc:
            (report.directory/'error.log').write_text(traceback.format_exc())
            report.add(
                'ros_imports', 'FAIL',
                f'{sys.executable} could not load the ROS dependencies ({exc}). '
                'Source the ROS base and the workspace that built interface_pkg and '
                'screen_dispatcher_pkg, usually with source ~/proto-ros2/install/setup.bash. '
                'If the imports still fail, check that both packages were built for this '
                'Python interpreter. See PIPELINE_CHECK.md and error.log.',
                missing_module=getattr(exc, 'name', None),
            )
            return
        from prootface.ros_input import measurement_from_ros
        from .atlas_display import AtlasDisplay
        from .node import ProotfaceNode
        from .osf_input import OSFInput
        report.add('ros_imports', 'PASS', 'rclpy, generated project interfaces and production adapters imported')
        # The original dispatcher accepts no Context keyword. Use the process's
        # own default context and namespace remap, without changing its source.
        namespace = '/prootface_check_'+str(os.getpid())
        rclpy.init(args=['--ros-args','-r','__ns:='+namespace])
        context = rclpy.get_default_context()
        executor = SingleThreadedExecutor()
        report.data['namespace'] = namespace
        parameters = lambda **values: [Parameter(key,value=value) for key,value in values.items()]
        def add(node):
            nodes.append(node);executor.add_node(node);return node
        def spin(seconds, action=None):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                if action: action()
                executor.spin_once(timeout_sec=.01)
        def wait(predicate, seconds=6.):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                if predicate(): return True
            return bool(predicate())

        probe = add(Node('pipeline_probe'))
        # No second process may own the SMI pins while this check runs.
        spin(1.5)  # Allow local DDS graph discovery before checking owners.
        conflicts = [name for name, ns in probe.get_node_names_and_namespaces()
                     if ns != namespace and name in ('prootface_atlas_display_node','proto_panel_display_node')]
        if conflicts and not args.software_only:
            raise RuntimeError('Stop the existing LED output before this test: '+', '.join(conflicts))
        report.add('exclusive_output', 'PASS', 'No conflicting ROS LED-output node detected; external non-ROS owners cannot be detected')

        if args.probe_strip_tail is not None:
            probe_strip_tail(args, report, mapping, spin)
            return

        external = dict(valid=0, rejected=0, last=None)
        forward = [False]
        if probe.resolve_topic_name(args.live_topic)==probe.resolve_topic_name('osf_data'):
            raise ValueError('The external live topic must differ from the synthetic diagnostic input')
        source = probe.create_publisher(OSFData, 'osf_data', 39)
        def on_live(message):
            try:
                observation = measurement_from_ros(message,time.monotonic())
                if not observation.valid or observation.face_id != args.face_id: return
                external['valid'] += 1;external['last'] = time.monotonic()
                if forward[0]: source.publish(message)
            except ValueError:
                external['rejected'] += 1
        live_sub = probe.create_subscription(OSFData,args.live_topic,on_live,39)
        if not args.skip_live:
            print('Checking external OpenSeeFace topic '+args.live_topic+'…',flush=True)
            spin(args.live_seconds)
            report.add('external_osf_input', 'PASS' if external['valid'] else 'FAIL',
                       'Valid OSFData observed' if external['valid'] else
                       'No valid selected-face OSFData; start the upstream tracker/receiver to check real input',
                       valid=external['valid'],rejected=external['rejected'])
        else:
            report.add('external_osf_input','SKIP','Explicit --skip-live; camera/Hailo inference is not verified')

        if driver is None and not args.software_only:
            try:
                spec = importlib.util.find_spec('smileds')
                if spec is None or not spec.origin:
                    raise RuntimeError('smileds is not installed for '+sys.executable)
                driver = DriverLink(spec.origin,report.directory/'native-driver.log',mapping.num_strips,
                                    mapping.leds_per_strip,args.brightness,args.sudo_driver,
                                    not args.non_interactive and sys.stdin.isatty())
                driver.leds_init(mapping.leds_per_strip,args.brightness)
                physical = True
                report.add('native_driver','PASS','Native import, strip query, device preflight and initialization completed',
                           helper=driver.metadata)
            except Exception as exc:
                if driver is not None: driver.close()
                driver = None
                report.add('native_driver','FAIL',str(exc))
        if driver is None:
            driver = RecordingDriver(mapping.num_strips)
            report.add('physical_output','SKIP' if args.software_only else 'UNVERIFIED',
                       'Using an explicitly labelled recording driver for remaining software checks')

        # First separate electrical/native-driver output from ROS rendering.
        driver.leds_init(mapping.leds_per_strip,args.brightness)
        print(('Physical' if physical else 'Recording-only')+' LED check: RED, GREEN, BLUE, then one strip at a time.',flush=True)
        slots = mapping.leds_per_strip*mapping.num_strips
        def raw_frame(data, seconds):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                driver.leds_set(data);driver.leds_send();spin(min(.1,max(0.,deadline-time.monotonic())))
        for color in ((255,0,0),(0,255,0),(0,0,255)):
            raw_frame(bytes(color)*slots,args.pattern_seconds)
        if args.strip_ends:
            print('Strip ends in driver order. Green marks the first six slots and blue marks the last six.', flush=True)
        strip_seconds = args.pattern_seconds if args.strip_ends else .15
        for strip in range(mapping.num_strips):
            if args.strip_ends:
                print(f'Strip {strip + 1} of {mapping.num_strips}', flush=True)
            data = strip_pattern(strip, mapping.num_strips, mapping.leds_per_strip, args.strip_ends)
            raw_frame(data, strip_seconds)
        driver.leds_clear()
        observe(report,'physical_rgb','Did the panel show red, green, blue and moving sections?',physical,args.non_interactive)

        dispatcher = add(ScreenDispatcherNode())
        display = add(AtlasDisplay(driver=driver,parameter_overrides=parameters(
            panel_map=str(args.panel_map),driver_strips=mapping.num_strips,brightness=args.brightness,
            expected_side_width=mapping.width,expected_side_height=mapping.height,check_smi_devices=False)))
        received = deque(maxlen=240)
        def on_frame(message):
            received.append(dict(sender=message.sender,width=message.width,height=message.height,
                                 crc32=zlib.crc32(bytes(message.data)),
                                 nonzero=bool(np.frombuffer(message.data,dtype=np.uint8).any())))
        frame_sub = probe.create_subscription(Image,'screen_display',on_frame,1)
        publisher = probe.create_publisher(Image,'request_screen_display',1)
        client = probe.create_client(ControlRequest,'request_screen_control')
        if not wait(lambda: client.service_is_ready() and publisher.get_subscription_count()>0):
            raise RuntimeError('Dispatcher service/subscriber discovery failed')
        request=ControlRequest.Request();request.sender=probe.get_fully_qualified_name()
        future=client.call_async(request)
        if not wait(future.done) or not future.result().success:
            raise RuntimeError('Dispatcher rejected the diagnostic screen-control request')
        before=display.metrics.snapshot()['counts'].get('sent',0)
        image=Image();image.sender=request.sender;image.width=mapping.width*2;image.height=mapping.height
        image.flip_second_screen=False
        image.data=array('B',bytes((255,0,0))*image.width*image.height)  # BGR blue
        next_pattern=[0.]
        def publish_pattern():
            if time.monotonic()>=next_pattern[0]:
                publisher.publish(image);next_pattern[0]=time.monotonic()+.1
        spin(max(.5,args.pattern_seconds),publish_pattern)
        routed=display.metrics.snapshot()['counts'].get('sent',0)-before
        if routed<=0 or not received: raise RuntimeError('No frames reached the mapped LED backend through screen_display')
        report.add('dispatcher_and_map','PASS','Image ownership, dispatcher, atlas validation, BGR/RGB map and driver sends completed',frames=routed)

        # Construct the face producer after the pattern grant so its normal
        # one-shot ownership request is the final grant.
        receiver=add(OSFInput(parameter_overrides=parameters(udp_port=0)))
        face=add(ProotfaceNode(parameter_overrides=parameters(character_path=str(args.character),
            profile_path=str(profile_path),side_width=mapping.width,side_height=mapping.height,
            presentation_fps=args.fps,web_port=0,face_id=args.face_id,input_mode='live')))
        if not wait(lambda: face.has_grant and receiver.pub.get_subscription_count()>0):
            raise RuntimeError('Face producer could not obtain ownership or discover the UDP input publisher')
        renderer=face.worker.info
        software=any(name in renderer.get('renderer','').lower() for name in ('llvmpipe','softpipe','swiftshader'))
        report.add('graphics','WARN' if software else 'PASS','Software renderer' if software else 'Native EGL renderer initialized',graphics=renderer)
        button=probe.create_publisher(FacialExpression,'facial_expression',10)
        if not wait(lambda: button.get_subscription_count()>0): raise RuntimeError('Expression topic discovery failed')
        udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        hashes=set();apertures=[];before=display.metrics.snapshot()['counts'].get('sent',0)
        started=time.monotonic();next_input=[0.];selected=[None]
        phases=set();expressions=list(face.app.expression_rig.available)
        print('Animating the real character through UDP → ROS → controller → EGL → dispatcher → LEDs…',flush=True)
        def synthetic_input():
            now=time.monotonic();elapsed=now-started
            if now>=next_input[0]:
                phase=int(elapsed/.35)%4;phases.add(phase)
                udp.sendto(synthetic_packet(profile,phase,args.face_id),receiver.socket.getsockname())
                next_input[0]=now+1/30
            expression=expressions[int(elapsed/1.2)%len(expressions)]
            if expression!=selected[0]:
                command=FacialExpression();command.type='emotion';command.expression=expression;command.override_time=0.
                button.publish(command);selected[0]=expression
            if received and received[-1]['sender']==face.sender:
                hashes.add(received[-1]['crc32'])
            apertures.append(face.app.snapshot.get('pose',{}).get('aperture',0.))
            if len(apertures)>240:del apertures[0]
        try:
            spin(args.seconds,synthetic_input)
            delivered=display.metrics.snapshot()['counts'].get('sent',0)-before
            if face.app.received<4 or delivered<2 or len(hashes)<2 or max(apertures,default=0.)<.1 or not any(x['nonzero'] for x in received):
                raise RuntimeError('Synthetic input did not produce changing visible-content atlas frames')
            report.add('udp_to_native_output','PASS','Generated OSF packets drove changing current-character frames and driver sends',
                       input_frames=face.app.received,output_frames=delivered,distinct_atlas_frames=len(hashes),
                       actual_output_hz=delivered/args.seconds,phases=sorted(phases),max_aperture=max(apertures))
            if delivered/args.seconds < args.fps*.8:
                report.add('presentation_cadence','WARN','Output fell below 80% of requested cadence; inspect stage timings',
                           requested_fps=args.fps,actual_hz=delivered/args.seconds)
            with urlopen(f'http://127.0.0.1:{face.http.server_port}/api/performance',timeout=3) as response:
                report.data['face_performance']=json.load(response)
            report.add('http_and_timings','PASS','The real calibration/control HTTP server returned pipeline performance')
            observe(report,'physical_face','Did the panel show the animated face and expression changes?',physical,args.non_interactive)
            spin(.45)
            if face.app.snapshot.get('tracking'):
                raise RuntimeError('Tracking did not expire after synthetic input stopped')
            report.add('tracking_loss','PASS','The controller detected stale input and relaxed toward rest')
            if not args.skip_live and external['valid']:
                print('Live-input check: move your mouth in view of the running tracker now.',flush=True)
                external_before=external['valid'];forward[0]=True
                spin(args.live_seconds);forward[0]=False
                fresh=external['valid']>external_before and face.app.snapshot.get('tracking')
                report.add('live_input_to_output','PASS' if fresh else 'FAIL',
                           'Real external OSFData was relayed through the same controller/output path' if fresh else
                           'External input stopped or did not become live at the face controller')
                if fresh:
                    observe(report,'physical_live','Did the displayed face follow your live movement?',physical,args.non_interactive)
        finally:
            udp.close()
            report.data['display_performance']=display.metrics.snapshot()
            report.data['last_driver_send']=driver.last_stats
            report.data['external_input']=external
            if physical: report.data['driver_helper']=driver.metadata
            report.save()
    finally:
        for node in reversed(nodes):
            try:
                if executor: executor.remove_node(node)
                node.destroy_node()
            except Exception as exc:
                report.add('cleanup','WARN',str(exc))
        if executor: executor.shutdown()
        if context and context.ok():
            import rclpy
            rclpy.shutdown()
        if driver: driver.close()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--core-root',type=Path,default=Path.home()/'prootface')
    parser.add_argument('--panel-map',type=Path)
    parser.add_argument('--character',type=Path)
    parser.add_argument('--profile',type=Path,help='Optional wearer profile to READ; a private diagnostic copy is used')
    parser.add_argument('--report-dir',type=Path)
    parser.add_argument('--sudo-driver',action='store_true',help='Elevate only the isolated native LED helper')
    parser.add_argument('--software-only',action='store_true',help='Explicit recording driver; no physical output')
    parser.add_argument('--non-interactive',action='store_true',help='Physical observations remain UNVERIFIED')
    parser.add_argument('--skip-live',action='store_true',help='Skip external tracker input; synthetic UDP path is still tested')
    parser.add_argument('--live-topic',default='/osf_data')
    parser.add_argument('--face-id',type=int,default=0)
    parser.add_argument('--fps',type=int,choices=[6,12,24],default=24)
    parser.add_argument('--seconds',type=float,default=6.)
    parser.add_argument('--live-seconds',type=float,default=3.)
    parser.add_argument('--pattern-seconds',type=float,default=.8)
    parser.add_argument('--strip-ends',action='store_true',
                        help='Mark each strip’s first six green and last six blue for --pattern-seconds')
    parser.add_argument('--probe-strip-tail', type=int, metavar='STRIP',
                        help='Test one strip with six extra red slots after its original blue end')
    parser.add_argument('--brightness',type=int,default=3)
    args=parser.parse_args(argv)
    if args.probe_strip_tail is not None and args.software_only:
        parser.error('--probe-strip-tail requires physical LED output')
    if not args.live_topic.startswith('/'):
        parser.error('--live-topic must be absolute, such as /osf_data')
    if not 2<=args.seconds<=60 or not .1<=args.pattern_seconds<=3 or not .2<=args.live_seconds<=30 or not 1<=args.brightness<=10 or args.face_id<0:
        parser.error('Durations/counts out of bounds; brightness is limited to 1..10 percent')
    args.core_root=args.core_root.expanduser().resolve()
    sys.path.insert(0,str(args.core_root))
    os.environ['PROOTFACE_CORE_ROOT']=str(args.core_root)
    args.character=(args.character or args.core_root/'assets/current/character.json').expanduser().resolve()
    if args.panel_map is None:
        args.panel_map=Path(__file__).resolve().parents[1]/'config/single-panel-256x144.json'
        if not args.panel_map.is_file():
            try:
                from ament_index_python.packages import get_package_share_directory
                args.panel_map=Path(get_package_share_directory('prootface_pkg'))/'config/single-panel-256x144.json'
            except (ImportError,LookupError):
                pass
    args.panel_map=args.panel_map.expanduser().resolve()
    if args.profile: args.profile=args.profile.expanduser().resolve()
    directory=args.report_dir or args.core_root/'local'/('pipeline-check-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+str(os.getpid()))
    report=Report(directory.expanduser().resolve())
    if args.probe_strip_tail is not None:
        print('This test sends a low-brightness strip pattern. Stop other LED output first. Ctrl+C stops the check.', flush=True)
    else:
        print('This test sends low-brightness patterns and an animated face. Stop other LED output first. Ctrl+C stops the check.',flush=True)
    try:
        if not (args.core_root/'prootface/demo.py').is_file():
            raise RuntimeError('--core-root must point to the updated core checkout containing prootface/demo.py')
        run(args,report)
    except KeyboardInterrupt:
        report.add('interrupted','FAIL','Stopped by user; cleanup attempted')
    except Exception as exc:
        (report.directory/'error.log').write_text(traceback.format_exc())
        detail = f'{type(exc).__name__}: {exc}. See error.log.'
        if (report.directory/'native-driver.log').is_file():
            detail += ' Native driver output is in native-driver.log.'
        report.add('pipeline', 'FAIL', detail)
    return report.finish()


if __name__=='__main__':
    raise SystemExit(main())
