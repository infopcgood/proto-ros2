import io
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

from prootface.calibration import Profile, Range
from prootface.model import retarget
from prootface.openseeface import decode_packet
from prootface_pkg._pipeline_driver import DriverLink
from prootface_pkg.pipeline_check import Report, observe, probe_strip_tail, strip_pattern, synthetic_packet


class PipelineCheckTests(unittest.TestCase):
    def test_tail_probe_sends_156_slots_and_preserves_original_end_on_strip_three(self):
        with tempfile.TemporaryDirectory() as directory, redirect_stdout(io.StringIO()):
            root = Path(directory)
            module = root/'smileds.py'
            module.write_text(
                'from pathlib import Path\n'
                'def leds_num_strips(): return 8\n'
                'def leds_init(leds, brightness): return (leds, brightness) == (156, 3)\n'
                'def leds_set(data): Path(__file__).with_suffix(".bin").write_bytes(data)\n'
                'def leds_send(): pass\n'
                'def leds_clear(): pass\n'
            )
            def test_link(*values):
                return DriverLink(*values, skip_devices=True)

            args = SimpleNamespace(probe_strip_tail=3, brightness=3, sudo_driver=False,
                                   non_interactive=True, pattern_seconds=.1)
            report = Report(root)
            mapping = SimpleNamespace(leds_per_strip=150, num_strips=8)
            with patch('prootface_pkg._pipeline_driver.DriverLink', side_effect=test_link):
                with patch('prootface_pkg.pipeline_check.importlib.util.find_spec',
                           return_value=SimpleNamespace(origin=str(module))):
                    probe_strip_tail(args, report, mapping, time.sleep)

            data = module.with_suffix('.bin').read_bytes()
            stride = 156 * 3
            self.assertEqual(len(data), 8 * stride)
            self.assertEqual(data[:2*stride] + data[3*stride:], bytes(7 * stride))
            strip = data[2*stride:3*stride]
            self.assertEqual(strip[:18], bytes((0, 255, 0)) * 6)
            self.assertEqual(strip[18:144*3], bytes((144-6)*3))
            self.assertEqual(strip[144*3:150*3], bytes((0, 0, 255)) * 6)
            self.assertEqual(strip[150*3:], bytes((255, 0, 0)) * 6)
            self.assertEqual(report.data['checks'][-1]['status'], 'UNVERIFIED')

    def test_strip_end_markers_address_each_output_in_driver_order(self):
        green = bytes((0, 255, 0))
        blue = bytes((0, 0, 255))
        for index in range(8):
            data = strip_pattern(index, 8, 150, mark_ends=True)
            strips = [data[start:start+450] for start in range(0, len(data), 450)]
            self.assertEqual(len(strips), 8)
            self.assertEqual(strips[index], green*6 + bytes(138*3) + blue*6)
            self.assertTrue(all(strip == bytes(450) for i, strip in enumerate(strips) if i != index))
        self.assertEqual(strip_pattern(0, 1, 150), blue*150)
        with self.assertRaises(ValueError):
            strip_pattern(0, 1, 11, mark_ends=True)

    def fixture(self,root,strips=8,crash=False):
        marker=root/'calls.txt'
        module=root/'smileds.py'
        text='''import os,signal
from pathlib import Path
marker=Path(MARKER)
def record(text):
    with marker.open('a') as f:f.write(text+'\\n')
def leds_num_strips(): return STRIPS
def leds_init(*args):
    record('init')
    CRASH
    return True
def leds_set(data): record('set:'+str(len(data)))
def leds_send(): record('send')
def leds_clear(): record('clear')
'''.replace('MARKER',repr(str(marker))).replace('STRIPS',str(strips)).replace(
    'CRASH','os.kill(os.getpid(),signal.SIGSEGV)' if crash else 'pass')
        module.write_text(text)
        return module,marker

    def test_real_pipe_transport_exact_bytes_and_cleanup(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);module,marker=self.fixture(root)
            link=DriverLink(module,root/'driver.log',8,150,skip_devices=True)
            try:
                self.assertEqual(link.metadata['strips'],8)
                self.assertTrue(link.leds_init(150,3))
                link.leds_init(150,3)
                link.leds_set(bytes((10,20,30))*1200);link.leds_send()
                self.assertEqual(link.last_stats['bytes'],3600)
                self.assertTrue(link.last_stats['nonzero'])
                with self.assertRaises(ValueError):link.leds_set(b'bad')
            finally:link.close()
            calls=marker.read_text().splitlines()
            self.assertEqual(calls.count('init'),1)
            self.assertIn('set:3600',calls)
            self.assertEqual(calls[-1],'clear')

    def test_strip_mismatch_never_initializes_hardware(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);module,marker=self.fixture(root,16)
            with self.assertRaisesRegex(RuntimeError,'16 strips'):
                DriverLink(module,root/'driver.log',8,150,skip_devices=True)
            self.assertFalse(marker.exists())

    def test_interactive_sudo_authenticates_the_helper_in_the_same_session(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            module, _ = self.fixture(root)
            sudo = root/'sudo'
            sudo.write_text(
                f'#!{sys.executable}\n'
                'import os,sys\n'
                f'assert os.getsid(0) == {os.getsid(0)}, "sudo lost the login session"\n'
                'assert sys.argv[1] == "--", "interactive sudo must allow a password prompt"\n'
                'os.execv(sys.argv[2],sys.argv[2:])\n'
            )
            sudo.chmod(0o700)
            with patch.dict(os.environ, {'PATH': f'{root}{os.pathsep}{os.environ["PATH"]}'}):
                with patch('prootface_pkg._pipeline_driver.os.geteuid', return_value=1000):
                    link = DriverLink(module, root/'driver.log', 8, 150,
                                      elevate=True, prompt=True, skip_devices=True)
            try:
                self.assertEqual(link.metadata['strips'], 8)
            finally:
                link.close()

    def test_startup_failure_reports_exit_stage_and_current_stderr(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            module = root/'smileds.py'
            module.write_text('import os\nos.write(2,b"missing native library\\n")\nos._exit(1)\n')
            log = root/'driver.log'
            log.write_text('stale error from another run\n')
            with self.assertRaises(RuntimeError) as result:
                DriverLink(module, log, 8, 150, skip_devices=True)
            self.assertIn('while import (exit 1)', str(result.exception))
            self.assertIn('missing native library', str(result.exception))
            self.assertIn(str(log), str(result.exception))
            self.assertNotIn('stale error from another run', str(result.exception))

    def test_native_crash_is_contained_and_logged(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);module,marker=self.fixture(root,crash=True)
            link=DriverLink(module,root/'driver.log',8,150,skip_devices=True,timeout=2.)
            try:
                with self.assertRaisesRegex(RuntimeError,'helper'):
                    link.leds_init(150,3)
            finally:link.close()
            self.assertIn('leds_init',(root/'driver.log').read_text())
            self.assertEqual(marker.read_text().splitlines(),['init'])

    def test_idle_child_clears_without_waiting_for_human_input(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);module,marker=self.fixture(root)
            link=DriverLink(module,root/'driver.log',8,150,skip_devices=True,idle_timeout=.1)
            try:
                link.leds_init(150,3);link.leds_set(bytes([10])*3600);link.leds_send()
                deadline=time.monotonic()+2
                while time.monotonic()<deadline and 'clear' not in marker.read_text():
                    time.sleep(.02)
                self.assertIn('clear',marker.read_text())
                link.leds_set(bytes(3600));link.leds_send()
                self.assertFalse(link.last_stats['nonzero'])
            finally:link.close()

    def test_no_physical_pass_is_inferred_from_driver_calls(self):
        with tempfile.TemporaryDirectory() as directory,redirect_stdout(io.StringIO()):
            report=Report(Path(directory))
            report.add('software','PASS','test')
            observe(report,'light','Seen?',True,True)
            self.assertEqual(report.finish(),2)
            data=json.loads((Path(directory)/'report.json').read_text())
            self.assertEqual(data['result'],'INCOMPLETE')
            self.assertEqual(data['checks'][-1]['status'],'UNVERIFIED')

    def test_synthetic_packets_respect_calibration_and_cover_articulation(self):
        profile=Profile()
        profile.ranges['open']=Range(1.,2.,0.)
        profile.ranges['width']=Range(2.,3.,1.)
        controls=[]
        for phase in range(4):
            records=decode_packet(synthetic_packet(profile,phase),time.monotonic())
            self.assertEqual(len(records),1)
            self.assertTrue(records[0].valid)
            controls.append(retarget(records[0],profile))
        self.assertEqual(controls[0]['seal'],1)
        self.assertGreater(controls[1]['opening'],.7)
        self.assertGreater(controls[2]['spread'],.8)
        self.assertGreater(controls[3]['rounding'],.8)
