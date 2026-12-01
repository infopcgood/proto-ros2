import errno
import unittest
from types import SimpleNamespace
from prootface_pkg.driver_check import check_smi_devices,driver_strip_count,check_init_result


class DriverCheckTests(unittest.TestCase):
    def test_device_access_is_checked_and_handles_are_closed_without_mapping(self):
        opened=[];closed=[]
        def open_device(path,flags):
            opened.append(path)
            return len(opened)+10
        self.assertEqual(check_smi_devices(open_device,closed.append),['/dev/mem','/dev/vcio'])
        self.assertEqual(closed,[11,12])

    def test_permission_failure_stops_before_native_initialization(self):
        closed=[]
        def denied(path,flags):
            raise PermissionError(errno.EACCES,'Permission denied',path)
        with self.assertRaisesRegex(RuntimeError,'/dev/mem.*Native LED initialization was not called'):
            check_smi_devices(denied,closed.append)
        self.assertEqual(closed,[])

    def test_mailbox_failure_occurs_after_first_handle_was_closed(self):
        closed=[]
        def opener(path,flags):
            if path=='/dev/vcio':
                raise FileNotFoundError(errno.ENOENT,'No such device',path)
            return 5
        with self.assertRaisesRegex(RuntimeError,'/dev/vcio'):
            check_smi_devices(opener,closed.append)
        self.assertEqual(closed,[5])

    def test_compiled_count_must_match_before_any_driver_init(self):
        self.assertEqual(driver_strip_count(SimpleNamespace(leds_num_strips=lambda:8),8),8)
        for value in (16,True,0,None):
            with self.assertRaises(ValueError):
                driver_strip_count(SimpleNamespace(leds_num_strips=lambda:value),8)
        self.assertIsNone(driver_strip_count(SimpleNamespace(),8))

    def test_false_init_fails_and_legacy_none_return_remains_supported(self):
        with self.assertRaisesRegex(RuntimeError,'returned False'):
            check_init_result(False)
        check_init_result(True)
        check_init_result(None)
