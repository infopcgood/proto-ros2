"""Private JSON pipe relay: only this child loads the physical LED driver."""
import argparse
import base64
import importlib.util
import json
import os
from pathlib import Path
import selectors
import subprocess
import sys
import time
import zlib

if __package__:
    from .driver_check import check_smi_devices, check_init_result, enable_fault_trace
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from driver_check import check_smi_devices, check_init_result, enable_fault_trace


class Lines:
    def __init__(self, stream):
        self.stream = stream
        self.selector = selectors.DefaultSelector()
        self.selector.register(stream, selectors.EVENT_READ)
        self.buffer = bytearray()

    def read(self, timeout):
        deadline = time.monotonic()+timeout
        while b'\n' not in self.buffer:
            remaining = deadline-time.monotonic()
            if remaining <= 0 or not self.selector.select(remaining):
                raise TimeoutError('LED helper response timed out')
            data = os.read(self.stream.fileno(), 65536)
            if not data:
                raise EOFError('LED helper pipe closed')
            self.buffer.extend(data)
            if len(self.buffer) > 2_000_000:
                raise ValueError('Oversized LED helper message')
        line, _, self.buffer = self.buffer.partition(b'\n')
        return json.loads(line)

    def close(self):
        self.selector.close()


class DriverLink:
    """Same driver methods consumed by AtlasDisplay, with bounded RPC waits."""
    def __init__(self, module_file, log_path, strips, leds, brightness=3,
                 elevate=False, prompt=False, timeout=8., skip_devices=False, idle_timeout=3.):
        self.expected = strips*leds*3
        self.leds, self.brightness = leds, brightness
        self.pending = None
        self.initialized = False
        self.last_stats = {}
        self.events = []
        self.timeout = timeout
        self.elevated = elevate and os.geteuid()!=0
        self.log_path = Path(log_path)
        self.log = self.log_path.open('ab', buffering=0)
        self.log_start = os.fstat(self.log.fileno()).st_size
        command = [sys.executable, '-I', str(Path(__file__).resolve()), '--worker',
                   '--module-file', str(module_file), '--strips', str(strips),
                   '--leds', str(leds), '--brightness', str(brightness),'--idle',str(idle_timeout)]
        if skip_devices:
            command.append('--skip-devices')
        try:
            if self.elevated:
                # Keep the controlling terminal available. Authenticate the
                # actual command instead of reusing a ticket after setsid().
                command = ['sudo', *([] if prompt else ['-n']), '--', *command]
            self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=self.log, bufsize=0, start_new_session=not self.elevated)
            self.reader = Lines(self.process.stdout)
            startup_timeout = max(timeout, 120.) if self.elevated and prompt else timeout
            self.metadata = self._reply(startup_timeout)
            actual = self.metadata['strips']
            if actual is None:
                raise RuntimeError('Driver has no compiled-strip query; physical buffer size cannot be verified')
            if type(actual) is not int or actual != strips:
                raise RuntimeError(f'Native driver has {actual} strips, map has {strips}; no GPIO initialized')
            self.leds_num_strips = lambda: actual
            self.__file__ = self.metadata['module']
        except BaseException:
            self.close()
            raise

    def _failure(self, reason):
        stage = self.events[-1]['event'] if self.events else 'starting the helper'
        detail = f'LED helper {reason} while {stage} (exit {self.process.poll()})'
        try:
            with self.log_path.open('rb') as log:
                end = log.seek(0, os.SEEK_END)
                log.seek(max(self.log_start, end-4096))
                lines = log.read().decode(errors='replace').strip().splitlines()
        except OSError:
            lines = []
        if lines:
            detail += '\n' + '\n'.join(lines[-8:])
        return RuntimeError(f'{detail}\nFull log: {self.log_path}')

    def _reply(self, timeout=None):
        deadline = time.monotonic()+(self.timeout if timeout is None else timeout)
        try:
            while True:
                message = self.reader.read(max(.001, deadline-time.monotonic()))
                if 'event' in message:
                    self.events.append(message)
                    self.events = self.events[-30:]
                    continue
                if not message.get('ok'):
                    raise RuntimeError(message.get('error', 'Native LED helper failed'))
                return message.get('result')
        except EOFError as exc:
            try:
                self.process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                pass
            raise self._failure('closed its response pipe') from exc
        except TimeoutError as exc:
            raise self._failure('timed out') from exc

    def _call(self, operation, **values):
        if self.process.poll() is not None:
            raise self._failure('exited')
        data = (json.dumps(dict(operation=operation, **values))+'\n').encode()
        remaining=memoryview(data)
        try:
            while remaining:
                written = self.process.stdin.write(remaining)
                if not written:
                    raise BrokenPipeError('LED helper input closed')
                remaining = remaining[written:]
            self.process.stdin.flush()
        except BrokenPipeError as exc:
            raise self._failure('closed its input pipe') from exc
        return self._reply()

    def leds_init(self, leds, brightness):
        if (leds, brightness) != (self.leds, self.brightness):
            raise ValueError('Diagnostic driver configuration changed mid-test')
        if not self.initialized:
            self._call('init')
            self.initialized = True
        return True

    def leds_set(self, payload):
        if len(payload) != self.expected:
            raise ValueError('Incorrect driver payload length')
        self.pending = bytes(payload)

    def leds_send(self):
        if self.pending is None:
            raise ValueError('No LED payload supplied')
        self.last_stats = self._call('frame', rgb=base64.b64encode(self.pending).decode())

    def leds_clear(self):
        if self.initialized:
            self._call('clear')

    def close(self):
        process = getattr(self, 'process', None)
        if process is not None:
            try:
                process.stdin.close()
                if process.poll() is None:
                    process.wait(timeout=4)
            except (OSError, subprocess.TimeoutExpired):
                if process.poll() is None:
                    # Signal only this command. With sudo, the monitor forwards
                    # TERM. The terminal's process group includes the checker.
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=3)
            if hasattr(self, 'reader'):
                self.reader.close()
            process.stdout.close()
        if hasattr(self, 'log'):
            self.log.close()


def worker(args):
    # Keep native printf output out of the JSON protocol.
    protocol = os.fdopen(os.dup(1), 'w', buffering=1)
    os.dup2(2, 1)
    enable_fault_trace()
    try:
        import resource
        resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    except (ImportError,OSError,ValueError):
        pass
    emit = lambda value: protocol.write(json.dumps(value)+'\n')
    initialized, cleared, driver = False, True, None
    reader = Lines(sys.stdin.buffer)
    try:
        emit(dict(event='import', module=args.module_file))
        sys.path.insert(0,str(Path(args.module_file).resolve().parent))
        spec = importlib.util.spec_from_file_location('smileds', args.module_file)
        driver = importlib.util.module_from_spec(spec)
        sys.modules['smileds']=driver
        spec.loader.exec_module(driver)
        query = getattr(driver, 'leds_num_strips', None)
        actual = query() if callable(query) else None
        emit(dict(ok=True, result=dict(module=args.module_file, strips=actual, uid=os.geteuid())))
        while True:
            try:
                request = reader.read(args.idle)
            except TimeoutError:
                if initialized and not cleared:
                    driver.leds_clear()
                    cleared = True
                    emit(dict(event='idle_clear'))
                continue
            operation = request.get('operation')
            try:
                result = None
                if operation == 'init':
                    if actual != args.strips:
                        raise ValueError('Compiled driver strip count is not verified')
                    if not initialized:
                        if not args.skip_devices:
                            check_smi_devices()
                        emit(dict(event='leds_init'))
                        check_init_result(driver.leds_init(args.leds, args.brightness))
                        initialized = True
                elif operation == 'frame':
                    if not initialized:
                        raise RuntimeError('Driver is not initialized')
                    data = base64.b64decode(request['rgb'], validate=True)
                    if len(data) != args.strips*args.leds*3:
                        raise ValueError('RGB byte count does not match the compiled driver configuration')
                    started = time.perf_counter()
                    driver.leds_set(data)
                    loaded = time.perf_counter()
                    driver.leds_send()
                    finished = time.perf_counter()
                    cleared = False
                    result = dict(bytes=len(data), crc32=zlib.crc32(data), nonzero=any(data),
                                  load_ms=(loaded-started)*1000, send_ms=(finished-loaded)*1000)
                elif operation == 'clear':
                    if initialized:
                        driver.leds_clear()
                        cleared = True
                else:
                    raise ValueError('Unknown driver operation')
                emit(dict(ok=True, result=result))
            except Exception as exc:
                emit(dict(ok=False, error=f'{type(exc).__name__}: {exc}'))
    except EOFError:
        pass
    except Exception as exc:
        emit(dict(ok=False, error=f'{type(exc).__name__}: {exc}'))
    finally:
        if initialized and not cleared:
            driver.leds_clear()
        reader.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', action='store_true', required=True)
    parser.add_argument('--module-file', required=True)
    parser.add_argument('--strips', type=int, required=True)
    parser.add_argument('--leds', type=int, required=True)
    parser.add_argument('--brightness', type=int, default=3)
    parser.add_argument('--idle',type=float,default=3.,help=argparse.SUPPRESS)
    parser.add_argument('--skip-devices', action='store_true', help=argparse.SUPPRESS)
    worker(parser.parse_args())
