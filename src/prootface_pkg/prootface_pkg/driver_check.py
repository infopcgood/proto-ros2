"""Read-only environment report and explicit checks before native SMI calls."""
import argparse
import faulthandler
import importlib
import importlib.metadata
import importlib.util
import grp
import json
import os
import platform
import stat
import struct
import sys

SMI_DEVICES=(('/dev/mem',os.O_RDWR|os.O_SYNC),('/dev/vcio',os.O_RDONLY))


def enable_fault_trace():
    try:
        faulthandler.enable(all_threads=True)
    except (OSError,ValueError,RuntimeError,AttributeError):
        pass


def check_smi_devices(open_device=None,close_device=None):
    """Open/close required devices without mapping registers or sending LEDs."""
    open_device=open_device or os.open
    close_device=close_device or os.close
    checked=[]
    for path,flags in SMI_DEVICES:
        try:
            descriptor=open_device(path,flags|getattr(os,'O_CLOEXEC',0))
        except OSError as exc:
            raise RuntimeError(
                f'SMI hardware access check failed for {path} (uid {os.geteuid()}): {exc}. '
                'Native LED initialization was not called. The upstream driver needs '
                'raw-memory and VideoCore mailbox access; GPU render/video permissions '
                'are separate. Run only the LED backend with the required hardware access.'
            ) from exc
        close_device(descriptor)
        checked.append(path)
    return checked


def driver_strip_count(driver,expected):
    query=getattr(driver,'leds_num_strips',None)
    if not callable(query):
        return None
    actual=query()
    if type(actual) is not int or actual<=0:
        raise ValueError('smileds.leds_num_strips returned an invalid count: '+repr(actual))
    if actual!=expected:
        raise ValueError(f'Installed smileds reports {actual} strips; map/configuration expects {expected}. '
                         'No native initialization or pixel send was attempted.')
    return actual


def check_init_result(result):
    if result is False:
        raise RuntimeError('smileds.leds_init returned False; output was not started and leds_clear will not be called')


def _group_name(gid):
    try:
        return grp.getgrgid(gid).gr_name
    except KeyError:
        return str(gid)


def environment_report():
    devices={}
    for path in ('/dev/dri/renderD128','/dev/dri/card0','/dev/mem','/dev/vcio'):
        try:
            item=os.stat(path)
            devices[path]=dict(mode=stat.filemode(item.st_mode),uid=item.st_uid,gid=item.st_gid,group=_group_name(item.st_gid),
                              readable=os.access(path,os.R_OK),writable=os.access(path,os.W_OK))
        except OSError as exc:
            devices[path]=dict(error=str(exc))
    try:
        spec=importlib.util.find_spec('smileds')
        origin=spec.origin if spec else None
    except (ImportError,ValueError) as exc:
        origin=str(exc)
    try:
        version=importlib.metadata.version('smileds')
    except importlib.metadata.PackageNotFoundError:
        version=None
    return dict(python=sys.executable,machine=platform.machine(),pointer_bits=struct.calcsize('P')*8,
                uid=os.geteuid(),groups=[dict(gid=g,name=_group_name(g)) for g in os.getgroups()],driver_path=origin,driver_version=version,
                devices=devices)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--query-driver',action='store_true',help='Import native driver and query compiled strip count')
    parser.add_argument('--initialize',action='store_true',help='Explicitly initialize and clear LEDs after device checks')
    parser.add_argument('--strips',type=int,default=8)
    parser.add_argument('--leds-per-strip',type=int,default=150)
    parser.add_argument('--brightness',type=int,default=3)
    args=parser.parse_args(argv)
    if args.strips<=0 or args.leds_per_strip<=0 or not 0<=args.brightness<=100:
        parser.error('Positive strip/LED counts and brightness 0..100 are required')
    enable_fault_trace()
    print(json.dumps(environment_report(),indent=2),flush=True)
    try:
        if args.initialize:
            print('Stage: checking SMI device access',flush=True)
            check_smi_devices()
        if args.query_driver or args.initialize:
            print('Stage: importing smileds',flush=True)
            driver=importlib.import_module('smileds')
            actual=driver_strip_count(driver,args.strips)
            print('Compiled strip count: '+str(actual if actual is not None else 'API unavailable'),flush=True)
        if args.initialize:
            print('Stage: smileds.leds_init',flush=True)
            check_init_result(driver.leds_init(args.leds_per_strip,args.brightness))
            print('Stage: initialized; clearing LEDs',flush=True)
            driver.leds_clear()
            print('Native initialization and clear completed',flush=True)
    except (OSError,RuntimeError,ValueError,ImportError) as exc:
        parser.exit(2,str(exc)+'\n')


if __name__=='__main__':
    main()
