#!/usr/bin/env python3
"""Run directly from the checkout; no new colcon install is needed for this script."""
import os
from pathlib import Path
import sys

package_root=Path(__file__).resolve().parents[1]
core=Path.home()/'prootface'
if '--core-root' in sys.argv:
    index=sys.argv.index('--core-root')
    if index+1<len(sys.argv):core=Path(sys.argv[index+1]).expanduser()
else:
    for argument in sys.argv[1:]:
        if argument.startswith('--core-root='):core=Path(argument.split('=',1)[1]).expanduser()
if (core/'prootface/__init__.py').is_file():
    os.environ['PROOTFACE_CORE_ROOT']=str(core.resolve())
else:
    os.environ.pop('PROOTFACE_CORE_ROOT',None)
sys.path[:0]=[str(package_root),str(core.resolve())]

from prootface_pkg.pipeline_check import main

if __name__=='__main__':
    raise SystemExit(main())
