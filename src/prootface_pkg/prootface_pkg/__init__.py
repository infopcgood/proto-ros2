"""Optional explicit core selection, shared by all Prootface-owned executables."""
import os
from pathlib import Path
import sys

# Opt in through the single-panel preset or an explicitly supplied environment
# variable. Do not replace the ROS interpreter or change other packages.
_requested_core=os.environ.get('PROOTFACE_CORE_ROOT')
if _requested_core:
    _source_root=Path(_requested_core).expanduser().resolve()
    if not (_source_root/'prootface/__init__.py').is_file():
        raise RuntimeError('PROOTFACE_CORE_ROOT must point to the core checkout containing prootface/__init__.py: '+str(_source_root))
    # Run after site initialization so an old editable-install .pth cannot win.
    sys.path.insert(0,str(_source_root))
