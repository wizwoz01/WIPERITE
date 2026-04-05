import matplotlib
matplotlib.use('Agg')
import importlib.util
import sys
from pathlib import Path

FILE = Path(__file__).resolve()
ROOT = FILE.parent.parent
MOD_PATH = ROOT / 'tools' / 'arm2d.py'

spec = importlib.util.spec_from_file_location('arm2d', str(MOD_PATH))
arm2d = importlib.util.module_from_spec(spec)
sys.modules['arm2d'] = arm2d
spec.loader.exec_module(arm2d)

if __name__ == '__main__':
    Arm2D = getattr(arm2d, 'Arm2D')
    a = Arm2D(l1=1.0, l2=0.8, home1_deg=-90.0, home2_deg=180.0,
              stl1_path=str(ROOT / 'tools' / 'arm-1.STL'), stl2_path=str(ROOT / 'tools' / 'arm-2.STL'),
              scale1=0.002, scale2=0.002)
    print('Arm2D created; mesh1:', bool(a.mesh1), 'mesh2:', bool(a.mesh2))
    # call update once to exercise _update_3d_meshes
    a.update_plot()
    print('update_plot completed')
