# Interactive 2-DOF Arm Simulator

Run the simple interactive tool to experiment with a 2-DOF planar arm and record/replay strokes (useful for testing handwriting trajectories):

Requirements
- Python 3.8+
- Install: `pip install -r requirements.txt`

Run
```
python tools/arm2d.py --l1 1.0 --l2 0.8 --home1 -90 --home2 180
```

To visualize STL parts (if you have them), pass `--stl1` and/or `--stl2` with optional scaling:
```
python tools/arm2d.py --stl1 path/to/link1.stl --stl2 path/to/link2.stl --scale1 1.0 --scale2 1.0
```
```
python tools/arm2d.py --stl1 tools/arm-1.STL --stl2 tools/arm-2.STL --scale1 22 --scale2 22
```

Controls
- Click and drag left mouse button to move end-effector.
- `r`: toggle recording while dragging.
- `p`: play recorded strokes.
- `c`: clear recorded strokes.
- `s`: save recorded strokes to `recorded_path.json`.
- `l`: load `recorded_path.json`.

Notes
- The script performs analytic inverse kinematics for two links and clamps unreachable targets to the workspace boundary.
- You can adapt link lengths in `tools/arm2d.py` by editing `Arm2D(l1, l2)`.

STL visualization
- Requires `numpy-stl` (included in `requirements.txt`).

Servo mapping helper
- A simple utility `tools/servo_map.py` maps desired servo angles (deg) to PCA9685 12-bit counts given pulse width endpoints and PWM frequency.
- Example: map 45° to counts using default 1000-2000us @50Hz:
```
python tools/servo_map.py --angle 45
```
- Example for DS-700M (adjust pulse endpoints per datasheet):
```
python tools/servo_map.py --angle -90 --pulse-min 600 --pulse-max 2400 --angle-min -90 --angle-max 180
```

Direct PCA9685 control from Python
- `tools/pca9685_py.py` provides `PCA9685` class mirroring the C API (`SetChannelPulseUs`, `SetServoAngle`, `set_pwm`, etc.).
- Example (on Linux with I2C enabled):
```
python -c "from tools.pca9685_py import PCA9685; d=PCA9685(1,0x40); d.SetChannelPulseUs(0,1500); d.close()"
```



