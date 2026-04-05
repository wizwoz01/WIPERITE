"""
Interactive 2-DOF arm simulator.

Features:
- Click to move end-effector target; drag to update position.
- Inverse kinematics (two-link) with unreachable clamping.
- Record strokes while dragging and replay them.
- Displays joint angles and reachability.

Usage: python tools/arm2d.py
Dependencies: numpy, matplotlib
"""
import math
import time
import argparse
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
try:
    from stl import mesh as stlmesh
except Exception:
    stlmesh = None


def fk(theta1, theta2, l1, l2):
    """Forward kinematics. Angles in radians."""
    x1 = l1 * math.cos(theta1)
    y1 = l1 * math.sin(theta1)
    x2 = x1 + l2 * math.cos(theta1 + theta2)
    y2 = y1 + l2 * math.sin(theta1 + theta2)
    return (0.0, 0.0), (x1, y1), (x2, y2)


def ik_solutions(x, y, l1, l2):
    """Return possible (theta1, theta2) solutions in radians.
    Returns list of (theta1, theta2) or empty if not solvable.
    """
    r = math.hypot(x, y)
    if r < 1e-8:
        # degenerate at origin
        return []
    # Law of cosines for theta2
    cos_q2 = (r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if cos_q2 < -1.0 or cos_q2 > 1.0:
        return []
    q2a = math.acos(cos_q2)
    q2b = -q2a

    # compute theta1 for each theta2
    solutions = []
    for q2 in (q2a, q2b):
        k1 = l1 + l2 * math.cos(q2)
        k2 = l2 * math.sin(q2)
        q1 = math.atan2(y, x) - math.atan2(k2, k1)
        solutions.append((q1, q2))
    return solutions


def clamp_to_reachable(x, y, l1, l2):
    """If (x,y) unreachable, clamp to nearest reachable point on workspace annulus."""
    r = math.hypot(x, y)
    rmax = l1 + l2
    rmin = abs(l1 - l2)
    if r > rmax:
        scale = rmax / r
        return x * scale, y * scale
    if r < rmin:
        if r == 0:
            return rmin, 0.0
        scale = rmin / r
        return x * scale, y * scale
    return x, y


class Arm2D:
    def __init__(self, l1=1.0, l2=0.8, home1_deg=-90.0, home2_deg=180.0,
                 stl1_path=None, stl2_path=None, stl3_path=None,
                 scale1=1.0, scale2=1.0, scale3=1.0, stl3_offset=(0.0, 0.0, 0.0)):
        self.l1 = l1
        self.l2 = l2
        # initial joint angles (radians) — set to provided home positions
        self.theta1 = math.radians(home1_deg)
        self.theta2 = math.radians(home2_deg)
        self.target = fk(self.theta1, self.theta2, l1, l2)[2]
        self.recording = False
        self.recorded = []
        self.use_elbow_up = True

        # Matplotlib figure setup
        # create 2D arm plot
        self.fig = plt.figure(figsize=(10, 5))
        self.ax = self.fig.add_subplot(1, 2, 1)
        # optional 3D subplot for STL visualization
        self.ax3d = None
        self.mesh1 = None
        self.mesh2 = None
        if stl1_path or stl2_path or stl3_path:
            self.ax3d = self.fig.add_subplot(1, 2, 2, projection='3d')

        self.fig.subplots_adjust(wspace=0.3)

        self.stl1_path = stl1_path
        self.stl2_path = stl2_path
        self.stl3_path = stl3_path
        self.scale1 = scale1
        self.scale2 = scale2
        self.scale3 = scale3
        self.stl3_offset = tuple(stl3_offset)

        # load meshes if available
        if stlmesh is not None and stl1_path:
            try:
                self.mesh1 = stlmesh.Mesh.from_file(stl1_path)
                print(f'Loaded STL1: {stl1_path}, triangles={len(self.mesh1.vectors)}')
                # auto-normalize: if model appears to be in millimeters (large extents),
                # convert to meters by 0.001. Also shift so min corner is at origin
                v = self.mesh1.vectors.reshape(-1, 3)
                mins = v.min(axis=0)
                maxs = v.max(axis=0)
                span = maxs - mins
                # if largest span > 50 assume mm and scale to meters
                auto_scale = 1.0
                if span.max() > 50.0:
                    auto_scale = 0.001
                    self.mesh1.vectors *= auto_scale
                    mins *= auto_scale
                    maxs *= auto_scale
                    span *= auto_scale
                # translate so min corner is at origin
                self.mesh1.vectors -= mins.reshape(1, 1, 3)
                print(f'  STL1 bounds after transform: x {0:.3f}..{span[0]:.3f}, y {0:.3f}..{span[1]:.3f}, z {0:.3f}..{span[2]:.3f}, scale={auto_scale}')
            except Exception as e:
                print('Failed to load STL1:', e)
                self.mesh1 = None
        if stlmesh is not None and stl2_path:
            try:
                self.mesh2 = stlmesh.Mesh.from_file(stl2_path)
                print(f'Loaded STL2: {stl2_path}, triangles={len(self.mesh2.vectors)}')
                v2 = self.mesh2.vectors.reshape(-1, 3)
                mins2 = v2.min(axis=0)
                maxs2 = v2.max(axis=0)
                span2 = maxs2 - mins2
                auto_scale2 = 1.0
                if span2.max() > 50.0:
                    auto_scale2 = 0.001
                    self.mesh2.vectors *= auto_scale2
                    mins2 *= auto_scale2
                    maxs2 *= auto_scale2
                    span2 *= auto_scale2
                # instead of anchoring mesh2 at its min corner, anchor it at its centroid
                centroid2 = v2.mean(axis=0)
                # apply any auto-scale to centroid
                if auto_scale2 != 1.0:
                    centroid2 *= auto_scale2
                self.mesh2.vectors -= centroid2.reshape(1, 1, 3)
                print(f'  STL2 bounds after transform: x {(-span2[0]/2):.3f}..{(span2[0]/2):.3f}, y {(-span2[1]/2):.3f}..{(span2[1]/2):.3f}, z {(-span2[2]/2):.3f}..{(span2[2]/2):.3f}, scale={auto_scale2}')
                print(f'  STL2 centroid used for anchor: {centroid2}')
                # store span/centroid for later diagnostics
                self.mesh2_span = span2
                self.mesh2_centroid = centroid2
            except Exception as e:
                print('Failed to load STL2:', e)
                self.mesh2 = None

        # load mesh3 if provided (pen grabber / linear actuator)
        if stlmesh is not None and self.stl3_path:
            try:
                self.mesh3 = stlmesh.Mesh.from_file(self.stl3_path)
                print(f'Loaded STL3: {self.stl3_path}, triangles={len(self.mesh3.vectors)}')
                v3 = self.mesh3.vectors.reshape(-1, 3)
                mins3 = v3.min(axis=0)
                maxs3 = v3.max(axis=0)
                span3 = maxs3 - mins3
                auto_scale3 = 1.0
                if span3.max() > 50.0:
                    auto_scale3 = 0.001
                    self.mesh3.vectors *= auto_scale3
                    mins3 *= auto_scale3
                    maxs3 *= auto_scale3
                    span3 *= auto_scale3
                centroid3 = v3.mean(axis=0)
                if auto_scale3 != 1.0:
                    centroid3 *= auto_scale3
                self.mesh3.vectors -= centroid3.reshape(1, 1, 3)
                self.mesh3_span = span3
                self.mesh3_centroid = centroid3
                print(f'  STL3 bounds after transform: x {(-span3[0]/2):.3f}..{(span3[0]/2):.3f}, y {(-span3[1]/2):.3f}..{(span3[1]/2):.3f}, z {(-span3[2]/2):.3f}..{(span3[2]/2):.3f}, scale={auto_scale3}')
            except Exception as e:
                print('Failed to load STL3:', e)
                self.mesh3 = None

        # if numpy-stl not available, warn user when trying to load
        if (stl1_path or stl2_path) and stlmesh is None:
            print('numpy-stl not installed: STL visualization disabled')

        # ensure a default 2D axis even when 3D present
        self.ax.set_aspect('equal')
        self.line, = self.ax.plot([], [], '-o', lw=4, markersize=8)
        self.target_marker, = self.ax.plot([], [], 'ro', ms=8)
        self.text = self.ax.text(0.02, 0.98, '', transform=self.ax.transAxes,
                     va='top')

        lim = (l1 + l2) * 1.1
        self.ax.set_xlim(-lim, lim)
        self.ax.set_ylim(-lim, lim)
        self.ax.set_title('Interactive 2-DOF Arm — click/drag to move end-effector')

        # connect events
        self.cid_press = self.fig.canvas.mpl_connect('button_press_event', self.on_press)
        self.cid_release = self.fig.canvas.mpl_connect('button_release_event', self.on_release)
        self.cid_move = self.fig.canvas.mpl_connect('motion_notify_event', self.on_motion)
        self.cid_key = self.fig.canvas.mpl_connect('key_press_event', self.on_key)

        self._dragging = False

        # draw static 3D meshes initial view
        if self.ax3d is not None:
            self._init_3d()

        # global STL scale multiplier (adjustable at runtime)
        self.global_stl_scale = 1.0
        self.mesh2_enabled = True

        self.update_plot()

    def set_target(self, x, y):
        x_clamped, y_clamped = clamp_to_reachable(x, y, self.l1, self.l2)
        self.target = (x_clamped, y_clamped)
        # solve IK and pick solution closest to current joint angles
        sols = ik_solutions(x_clamped, y_clamped, self.l1, self.l2)
        if not sols:
            # unreachable — keep previous angles
            return False
        # convert to numpy array and pick minimal angular distance
        cur = np.array([self.theta1, self.theta2])
        best = min(sols, key=lambda s: np.linalg.norm(cur - np.array(s)))
        self.theta1, self.theta2 = best
        return True

    def update_plot(self):
        p0, p1, p2 = fk(self.theta1, self.theta2, self.l1, self.l2)
        xs = [p0[0], p1[0], p2[0]]
        ys = [p0[1], p1[1], p2[1]]
        self.line.set_data(xs, ys)
        self.target_marker.set_data([self.target[0]], [self.target[1]])
        reach_status = 'Reachable'
        # check if target was clamped
        tx, ty = self.target
        sols = ik_solutions(tx, ty, self.l1, self.l2)
        if not sols:
            reach_status = 'Unreachable (clamped)'
        self.text.set_text(f"θ1={math.degrees(self.theta1):.1f}°\nθ2={math.degrees(self.theta2):.1f}°\n{reach_status}\nRecorded pts={len(self.recorded)}")
        self.fig.canvas.draw_idle()
        # update 3D mesh transforms if present
        if self.ax3d is not None:
            self._update_3d_meshes()

    # Event handlers
    def on_press(self, event):
        if event.inaxes != self.ax:
            return
        if event.button == 1:
            self._dragging = True
            self.on_motion(event)

    def on_release(self, event):
        if event.button == 1:
            self._dragging = False
            if self.recording:
                # store a separator between strokes
                self.recorded.append(None)

    def on_motion(self, event):
        if not self._dragging or event.inaxes != self.ax:
            return
        x, y = event.xdata, event.ydata
        if x is None or y is None:
            return
        reachable = self.set_target(x, y)
        if self.recording:
            # append actual target (clamped) so playback matches
            self.recorded.append(tuple(self.target))
        self.update_plot()

    def on_key(self, event):
        key = event.key
        if key == 'r':
            self.recording = not self.recording
            print('Recording:' if self.recording else 'Stopped recording')
        elif key == 'c':
            self.recorded = []
            print('Cleared recorded strokes')
        elif key == 'p':
            if not self.recorded:
                print('No recorded strokes to play')
                return
            print('Playing recorded strokes...')
            self.play_recorded()
        elif key == 's':
            if not self.recorded:
                print('No strokes to save')
                return
            import json
            with open('recorded_path.json', 'w') as f:
                json.dump(self.recorded, f)
            print('Saved recorded_path.json')
        elif key == 'l':
            # load recorded path if exists
            import json
            try:
                with open('recorded_path.json', 'r') as f:
                    self.recorded = json.load(f)
                print('Loaded recorded_path.json')
            except Exception as e:
                print('Failed to load recorded_path.json:', e)
        elif key == 'g':
            # toggle grid on 3D
            if self.ax3d is not None:
                self.ax3d.grid(not self.ax3d.xaxis._gridOnMajor)
                plt.draw()
        elif key == ']':
            # increase global STL scale
            self.global_stl_scale *= 1.25
            print(f'Global STL scale: {self.global_stl_scale:.4f}')
        elif key == '[':
            # decrease global STL scale
            self.global_stl_scale /= 1.25
            print(f'Global STL scale: {self.global_stl_scale:.4f}')
        elif key == 'v':
            # toggle mesh2 visibility
            self.mesh2_enabled = not self.mesh2_enabled
            if self._stl2_collection is not None:
                self._stl2_collection.set_visible(self.mesh2_enabled)
            print('mesh2 visible' if self.mesh2_enabled else 'mesh2 hidden')
        elif key == 'i':
            # print mesh2 diagnostics
            if self.mesh2 is None:
                print('mesh2 not loaded')
            else:
                ntri = len(self.mesh2.vectors)
                span = getattr(self, 'mesh2_span', None)
                cent = getattr(self, 'mesh2_centroid', None)
                eff_scale = self.scale2 * self.global_stl_scale
                print(f'mesh2 triangles={ntri}, span={span}, centroid={cent}, scale2={self.scale2}, global_scale={self.global_stl_scale}, effective={eff_scale}')
            # mesh3 info
            if getattr(self, 'mesh3', None) is None:
                print('mesh3 not loaded')
            else:
                ntri3 = len(self.mesh3.vectors)
                span3 = getattr(self, 'mesh3_span', None)
                cent3 = getattr(self, 'mesh3_centroid', None)
                eff3 = self.scale3 * self.global_stl_scale
                print(f'mesh3 triangles={ntri3}, span={span3}, centroid={cent3}, scale3={self.scale3}, global_scale={self.global_stl_scale}, effective={eff3}, pen_open={self.pen_open:.4f}m')
        elif key == 'b':
            # toggle drawing bounding box for mesh2 at transformed position
            if not hasattr(self, '_mesh2_bbox') or self._mesh2_bbox is None:
                if self.mesh2 is None:
                    print('mesh2 not loaded')
                else:
                    # compute transformed vertices for mesh2 (like update routine)
                    verts2_local = self.mesh2.vectors
                    c2 = math.cos(self.theta2)
                    s2 = math.sin(self.theta2)
                    R2 = np.array([[c2, -s2, 0], [s2, c2, 0], [0, 0, 1]])
                    verts_local = (verts2_local * (self.scale2 * self.global_stl_scale)).reshape(-1, 3).dot(R2.T)
                    verts_local = verts_local.reshape(-1, 3, 3)
                    c1 = math.cos(self.theta1)
                    s1 = math.sin(self.theta1)
                    R1 = np.array([[c1, -s1, 0], [s1, c1, 0], [0, 0, 1]])
                    verts = verts_local.reshape(-1, 3).dot(R1.T) + np.array([self.l1, 0, 0])
                    pts = verts.reshape(-1, 3)
                    mins = pts.min(axis=0)
                    maxs = pts.max(axis=0)
                    # build 8 corners
                    corners = np.array([[mins[0], mins[1], mins[2]],[maxs[0], mins[1], mins[2]],[maxs[0], maxs[1], mins[2]],[mins[0], maxs[1], mins[2]],[mins[0], mins[1], maxs[2]],[maxs[0], mins[1], maxs[2]],[maxs[0], maxs[1], maxs[2]],[mins[0], maxs[1], maxs[2]]])
                    # faces as lists of corner indices
                    faces = [[corners[i] for i in [0,1,2,3]],[corners[i] for i in [4,5,6,7]],[corners[i] for i in [0,1,5,4]],[corners[i] for i in [2,3,7,6]],[corners[i] for i in [1,2,6,5]],[corners[i] for i in [0,3,7,4]]]
                    coll = Poly3DCollection(faces, facecolor=(0.2,0.9,0.2), alpha=0.25)
                    self._mesh2_bbox = coll
                    self.ax3d.add_collection3d(coll)
                    print('mesh2 bbox drawn')
            else:
                try:
                    self._mesh2_bbox.remove()
                except Exception:
                    pass
                self._mesh2_bbox = None
                print('mesh2 bbox removed')
        elif key == 'w':
            # draw a temporary wireframe of mesh2 at an exaggerated scale to locate it
            if not hasattr(self, '_mesh2_wire') or self._mesh2_wire is None:
                if self.mesh2 is None:
                    print('mesh2 not loaded')
                else:
                    scale = max(1.0, 100.0 * (self.scale2 * self.global_stl_scale))
                    vlocal = (self.mesh2.vectors * scale).reshape(-1, 3, 3)
                    wf = Poly3DCollection([v for v in vlocal], facecolor='none', edgecolor='k', linewidths=0.2)
                    self._mesh2_wire = wf
                    self.ax3d.add_collection3d(wf)
                    print('mesh2 wireframe drawn (exaggerated)')
            else:
                try:
                    self._mesh2_wire.remove()
                except Exception:
                    pass
                self._mesh2_wire = None
                print('mesh2 wireframe removed')
        elif key == '.':
            # open pen farther (increase linear offset)
            self.pen_open = min(self.pen_range_m, self.pen_open + 0.001)
            print(f'pen_open={self.pen_open*1000:.1f} mm')
            self.update_plot()
        elif key == ',':
            # close pen (decrease linear offset)
            self.pen_open = max(0.0, self.pen_open - 0.001)
            print(f'pen_open={self.pen_open*1000:.1f} mm')
            self.update_plot()

    def play_recorded(self, delay=0.01):
        # iterate through recorded list, None means lift (pause)
        for pt in self.recorded:
            if pt is None:
                time.sleep(0.05)
                continue
            x, y = pt
            self.set_target(x, y)
            self.update_plot()
            plt.pause(delay)

    # 3D helper methods
    def _init_3d(self):
        # draw initial empty 3D scene
        self.ax3d.cla()
        self.ax3d.set_title('STL preview')
        self.ax3d.set_xlabel('X')
        self.ax3d.set_ylabel('Y')
        self.ax3d.set_zlabel('Z')
        # add mesh collections if loaded
        if self.mesh1 is not None:
            verts = self.mesh1.vectors * (self.scale1 * getattr(self, 'global_stl_scale', 1.0))
            if verts is None or getattr(verts, 'size', 0) == 0:
                self._stl1_collection = None
            else:
                try:
                    coll = Poly3DCollection(verts, facecolor=(0.7, 0.7, 0.9), alpha=0.9)
                    self.ax3d.add_collection3d(coll)
                    self._stl1_collection = coll
                except Exception:
                    self._stl1_collection = None
        else:
            self._stl1_collection = None
        if self.mesh2 is not None:
            verts2 = self.mesh2.vectors * (self.scale2 * getattr(self, 'global_stl_scale', 1.0))
            if verts2 is None or getattr(verts2, 'size', 0) == 0:
                self._stl2_collection = None
            else:
                try:
                    coll2 = Poly3DCollection(verts2, facecolor=(0.9, 0.7, 0.7), alpha=0.9)
                    self.ax3d.add_collection3d(coll2)
                    self._stl2_collection = coll2
                except Exception:
                    self._stl2_collection = None
        else:
            self._stl2_collection = None
        # mesh3 collection (pen grabber)
        if getattr(self, 'mesh3', None) is not None:
            verts3 = self.mesh3.vectors * (self.scale3 * getattr(self, 'global_stl_scale', 1.0))
            if verts3 is None or getattr(verts3, 'size', 0) == 0:
                self._stl3_collection = None
            else:
                try:
                    coll3 = Poly3DCollection(verts3, facecolor=(0.8, 0.8, 0.6), alpha=0.9)
                    self.ax3d.add_collection3d(coll3)
                    self._stl3_collection = coll3
                except Exception:
                    self._stl3_collection = None
        else:
            self._stl3_collection = None
        # small markers indicating mesh attachment points (helpful when meshes are tiny)
        self._mesh1_marker = None
        self._mesh2_marker = None
        if self.mesh1 is not None:
            self._mesh1_marker = self.ax3d.scatter([0.0], [0.0], [0.0], c='b', s=20)
        if self.mesh2 is not None:
            # mesh2 is attached at link end (approx l1,0,0) initially
            self._mesh2_marker = self.ax3d.scatter([self.l1], [0.0], [0.0], c='r', s=20)
        if getattr(self, 'mesh3', None) is not None:
            p2 = fk(self.theta1, self.theta2, self.l1, self.l2)[2]
            self._mesh3_marker = self.ax3d.scatter([p2[0]], [p2[1]], [0.0], c='m', s=20)
        # autoscale
        self._autoscale_3d()
        # debug scatter toggle
        self._show_debug_points = True
        self._debug_points = None
        # pen (linear) state in meters; controls translation along mesh3 local Z axis
        self.pen_open = 0.0
        self.pen_range_m = 0.01  # default 10 mm travel

    def _autoscale_3d(self):
        # compute bounds from meshes or default range
        mins = np.array([np.inf, np.inf, np.inf])
        maxs = np.array([-np.inf, -np.inf, -np.inf])
        any_mesh = False
        for m, scale in ((self.mesh1, self.scale1), (self.mesh2, self.scale2), (getattr(self, 'mesh3', None), getattr(self, 'scale3', 1.0))):
            if m is not None:
                any_mesh = True
                v = (m.vectors * scale).reshape(-1, 3)
                mins = np.minimum(mins, v.min(axis=0))
                maxs = np.maximum(maxs, v.max(axis=0))
        if not any_mesh:
            r = (self.l1 + self.l2) * 1.2
            self.ax3d.set_xlim(-r, r)
            self.ax3d.set_ylim(-r, r)
            self.ax3d.set_zlim(-r, r)
            return
        # set limits with a small margin
        span = maxs - mins
        # if any dimension has zero span, give it a small default
        span[span == 0] = max(span.max() * 0.1, 1e-3)
        pad = span * 0.1
        self.ax3d.set_xlim(mins[0] - pad[0], maxs[0] + pad[0])
        self.ax3d.set_ylim(mins[1] - pad[1], maxs[1] + pad[1])
        self.ax3d.set_zlim(mins[2] - pad[2], maxs[2] + pad[2])
        # attempt to set equal aspect ratio for 3D axes (Matplotlib >=3.3)
        try:
            self.ax3d.set_box_aspect((maxs[0]-mins[0]+1e-6, maxs[1]-mins[1]+1e-6, maxs[2]-mins[2]+1e-6))
        except Exception:
            pass

    def _update_3d_meshes(self):
        # Apply simple planar Z=0 transforms: rotate around Z and translate
        # Assumes STL is modeled with joint at origin and link along +X.
        def transform_vectors(vectors, theta, translate, scale):
            c = math.cos(theta)
            s = math.sin(theta)
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            verts = (vectors * scale).reshape(-1, 3)
            verts = verts.dot(R.T) + np.array(translate)
            return verts.reshape(-1, 3, 3)

        # update existing collections in-place to avoid recreating heavy artists each frame
        # remove debug scatter if present
        if self._debug_points is not None:
            try:
                self._debug_points.remove()
            except Exception:
                pass
            self._debug_points = None

        # mesh1 at base rotated by theta1
        if self.mesh1 is not None and self._stl1_collection is not None:
            verts = transform_vectors(self.mesh1.vectors, self.theta1, (0, 0, 0), self.scale1 * self.global_stl_scale)
            if verts is None or getattr(verts, 'size', 0) == 0:
                try:
                    self._stl1_collection.set_visible(False)
                except Exception:
                    pass
            else:
                try:
                    # set_verts accepts a list of polygons; verts has shape (N,3,3)
                    self._stl1_collection.set_verts([v for v in verts])
                except Exception:
                    # fallback: recreate if set_verts not supported
                    try:
                        self._stl1_collection.remove()
                    except Exception:
                        pass
                    coll = Poly3DCollection(verts, facecolor=(0.7, 0.7, 0.9), alpha=0.6)
                    self.ax3d.add_collection3d(coll)
                    self._stl1_collection = coll
            # debug points (subsample to reduce draw cost)
            if self._show_debug_points:
                pts = verts.reshape(-1, 3)
                step = max(1, len(pts) // 2000)
                self._debug_points = self.ax3d.scatter(pts[::step, 0], pts[::step, 1], pts[::step, 2], s=1, c='k')
            # update mesh1 marker position (base origin)
            if self._mesh1_marker is not None:
                try:
                    self._mesh1_marker.remove()
                except Exception:
                    pass
                self._mesh1_marker = self.ax3d.scatter([0.0], [0.0], [0.0], c='b', s=20)

        # mesh2 attaches at the end-effector (p2) so it sits on the distal end of the purple link
        if self.mesh2 is not None and self._stl2_collection is not None and self.mesh2_enabled:
            # compute end-effector position
            p0, p1, p2 = fk(self.theta1, self.theta2, self.l1, self.l2)
            phi = self.theta1 + self.theta2
            c_tot = math.cos(phi)
            s_tot = math.sin(phi)
            R_tot = np.array([[c_tot, -s_tot, 0], [s_tot, c_tot, 0], [0, 0, 1]])
            verts2 = (self.mesh2.vectors * (self.scale2 * self.global_stl_scale)).reshape(-1, 3).dot(R_tot.T)
            # compute small Z offset so mesh2 appears on top of the purple link
            z_offset = 0.0
            try:
                z_offset = getattr(self, 'mesh2_span', np.array([0.0, 0.0, 0.0]))[2] / 2.0
            except Exception:
                z_offset = 0.0
            # translate mesh2 so its local origin (centroid) is at p2, lifted by z_offset
            verts2 = verts2 + np.array([p2[0], p2[1], z_offset])
            verts2 = verts2.reshape(-1, 3, 3)
            if verts2 is None or getattr(verts2, 'size', 0) == 0:
                try:
                    self._stl2_collection.set_visible(False)
                except Exception:
                    pass
            else:
                try:
                    self._stl2_collection.set_verts([v for v in verts2])
                except Exception:
                    try:
                        self._stl2_collection.remove()
                    except Exception:
                        pass
                    coll2 = Poly3DCollection(verts2, facecolor=(0.9, 0.7, 0.7), alpha=0.6)
                    self.ax3d.add_collection3d(coll2)
                    self._stl2_collection = coll2
            if self._show_debug_points and self._debug_points is None:
                pts2 = verts2.reshape(-1, 3)
                step2 = max(1, len(pts2) // 2000)
                self._debug_points = self.ax3d.scatter(pts2[::step2, 0], pts2[::step2, 1], pts2[::step2, 2], s=1, c='r')
            # update mesh2 marker to end-effector position
            end_x, end_y = p2[0], p2[1]
            end_z = z_offset
            if self._mesh2_marker is not None:
                try:
                    self._mesh2_marker.remove()
                except Exception:
                    pass
            self._mesh2_marker = self.ax3d.scatter([end_x], [end_y], [end_z], c='r', s=20)

        # mesh3 is attached at end-effector (p2) and rotated by theta1+theta2; apply linear pen_open along local Z
        if getattr(self, 'mesh3', None) is not None and getattr(self, '_stl3_collection', None) is not None:
            p0, p1, p2 = fk(self.theta1, self.theta2, self.l1, self.l2)
            phi = self.theta1 + self.theta2
            c3 = math.cos(phi)
            s3 = math.sin(phi)
            R3 = np.array([[c3, -s3, 0], [s3, c3, 0], [0, 0, 1]])
            verts3 = (self.mesh3.vectors * (self.scale3 * self.global_stl_scale)).reshape(-1, 3).dot(R3.T)
            # apply pen linear translation along local Z (translate after rotation)
            verts3 = verts3 + np.array([p2[0] + self.stl3_offset[0], p2[1] + self.stl3_offset[1], self.stl3_offset[2] + self.pen_open])
            verts3 = verts3.reshape(-1, 3, 3)
            try:
                self._stl3_collection.set_verts([v for v in verts3])
            except Exception:
                try:
                    self._stl3_collection.remove()
                except Exception:
                    pass
                coll3 = Poly3DCollection(verts3, facecolor=(0.8, 0.8, 0.6), alpha=0.8)
                self.ax3d.add_collection3d(coll3)
                self._stl3_collection = coll3
            # update mesh3 marker
            if getattr(self, '_mesh3_marker', None) is not None:
                try:
                    self._mesh3_marker.remove()
                except Exception:
                    pass
            self._mesh3_marker = self.ax3d.scatter([p2[0]], [p2[1]], [self.pen_open + (self.stl3_offset[2] if hasattr(self, 'stl3_offset') else 0.0)], c='m', s=20)

        self._autoscale_3d()


def main():
    parser = argparse.ArgumentParser(description='Interactive 2-DOF arm simulator')
    parser.add_argument('--l1', type=float, default=1.0, help='link1 length')
    parser.add_argument('--l2', type=float, default=0.8, help='link2 length')
    parser.add_argument('--home1', type=float, default=-90.0, help='home angle joint1 (deg)')
    parser.add_argument('--home2', type=float, default=180.0, help='home angle joint2 (deg)')
    parser.add_argument('--stl1', type=str, default=None, help='path to STL for link1')
    parser.add_argument('--stl2', type=str, default=None, help='path to STL for link2')
    parser.add_argument('--stl3', type=str, default=None, help='path to STL for pen grabber (linear)')
    parser.add_argument('--scale1', type=float, default=0.002, help='scale factor for stl1 (applied after unit auto-scale)')
    parser.add_argument('--scale2', type=float, default=0.002, help='scale factor for stl2 (applied after unit auto-scale)')
    parser.add_argument('--scale3', type=float, default=0.002, help='scale factor for stl3 (pen grabber)')
    parser.add_argument('--stl3-offset', type=float, nargs=3, default=(0.0, 0.0, 0.0), help='offset for stl3 attachment [x y z] in meters')
    parser.add_argument('--pen-range-mm', type=float, default=10.0, help='pen linear travel range in mm')
    args = parser.parse_args()

    arm = Arm2D(l1=args.l1, l2=args.l2, home1_deg=args.home1, home2_deg=args.home2,
                stl1_path=args.stl1, stl2_path=args.stl2, stl3_path=args.stl3,
                scale1=args.scale1, scale2=args.scale2, scale3=args.scale3, stl3_offset=tuple(args.stl3_offset))
    # set pen range
    arm.pen_range_m = max(0.0, args.pen_range_mm) / 1000.0
    print('Controls: click+drag to move end-effector')
    print("Press 'r' to toggle record, 'p' to play, 'c' to clear, 's' to save, 'l' to load, 'g' toggle 3D grid")
    plt.show()


if __name__ == '__main__':
    main()
