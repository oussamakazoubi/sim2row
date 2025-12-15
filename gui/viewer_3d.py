import time
import numpy as np

from PyQt5.QtWidgets import QWidget, QVBoxLayout
from PyQt5.QtCore import QTimer

import pyqtgraph.opengl as gl


class Viewer3D(QWidget):
    """
    OpenGL-based 3D viewer for rendering and animating rowing simulations.

    Design principles
    -----------------
    • Visualization-only component (no physics, no solver logic)
    • Uses continuous simulated time to avoid frame discontinuities
    • Playback speed affects future time progression only
    • Safe for live speed changes during playback
    """

    def __init__(self, parent=None):
        """Initialize the OpenGL viewer and playback system."""
        super().__init__(parent)

        # ============================================================
        # Layout
        # ============================================================
        self.layout = QVBoxLayout(self)

        # ============================================================
        # OpenGL view
        # ============================================================
        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=5, elevation=20, azimuth=30)
        self.layout.addWidget(self.view)

        # Ground reference grid
        grid = gl.GLGridItem()
        grid.setSize(6, 6)
        grid.setSpacing(0.5, 0.5)
        self.view.addItem(grid)

        # ============================================================
        # Animation data
        # ============================================================
        self.frames = []
        self.dt = 0.02
        self.total_frames = 0
        self.current_frame = 0

        # ============================================================
        # Playback state
        # ============================================================
        self.speed = 1.0              # Playback speed multiplier
        self.loop_enabled = False

        # Continuous time tracking
        self.sim_time = 0.0           # Simulated time (seconds)
        self.last_real_time = None    # Last real timestamp (perf_counter)

        self.is_paused = False
        self.has_printed_time = False

        # ============================================================
        # OpenGL segment objects
        # ============================================================
        self.segment_items = {}

        # ============================================================
        # Timer driving playback
        # ============================================================
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_frame)

    # ==================================================================
    # PUBLIC API
    # ==================================================================

    def load_animation(self, frames, dt=0.02):
        """
        Load a new animation sequence into the viewer.

        Parameters
        ----------
        frames : list
            List of animation frames.

        dt : float
            Physical timestep between frames (seconds).
        """
        self.frames = frames
        self.dt = dt
        self.total_frames = len(frames)

        self.sim_time = 0.0
        self.current_frame = 0

        self.reset(clear_only=True)

    # ------------------------------------------------------------------

    def play(self):
        """
        Start or resume animation playback.

        Simulated time evolves as:
            sim_time += Δreal_time × speed
        """
        if self.total_frames == 0:
            return

        self.is_paused = False
        self.last_real_time = time.perf_counter()

        self.timer.start(5)  # ~200 Hz visual refresh

    # ------------------------------------------------------------------

    def pause(self):
        """Pause playback while preserving simulated time."""
        self.timer.stop()
        self.is_paused = True
        self.last_real_time = None

    # ------------------------------------------------------------------

    def reset(self, clear_only=False):
        """
        Reset playback and clear all rendered segments.

        Parameters
        ----------
        clear_only : bool
            If True, visuals are cleared but simulated time is preserved.
        """
        self.timer.stop()

        self.is_paused = False
        self.last_real_time = None
        self.has_printed_time = False

        if not clear_only:
            self.sim_time = 0.0
            self.current_frame = 0

        for item in self.segment_items.values():
            self.view.removeItem(item)

        self.segment_items.clear()

    # ==================================================================
    # FRAME UPDATE LOGIC
    # ==================================================================

    def update_frame(self):
        """
        Advance simulated time continuously and update the scene.

        • Simulated time integrates real time * speed
        • Speed changes affect future motion only
        • No frame discontinuities occur
        """
        if self.total_frames == 0 or self.is_paused:
            return

        now = time.perf_counter()

        if self.last_real_time is None:
            self.last_real_time = now
            return

        # Real-time delta
        dt_real = now - self.last_real_time
        self.last_real_time = now

        # Advance simulated time continuously
        self.sim_time += dt_real * self.speed

        frame_index = int(self.sim_time / self.dt)

        # Looping behavior
        if self.loop_enabled:
            frame_index %= self.total_frames
        else:
            if frame_index >= self.total_frames:
                self.timer.stop()

                physical_time = self.total_frames * self.dt
                if not self.has_printed_time:
                    print(
                        f"\nREAL animation ended\n"
                        f"PHYSICAL simulated time: {physical_time:.3f} s\n"
                    )
                    self.has_printed_time = True
                return

        self.current_frame = frame_index
        self.draw_segments(self.frames[frame_index])

    # ==================================================================
    # VISUAL APPEARANCE
    # ==================================================================

    def get_segment_color(self, name):
        """
        Return RGBA color for a segment based on its semantic role.
        """
        lname = name.lower()

        if "oar" in lname or "blade" in lname or "handle" in lname:
            return (1.0, 0.0, 0.0, 1.0)    # Oars: red
        if "boat" in lname or "hull" in lname or "axis" in lname:
            return (0.0, 0.7, 0.0, 1.0)    # Boat: green

        return (1.0, 1.0, 1.0, 1.0)        # Rower body: white

    # ------------------------------------------------------------------

    def draw_segments(self, segments_dict):
        """
        Draw or update all line segments for a single animation frame.

        Parameters
        ----------
        segments_dict : dict
            Mapping:
                segment_name → ((x1, y1, z1), (x2, y2, z2))
        """
        for name, (p1, p2) in segments_dict.items():
            pts = np.array([p1, p2], dtype=float)
            color = self.get_segment_color(name)

            if name not in self.segment_items:
                item = gl.GLLinePlotItem(
                    pos=pts,
                    width=3,
                    antialias=True,
                    mode="lines",
                    color=color
                )
                self.view.addItem(item)
                self.segment_items[name] = item
            else:
                self.segment_items[name].setData(pos=pts, color=color)
