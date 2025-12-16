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
    • Continuous simulated time ensures smooth playback
    • Playback speed affects future time progression only
    • Frame stepping is deterministic and pauses playback
    • Looping behavior is consistent for both playback and stepping
    """

    def __init__(self, parent=None):
        """Initialize the OpenGL viewer, rendering objects, and playback state."""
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

        # Ground reference grid (purely visual, no physical meaning)
        grid = gl.GLGridItem()
        grid.setSize(6, 6)
        grid.setSpacing(0.5, 0.5)
        self.view.addItem(grid)

        # ============================================================
        # Animation data
        # ============================================================
        self.frames = []             # List of frames (dict of segments)
        self.dt = 0.02               # Physical timestep (seconds)
        self.total_frames = 0
        self.current_frame = 0

        # ============================================================
        # Playback state
        # ============================================================
        self.speed = 1.0             # Playback speed multiplier
        self.loop_enabled = False    # Looping applies to playback AND stepping

        # Continuous simulated time (seconds)
        self.sim_time = 0.0
        self.last_real_time = None

        self.is_paused = True
        self.has_printed_time = False

        # ============================================================
        # OpenGL segment objects
        # ============================================================
        # Mapping: segment_name → GLLinePlotItem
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

        self.is_paused = True
        self.last_real_time = None
        self.has_printed_time = False

        if not clear_only:
            self.sim_time = 0.0
            self.current_frame = 0

        for item in self.segment_items.values():
            self.view.removeItem(item)

        self.segment_items.clear()

        # Redraw first frame if available
        if self.total_frames > 0:
            self.draw_segments(self.frames[self.current_frame])

    # ==================================================================
    # FRAME STEPPING (MANUAL NAVIGATION)
    # ==================================================================

    def step_forward(self, n_frames=1):
        """
        Advance the animation by a fixed number of frames.

        Playback is paused automatically.
        Looping behavior applies if enabled.
        """
        if self.total_frames == 0:
            return

        self.pause()

        if self.loop_enabled:
            self.current_frame = (self.current_frame + n_frames) % self.total_frames
        else:
            self.current_frame = min(
                self.current_frame + n_frames,
                self.total_frames - 1
            )

        self.sim_time = self.current_frame * self.dt
        self.draw_segments(self.frames[self.current_frame])

    # ------------------------------------------------------------------

    def step_backward(self, n_frames=1):
        """
        Rewind the animation by a fixed number of frames.

        Playback is paused automatically.
        Looping behavior applies if enabled.
        """
        if self.total_frames == 0:
            return

        self.pause()

        if self.loop_enabled:
            self.current_frame = (self.current_frame - n_frames) % self.total_frames
        else:
            self.current_frame = max(
                self.current_frame - n_frames,
                0
            )

        self.sim_time = self.current_frame * self.dt
        self.draw_segments(self.frames[self.current_frame])

    # ==================================================================
    # FRAME UPDATE LOGIC (CONTINUOUS PLAYBACK)
    # ==================================================================

    def update_frame(self):
        """
        Advance simulated time continuously and update the scene.

        • Real time is integrated into simulated time
        • Speed affects future progression only
        • Looping behavior applies if enabled
        """
        if self.total_frames == 0 or self.is_paused:
            return

        now = time.perf_counter()

        if self.last_real_time is None:
            self.last_real_time = now
            return

        dt_real = now - self.last_real_time
        self.last_real_time = now

        self.sim_time += dt_real * self.speed
        frame_index = int(self.sim_time / self.dt)

        if self.loop_enabled:
            frame_index %= self.total_frames
        else:
            if frame_index >= self.total_frames:
                self.timer.stop()
                self.is_paused = True
                return

        self.current_frame = frame_index
        self.draw_segments(self.frames[frame_index])

    # ==================================================================
    # VISUAL APPEARANCE
    # ==================================================================

    def get_segment_color(self, name):
        """
        Assign RGBA colors to segments based on semantic role.

        Color conventions
        -----------------
        • Oars / blades / handles → red
        • Boat / hull / axes       → green
        • Rower body segments      → white
        """
        lname = name.lower()

        # Oar system (high visibility)
        if any(k in lname for k in ("oar", "blade", "handle")):
            return (1.0, 0.0, 0.0, 1.0)  # Red

        # Boat reference system
        if any(k in lname for k in ("boat", "hull", "axis")):
            return (0.0, 0.7, 0.0, 1.0)  # Green

        # Rower body segments
        return (1.0, 1.0, 1.0, 1.0)      # White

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
                # Create OpenGL line on first encounter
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
                # Update existing line geometry and color
                self.segment_items[name].setData(
                    pos=pts,
                    color=color
                )
