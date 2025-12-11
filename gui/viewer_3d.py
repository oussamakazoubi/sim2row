from PyQt5.QtWidgets import QWidget, QVBoxLayout
from PyQt5.QtCore import QTimer
import pyqtgraph.opengl as gl
import numpy as np
import time


class Viewer3D(QWidget):
    """
    OpenGL-based 3D viewer for rendering and animating the rowing simulation.

    Notes
    -----
    • The viewer does *not* compute physics.
    • It receives precomputed segment frames from S2RSimulation.
    • Animation playback is real-time and driven by a QTimer.
    • Visual appearance (colors, line thickness) is defined here.

    Attributes
    ----------
    frames : list
        Frames of animation; each frame is a dict mapping segment names
        to (pointA, pointB) coordinate pairs.
    dt : float
        Physical timestep between frames (seconds).
    loop_enabled : bool
        Whether the animation loops automatically.
    """

    def __init__(self, parent=None):
        """Initialize the OpenGL viewer, scene layout, and playback system."""
        super().__init__(parent)

        # Layout wrapper
        self.layout = QVBoxLayout(self)
        self.loop_enabled = False

        # -------------------------------------------------------
        # OpenGL view widget
        # -------------------------------------------------------
        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=5, elevation=20, azimuth=30)
        self.layout.addWidget(self.view)

        # Ground grid
        grid = gl.GLGridItem()
        grid.setSize(6, 6)
        grid.setSpacing(0.5, 0.5)
        self.view.addItem(grid)

        # -------------------------------------------------------
        # Animation storage
        # -------------------------------------------------------
        self.frames = []          # list of dicts: {segment_name: (p1, p2)}
        self.dt = 0.02            # physical timestep (simulation output)
        self.total_frames = 0
        self.current_frame = 0

        # Playback state
        self.t0_real = None       # real starting time (perf_counter)
        self.has_printed_time = False
        self.is_paused = False
        self.pause_time_accum = 0.0

        # Segment graphical objects
        self.segment_items = {}

        # Timer controlling animation playback
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_frame)

    # =====================================================================
    # PUBLIC API
    # =====================================================================

    def load_animation(self, frames, dt=0.02):
        """
        Load precomputed animation frames into the viewer.

        Parameters
        ----------
        frames : list
            List of frames, each a dict {name: (p1, p2)}.
        dt : float
            Physical timestep between frames.
        """
        self.frames = frames
        self.dt = dt
        self.total_frames = len(frames)
        self.current_frame = 0

        # Reset scene but keep camera settings
        self.reset(clear_only=True)

    # ---------------------------------------------------------------------

    def play(self):
        """
        Begin or resume animation playback.

        The viewer uses `time.perf_counter()` to map real time to frame index:
            frame = floor( (t_now - t_start) / dt )
        """
        if self.total_frames == 0:
            return

        if self.is_paused:
            # Resume from paused state
            self.t0_real = time.perf_counter() - self.pause_time_accum
            self.is_paused = False
        else:
            # Start new playback from beginning
            self.t0_real = time.perf_counter()
            self.pause_time_accum = 0.0
            self.has_printed_time = False
            self.current_frame = 0

        self.timer.start(5)  # refresh every 5 ms

    # ---------------------------------------------------------------------

    def pause(self):
        """Pause the animation while preserving playback state."""
        self.timer.stop()
        if self.t0_real is not None:
            self.pause_time_accum = time.perf_counter() - self.t0_real
        self.is_paused = True

    # ---------------------------------------------------------------------

    def reset(self, clear_only=False):
        """
        Reset the viewer and clear all segments.

        Parameters
        ----------
        clear_only : bool
            If True, segment visuals are cleared but the current frame index
            remains unchanged (useful when loading a new animation).
        """
        self.timer.stop()

        self.is_paused = False
        self.pause_time_accum = 0.0
        self.t0_real = None
        self.has_printed_time = False

        if not clear_only:
            self.current_frame = 0

        for item in self.segment_items.values():
            self.view.removeItem(item)
        self.segment_items.clear()

    # =====================================================================
    # FRAME UPDATE LOGIC
    # =====================================================================

    def update_frame(self):
        """
        Compute current animation frame based on real time and update the scene.

        • Computes frame index from physical dt.
        • Handles looping or stopping.
        • Draws the corresponding geometry.
        """
        if self.total_frames == 0 or self.t0_real is None:
            return

        # Real elapsed time
        t_real = time.perf_counter() - self.t0_real
        frame_index = int(t_real / self.dt)

        # Looping behavior
        if self.loop_enabled:
            frame_index = frame_index % self.total_frames
        else:
            if frame_index >= self.total_frames:
                # End of playback
                self.timer.stop()
                physical_time = self.total_frames * self.dt

                if not self.has_printed_time:
                    print(f"\nREAL animation time: {t_real:.3f} seconds")
                    print(f"PHYSICAL simulated time: {physical_time:.3f} seconds\n")
                    self.has_printed_time = True

                return

        self.current_frame = frame_index
        self.draw_segments(self.frames[frame_index])

    # =====================================================================
    # VISUAL APPEARANCE LOGIC
    # =====================================================================

    def get_segment_color(self, name):
        """
        Return RGBA color for a segment based on its name.

        Parameters
        ----------
        name : str
            Segment identifier.

        Returns
        -------
        tuple
            (R, G, B, A) float values in range [0, 1].
        """
        name = name.lower()

        if "oar" in name or "blade" in name or "handle" in name:
            return (1, 0, 0, 1)      # red for oar system
        if "boat" in name or "hull" in name or "axis" in name:
            return (0, 0.7, 0, 1)    # green for boat frame
        return (1, 1, 1, 1)          # white for rower body

    # ---------------------------------------------------------------------

    def draw_segments(self, segments_dict):
        """
        Draw or update all line segments for one frame.

        Parameters
        ----------
        segments_dict : dict
            Mapping: segment name → ((x1, y1, z1), (x2, y2, z2))
        """
        for name, seg in segments_dict.items():
            p1, p2 = seg
            pts = np.array([p1, p2], dtype=float)
            color = self.get_segment_color(name)

            # Create item if it doesn't exist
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
                # Update existing line
                self.segment_items[name].setData(pos=pts, color=color)
