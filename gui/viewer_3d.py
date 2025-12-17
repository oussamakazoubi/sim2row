import time
import numpy as np

from PyQt5.QtWidgets import QWidget, QVBoxLayout, QLabel
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont

import pyqtgraph.opengl as gl
import pyqtgraph as pg


class Viewer3D(QWidget):
    """
    OpenGL-based 3D viewer for rendering and animating rowing simulations.
    Includes synchronized 2D graph overlay in top-right corner.

    Design principles
    -----------------
    • Visualization-only component (no physics, no solver logic)
    • Continuous simulated time ensures smooth playback
    • Playback speed affects future time progression only
    • Frame stepping is deterministic and pauses playback
    • Looping behavior is consistent for both playback and stepping
    • Graph marker synchronized with animation frame
    • Dynamic graph sizing with user control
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
        # 2D Graph Overlay (top-right corner)
        # ============================================================
        self.graph_widget = pg.PlotWidget()
        self.graph_widget.setBackground('k')  # Black background
        self.graph_widget.showGrid(x=True, y=True, alpha=0.3)
        
        # Default graph dimensions
        self.graph_default_width = 300
        self.graph_default_height = 200
        self.graph_scale = 1.0  # Current scale factor
        
        # Position graph in top-right corner
        self.graph_widget.setParent(self.view)
        self._update_graph_geometry()
        
        # Graph data
        self.graph_curve = self.graph_widget.plot(pen=pg.mkPen('c', width=2))
        self.graph_marker = self.graph_widget.plot(
            pen=None,
            symbol='o',
            symbolSize=10,
            symbolBrush='r'
        )
        
        # Value display label (below the graph widget)
        self.value_display = QLabel(self.view)
        self.value_display.setStyleSheet("color: yellow; background-color: rgba(0, 0, 0, 100); padding: 2px;")
        self.value_display.setFont(QFont('Arial', 9))
        self.value_display.setAlignment(Qt.AlignCenter)
        self._update_value_display_position()
        
        self.csv_data = None
        self.x_column = 'time'
        self.y_column = 'X_CG'
        self.graph_visible = True
        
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
    # PRIVATE HELPER - GRAPH GEOMETRY
    # ==================================================================

    def _update_graph_geometry(self):
        """Update graph widget size and position based on current scale."""
        width = int(self.graph_default_width * self.graph_scale)
        height = int(self.graph_default_height * self.graph_scale)
        
        self.graph_widget.setGeometry(
            self.view.width() - width - 20,  # x position (20px margin)
            10,                               # y position
            width,
            height
        )
        
        # Update value display position when graph moves
        if hasattr(self, 'value_display'):
            self._update_value_display_position()

    def _update_value_display_position(self):
        """Position the value display label below the graph."""
        graph_geom = self.graph_widget.geometry()
        # Position below the graph
        self.value_display.setGeometry(
            graph_geom.x(),
            graph_geom.y() + graph_geom.height() + 2,
            graph_geom.width(),
            20
        )

    # ==================================================================
    # PUBLIC API
    # ==================================================================

    def load_animation(self, frames, dt=0.02, csv_data=None):
        """
        Load a new animation sequence into the viewer.

        Parameters
        ----------
        frames : list
            List of animation frames.
        dt : float
            Physical timestep between frames (seconds).
        csv_data : pandas.DataFrame, optional
            CSV data for graph plotting.
        """
        self.frames = frames
        self.dt = dt
        self.total_frames = len(frames)
        self.csv_data = csv_data

        self.sim_time = 0.0
        self.current_frame = 0

        self.reset(clear_only=True)
        self.update_graph_plot()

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
            self.update_graph_marker()

    # ==================================================================
    # GRAPH CONTROL
    # ==================================================================

    def set_graph_visible(self, visible):
        """Show or hide the graph overlay."""
        self.graph_visible = visible
        self.graph_widget.setVisible(visible)
        self.value_display.setVisible(visible)

    def set_graph_size_scale(self, scale):
        """
        Set the graph size scale factor.

        Parameters
        ----------
        scale : float
            Scale factor (e.g., 1.0 = 100%, 0.5 = 50%, 2.0 = 200%)
        """
        self.graph_scale = scale
        self._update_graph_geometry()

    def update_graph_axes(self, x_column, y_column):
        """
        Update which columns to plot on the graph.

        Parameters
        ----------
        x_column : str
            Column name for X-axis.
        y_column : str
            Column name for Y-axis.
        """
        self.x_column = x_column
        self.y_column = y_column
        self.update_graph_plot()
        self.update_graph_marker()

    def update_graph_plot(self):
        """Redraw the complete graph curve based on CSV data."""
        if self.csv_data is None or not self.graph_visible:
            return

        try:
            x_data = self.csv_data[self.x_column].values
            y_data = self.csv_data[self.y_column].values
            
            self.graph_curve.setData(x_data, y_data)
            
            # Update axis labels
            self.graph_widget.setLabel('bottom', self.x_column)
            self.graph_widget.setLabel('left', self.y_column)
            
        except Exception as e:
            print(f"Error updating graph plot: {e}")

    def update_graph_marker(self):
        """Update the position of the marker on the graph based on current frame."""
        if self.csv_data is None or not self.graph_visible:
            return

        if self.total_frames == 0:
            return

        try:
            # Map current frame to CSV row
            # Assuming CSV rows correspond to animation frames
            csv_frame_index = min(self.current_frame, len(self.csv_data) - 1)
            
            x_val = self.csv_data[self.x_column].iloc[csv_frame_index]
            y_val = self.csv_data[self.y_column].iloc[csv_frame_index]
            
            self.graph_marker.setData([x_val], [y_val])
            
            # Format values intelligently: remove unnecessary trailing zeros
            x_str = f"{x_val:g}"
            y_str = f"{y_val:g}"
            
            # Update value display
            self.value_display.setText(f"x = {x_str}   y = {y_str}")
            
        except Exception as e:
            print(f"Error updating graph marker: {e}")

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
        self.update_graph_marker()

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
        self.update_graph_marker()

    # ==================================================================
    # FRAME UPDATE LOGIC (CONTINUOUS PLAYBACK)
    # ==================================================================

    def update_frame(self):
        """
        Advance simulated time continuously and update the scene.

        • Real time is integrated into simulated time
        • Speed affects future progression only
        • Looping behavior applies if enabled
        • Graph marker synchronized with animation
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
        self.update_graph_marker()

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
        • Rower body segments      → yellow
        """
        lname = name.lower()

        # Oar system (high visibility)
        if any(k in lname for k in ("oar", "blade", "handle")):
            return (1.0, 0.0, 0.0, 1.0)  # Red

        # Boat reference system
        if any(k in lname for k in ("boat", "hull", "axis")):
            return (0.0, 0.7, 0.0, 1.0)  # Green

        # Rower body segments
        return (1.0, 1.0, 0.0, 1.0)      # Yellow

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

    # ==================================================================
    # WINDOW RESIZE HANDLER
    # ==================================================================

    def resizeEvent(self, event):
        """Reposition graph when window is resized."""
        super().resizeEvent(event)
        
        # Update graph position to stay in top-right corner
        if hasattr(self, 'graph_widget'):
            self._update_graph_geometry()