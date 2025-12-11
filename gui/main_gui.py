import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QDoubleSpinBox, QPushButton,
    QGroupBox, QCheckBox, QProgressDialog,
    QMessageBox
)
from PyQt5.QtCore import Qt, QTimer

from viewer_3d import Viewer3D
    # The 3D OpenGL viewer used for displaying the animation
from s2r_run import S2RSimulation
    # Simulation backend providing physics, frames, and CSV export


class MainWindow(QMainWindow):
    """
    Main GUI window for the S2R rowing simulation tool.
    
    Responsibilities:
    -----------------
    • Display controls for adjusting biomechanical rowing parameters.
    • Run the physical simulation via `S2RSimulation`.
    • Display animation frames inside the OpenGL 3D viewer.
    • Export simulation data (segments + sweep angle evolution) to CSV.

    The GUI NEVER interacts directly with BOR_system.  
    All communication goes through S2RSimulation.
    """

    def __init__(self):
        """Initialize the main window, UI layout, widgets, and signal bindings."""
        super().__init__()
        self.setWindowTitle("S2R – Rower Simulator")
        self.resize(1150, 720)

        # ------------------------------
        # Simulation Backend Initialization
        # ------------------------------
        self.sim = S2RSimulation("sim.yaml")      # backend handles physics and setup
        initial = self.sim.get_initial_parameters()  # GUI defaults extracted from BOR

        # ------------------------------
        # Main Layout (Horizontal)
        # ------------------------------
        main_widget = QWidget()
        main_layout = QHBoxLayout(main_widget)

        # ============================================================
        # LEFT PANEL — CONTROLS
        # ============================================================
        left_layout = QVBoxLayout()
        grid = QGridLayout()

        # ------------------------------------------------------------
        # GLOBAL PARAMETERS
        # ------------------------------------------------------------
        global_box = QGroupBox("Global")
        global_layout = QVBoxLayout()

        self.cadence = self.add_spinbox("Cadence (spm)", initial["cadence"], global_layout)

        # Labels showing computed simulation properties
        self.anim_duration_label = QLabel("Animation duration (s): 0.00")
        self.anim_frequency_label = QLabel("Animation frequency (Hz): 0.00")

        self.anim_duration_label.setStyleSheet("color: gray; font-style: italic;")
        self.anim_frequency_label.setStyleSheet("color: gray; font-style: italic;")

        global_layout.addWidget(self.anim_duration_label)
        global_layout.addWidget(self.anim_frequency_label)
        global_box.setLayout(global_layout)
        grid.addWidget(global_box, 1, 1)

        # ------------------------------------------------------------
        # LEGS PARAMETERS
        # ------------------------------------------------------------
        legs_box = QGroupBox("Style – Legs")
        legs_layout = QVBoxLayout()
        self.a_sig_legs = self.add_spinbox("a_sig_legs", initial["a_sig_legs"], legs_layout)
        self.k_drive_legs = self.add_spinbox("k_drive_legs", initial["k_drive_legs"], legs_layout)
        self.k_recovery_legs = self.add_spinbox("k_recovery_legs", initial["k_recovery_legs"], legs_layout)
        self.leg_catch_Zangle = self.add_spinbox("leg_catch_Zangle (deg)", initial["leg_catch_Zangle"], legs_layout)
        legs_box.setLayout(legs_layout)
        grid.addWidget(legs_box, 0, 0)

        # ------------------------------------------------------------
        # TRUNK PARAMETERS
        # ------------------------------------------------------------
        trunk_box = QGroupBox("Style – Trunk")
        trunk_layout = QVBoxLayout()
        self.a_sig_trunk = self.add_spinbox("a_sig_trunk", initial["a_sig_trunk"], trunk_layout)
        self.k_drive_trunk = self.add_spinbox("k_drive_trunk", initial["k_drive_trunk"], trunk_layout)
        self.k_recovery_trunk = self.add_spinbox("k_recovery_trunk", initial["k_recovery_trunk"], trunk_layout)
        self.trunk_catch_Zangle = self.add_spinbox("trunk_catch_Zangle (deg)", initial["trunk_catch_Zangle"], trunk_layout)
        trunk_box.setLayout(trunk_layout)
        grid.addWidget(trunk_box, 0, 1)

        # ------------------------------------------------------------
        # ARMS PARAMETERS
        # ------------------------------------------------------------
        arms_box = QGroupBox("Style – Arms")
        arms_layout = QVBoxLayout()
        self.a_sig_arms = self.add_spinbox("a_sig_arms", initial["a_sig_arms"], arms_layout)
        self.k_drive_arms = self.add_spinbox("k_drive_arms", initial["k_drive_arms"], arms_layout)
        self.k_recovery_arms = self.add_spinbox("k_recovery_arms", initial["k_recovery_arms"], arms_layout)
        self.shoulder_elbow_Zangle = self.add_spinbox("shoulder_elbow_Zangle (deg)", initial["shoulder_elbow_Zangle"], arms_layout)
        arms_box.setLayout(arms_layout)
        grid.addWidget(arms_box, 1, 0)

        left_layout.addLayout(grid)

        # ------------------------------------------------------------
        # ACTION BUTTONS
        # ------------------------------------------------------------
        self.btn_apply = QPushButton("Apply Changes")
        self.btn_apply.setFixedHeight(40)
        left_layout.addWidget(self.btn_apply)

        self.btn_export_csv = QPushButton("Generate CSV Data")
        self.btn_export_csv.setFixedHeight(40)
        left_layout.addWidget(self.btn_export_csv)

        # ------------------------------------------------------------
        # PLAYBACK CONTROLS
        # ------------------------------------------------------------
        play_box = QGroupBox("Playback")
        play_layout = QVBoxLayout()
        buttons_layout = QHBoxLayout()

        self.btn_play = QPushButton("▶ Play")
        self.btn_pause = QPushButton("⏸ Pause")
        self.btn_reset = QPushButton("⏹ Reset")

        # Loop checkbox (DEFAULT checked)
        self.checkbox_loop = QCheckBox("Loop animation")
        self.checkbox_loop.setChecked(True)

        buttons_layout.addWidget(self.btn_play)
        buttons_layout.addWidget(self.btn_pause)
        buttons_layout.addWidget(self.btn_reset)

        play_layout.addLayout(buttons_layout)
        play_layout.addWidget(self.checkbox_loop)
        play_box.setLayout(play_layout)

        left_layout.addWidget(play_box)
        left_layout.addStretch()

        # ============================================================
        # RIGHT PANEL — 3D VIEWER
        # ============================================================
        right_layout = QVBoxLayout()
        self.viewer = Viewer3D(self)
        self.viewer.loop_enabled = True  # sync defaults
        right_layout.addWidget(self.viewer)

        # ============================================================
        # ADD TO MAIN LAYOUT
        # ============================================================
        main_layout.addLayout(left_layout, 1)   # Narrower panel
        main_layout.addLayout(right_layout, 4)  # Wider 3D view

        self.setCentralWidget(main_widget)

        # ============================================================
        # SIGNAL CONNECTIONS
        # ============================================================
        self.btn_apply.clicked.connect(self.confirm_parameters)
        self.btn_export_csv.clicked.connect(self.export_csv)

        self.btn_play.clicked.connect(self.viewer.play)
        self.btn_pause.clicked.connect(self.viewer.pause)
        self.btn_reset.clicked.connect(self.viewer.reset)

        # Loop checkbox updates viewer instantly
        self.checkbox_loop.stateChanged.connect(
            lambda state: setattr(self.viewer, "loop_enabled", bool(state))
        )

    # ======================================================================
    # UTILITY METHODS
    # ======================================================================

    def add_spinbox(self, label_text, default, layout):
        """
        Create a labeled spinbox and add it to the provided layout.
        
        Parameters
        ----------
        label_text : str
            The displayed label.
        default : float
            Default value of the spinbox.
        layout : QLayout
            Parent layout receiving the widget pair.
        """
        label = QLabel(label_text)
        spin = QDoubleSpinBox()
        spin.setRange(-2000, 2000)
        spin.setDecimals(4)
        spin.setValue(default)
        layout.addWidget(label)
        layout.addWidget(spin)
        return spin

    def set_controls_enabled(self, enabled: bool):
        """
        Enable or disable all GUI interactive widgets.
        Used during loading & simulation run.
        """
        widgets = [
            self.cadence,
            self.a_sig_legs, self.k_drive_legs, self.k_recovery_legs, self.leg_catch_Zangle,
            self.a_sig_trunk, self.k_drive_trunk, self.k_recovery_trunk, self.trunk_catch_Zangle,
            self.a_sig_arms, self.k_drive_arms, self.k_recovery_arms, self.shoulder_elbow_Zangle,
            self.btn_apply, self.btn_play, self.btn_pause, self.btn_reset,
            self.checkbox_loop, self.btn_export_csv
        ]
        for w in widgets:
            w.setEnabled(enabled)

    def show_loading(self, text="Generating simulation..."):
        """
        Display a modal loading window while the solver is running.
        """
        self.loading = QProgressDialog(text, None, 0, 0, self)
        self.loading.setWindowModality(Qt.ApplicationModal)
        self.loading.setCancelButton(None)
        self.loading.show()

    def collect_params(self):
        """
        Gather all parameter values from the GUI.
        
        Returns
        -------
        dict
            Parameters formatted exactly as expected by S2RSimulation.
        """
        return {
            "cadence": self.cadence.value(),
            "a_sig_legs": self.a_sig_legs.value(),
            "k_drive_legs": self.k_drive_legs.value(),
            "k_recovery_legs": self.k_recovery_legs.value(),
            "leg_catch_Zangle": self.leg_catch_Zangle.value(),

            "a_sig_trunk": self.a_sig_trunk.value(),
            "k_drive_trunk": self.k_drive_trunk.value(),
            "k_recovery_trunk": self.k_recovery_trunk.value(),
            "trunk_catch_Zangle": self.trunk_catch_Zangle.value(),

            "a_sig_arms": self.a_sig_arms.value(),
            "k_drive_arms": self.k_drive_arms.value(),
            "k_recovery_arms": self.k_recovery_arms.value(),
            "shoulder_elbow_Zangle": self.shoulder_elbow_Zangle.value(),
        }

    # ======================================================================
    # SIMULATION EXECUTION
    # ======================================================================

    def confirm_parameters(self):
        """
        Run the physics simulation using GUI parameters and send the result
        (frames + timestep) to the viewer.
        """
        self.set_controls_enabled(False)
        self.show_loading("⏳ Running Newton solver...")

        params = self.collect_params()

        def run():
            try:
                frames, dt = self.sim.run_simulation(params)

                total_time = len(frames) * dt
                frequency = 1.0 / dt

                # Update labels
                self.anim_duration_label.setText(f"Animation duration (s): {total_time:.3f}")
                self.anim_frequency_label.setText(f"Animation frequency (Hz): {frequency:.3f}")

                # Load animation
                self.viewer.load_animation(frames, dt)
                self.viewer.loop_enabled = self.checkbox_loop.isChecked()

            except Exception as e:
                msg = QMessageBox(self)
                msg.setWindowTitle("Simulation Error")
                msg.setIcon(QMessageBox.Critical)
                msg.setText("❌ Simulation failed.\nPlease check your parameters.")
                msg.setInformativeText(str(e))
                msg.exec_()

            finally:
                self.loading.close()
                self.set_controls_enabled(True)

        QTimer.singleShot(100, run)

    # ======================================================================
    # CSV EXPORT
    # ======================================================================

    def export_csv(self):
        """
        Generate a CSV file containing:
            • time (s)
            • sweep angle evolution (rad)
            • flattened segment coordinates for each timestep

        The file is saved in /data with an automatic timestamp.
        """
        params = self.collect_params()

        try:
            path = self.sim.generate_csv(params)
            QMessageBox.information(self, "CSV Generated", f"Saved to:\n{path}")
        except Exception as e:
            QMessageBox.critical(self, "CSV Error", str(e))


# ======================================================================
# MAIN EXECUTION
# ======================================================================
if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
