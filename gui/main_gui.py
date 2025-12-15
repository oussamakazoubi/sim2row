import sys

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QDoubleSpinBox, QSpinBox,
    QPushButton, QGroupBox, QCheckBox,
    QProgressDialog, QMessageBox
)
from PyQt5.QtCore import Qt, QTimer

from gui.viewer_3d import Viewer3D
from s2r_run import S2RSimulation


class MainWindow(QMainWindow):
    """
    Main GUI window for the S2R rowing simulation tool.

    Responsibilities
    ----------------
    • Provide user controls for rowing style parameters
    • Launch and manage simulations through S2RSimulation
    • Control playback, speed, and frame stepping via Viewer3D
    """

    def __init__(self, yaml_file):
        """Initialize the main window, widgets, layouts, and signal bindings."""
        super().__init__()

        self.setWindowTitle("S2R – Rower Simulator")
        self.resize(1150, 720)

        # ============================================================
        # Simulation backend
        # ============================================================
        self.sim = S2RSimulation(yaml_file)
        initial = self.sim.get_initial_parameters()

        # ============================================================
        # Main layout
        # ============================================================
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

        self.cadence = self.add_spinbox(
            "Cadence (spm)", initial["cadence"], global_layout
        )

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
        self.leg_catch_Zangle = self.add_spinbox(
            "leg_catch_Zangle (deg)", initial["leg_catch_Zangle"], legs_layout
        )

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
        self.trunk_catch_Zangle = self.add_spinbox(
            "trunk_catch_Zangle (deg)", initial["trunk_catch_Zangle"], trunk_layout
        )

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
        self.shoulder_elbow_Zangle = self.add_spinbox(
            "shoulder_elbow_Zangle (deg)", initial["shoulder_elbow_Zangle"], arms_layout
        )

        arms_box.setLayout(arms_layout)
        grid.addWidget(arms_box, 1, 0)

        left_layout.addLayout(grid)

        # ------------------------------------------------------------
        # APPLY BUTTON
        # ------------------------------------------------------------
        self.btn_apply = QPushButton("Apply Changes")
        self.btn_apply.setFixedHeight(40)
        left_layout.addWidget(self.btn_apply)

        # ============================================================
        # PLAYBACK CONTROLS
        # ============================================================
        play_box = QGroupBox("Playback")
        play_layout = QVBoxLayout()

        # Transport buttons
        transport_layout = QHBoxLayout()
        self.btn_play = QPushButton("▶ Play")
        self.btn_pause = QPushButton("⏸ Pause")
        self.btn_reset = QPushButton("⏹ Reset")

        transport_layout.addWidget(self.btn_play)
        transport_layout.addWidget(self.btn_pause)
        transport_layout.addWidget(self.btn_reset)
        play_layout.addLayout(transport_layout)

        # ------------------------------------------------------------
        # FRAME STEPPING CONTROLS
        # ------------------------------------------------------------
        step_box = QGroupBox("Frame stepping")
        step_layout = QHBoxLayout()

        self.btn_step_back = QPushButton("⏮")
        self.btn_step_forward = QPushButton("⏭")

        self.step_spin = QSpinBox()
        self.step_spin.setMinimum(1)
        self.step_spin.setMaximum(10_000)
        self.step_spin.setValue(1)

        step_layout.addWidget(self.btn_step_back)
        step_layout.addWidget(QLabel("Frames"))
        step_layout.addWidget(self.step_spin)
        step_layout.addWidget(self.btn_step_forward)
        step_layout.addStretch()

        step_box.setLayout(step_layout)
        play_layout.addWidget(step_box)

        # ------------------------------------------------------------
        # SPEED CONTROLS
        # ------------------------------------------------------------
        speed_box = QGroupBox("Speed")
        speed_layout = QVBoxLayout()

        speed_top = QHBoxLayout()
        speed_top.addWidget(QLabel("Multiplier (×)"))

        self.speed_spin = QDoubleSpinBox()
        self.speed_spin.setRange(0.1, 5.0)
        self.speed_spin.setDecimals(2)
        self.speed_spin.setSingleStep(0.05)
        self.speed_spin.setValue(1.0)

        speed_top.addWidget(self.speed_spin)
        speed_top.addStretch()
        speed_layout.addLayout(speed_top)

        preset_layout = QGridLayout()
        presets = [0.25, 0.5, 1.0, 1.25, 1.5, 2.0]

        for i, value in enumerate(presets):
            btn = QPushButton(f"{value:g}×")
            btn.setFixedWidth(55)
            btn.clicked.connect(lambda _, v=value: self.speed_spin.setValue(v))
            preset_layout.addWidget(btn, i // 3, i % 3)

        speed_layout.addLayout(preset_layout)
        speed_box.setLayout(speed_layout)
        play_layout.addWidget(speed_box)

        # Loop checkbox
        self.checkbox_loop = QCheckBox("Loop animation")
        self.checkbox_loop.setChecked(True)
        play_layout.addWidget(self.checkbox_loop)

        play_box.setLayout(play_layout)
        left_layout.addWidget(play_box)
        left_layout.addStretch()

        # ============================================================
        # RIGHT PANEL — 3D VIEWER
        # ============================================================
        right_layout = QVBoxLayout()
        self.viewer = Viewer3D(self)
        self.viewer.loop_enabled = True
        right_layout.addWidget(self.viewer)

        # ============================================================
        # ASSEMBLE MAIN LAYOUT
        # ============================================================
        main_layout.addLayout(left_layout, 1)
        main_layout.addLayout(right_layout, 4)
        self.setCentralWidget(main_widget)

        # ============================================================
        # SIGNAL CONNECTIONS
        # ============================================================
        self.btn_apply.clicked.connect(self.confirm_parameters)

        self.btn_play.clicked.connect(self.viewer.play)
        self.btn_pause.clicked.connect(self.viewer.pause)
        self.btn_reset.clicked.connect(self.viewer.reset)

        self.btn_step_forward.clicked.connect(
            lambda: self.viewer.step_forward(self.step_spin.value())
        )
        self.btn_step_back.clicked.connect(
            lambda: self.viewer.step_backward(self.step_spin.value())
        )

        self.checkbox_loop.stateChanged.connect(
            lambda state: setattr(self.viewer, "loop_enabled", bool(state))
        )

        self.speed_spin.valueChanged.connect(
            lambda v: setattr(self.viewer, "speed", v)
        )

    # ==================================================================
    # UTILITY METHODS
    # ==================================================================

    def add_spinbox(self, label_text, default, layout):
        """Create a labeled QDoubleSpinBox and add it to a layout."""
        label = QLabel(label_text)
        spin = QDoubleSpinBox()
        spin.setRange(-2000, 2000)
        spin.setDecimals(4)
        spin.setValue(default)
        layout.addWidget(label)
        layout.addWidget(spin)
        return spin

    def collect_params(self):
        """Collect GUI parameters for S2RSimulation."""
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

    def set_controls_enabled(self, enabled: bool):
        """Enable or disable all interactive widgets."""
        widgets = [
            self.btn_apply, self.btn_play, self.btn_pause, self.btn_reset,
            self.btn_step_forward, self.btn_step_back,
            self.checkbox_loop, self.speed_spin, self.step_spin
        ]
        for w in widgets:
            w.setEnabled(enabled)

    def show_loading(self, text="Generating simulation..."):
        """Show a modal loading dialog while simulation runs."""
        self.loading = QProgressDialog(text, None, 0, 0, self)
        self.loading.setWindowModality(Qt.ApplicationModal)
        self.loading.setCancelButton(None)
        self.loading.show()

    # ==================================================================
    # SIMULATION EXECUTION
    # ==================================================================

    def confirm_parameters(self):
        """Run the simulation and load animation frames into the viewer."""
        self.set_controls_enabled(False)
        self.show_loading("⏳ Running Newton solver...")

        params = self.collect_params()

        def run():
            try:
                frames, dt = self.sim.run_simulation(params)
                self.viewer.load_animation(frames, dt)
                self.viewer.loop_enabled = self.checkbox_loop.isChecked()
            except Exception as e:
                QMessageBox.critical(
                    self,
                    "Simulation Error",
                    "❌ Simulation failed.\nPlease check your parameters.",
                    str(e)
                )
            finally:
                self.loading.close()
                self.set_controls_enabled(True)

        QTimer.singleShot(100, run)


def launch_gui(yaml_file):
    """Launch the Qt GUI application."""
    app = QApplication(sys.argv)
    window = MainWindow(yaml_file)
    window.show()
    sys.exit(app.exec_())
