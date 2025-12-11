import os
import sys
import datetime
import numpy as np
import argparse
from boat_oars_rower_s_system import BOR_system

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.animation import FuncAnimation, FFMpegWriter
from mpl_toolkits.mplot3d.art3d import Line3DCollection
import matplotlib.cm as cm

import math
import csv



# ============================================================
#   CLEAN FINAL CLASS FOR GUI — CORRECT, PHYSICS-CONSISTENT
# ============================================================
class S2RSimulation:
    """
    Thin clean API between GUI and BOR_system.
    GUI only receives:
        • frames = dict(segment_name → (p1,p2))
        • dt     = physical timestep
    """

    def __init__(self, yaml_file):
        self.yaml_file = yaml_file
        self._load_bor()

    # ------------------------------------------------------------
    def _load_bor(self):
        """Reset BOR_system for clean deterministic behavior."""
        self.bor = BOR_system(yaml_sim_file=self.yaml_file)
        self.bor.compute_mass()
        self.bor.init_pos()
        self.bor.update_rowers_pos()

    # ------------------------------------------------------------
    def get_initial_parameters(self):
        rower = self.bor.rower[0]

        return {
            "cadence": rower.stroke_rate,

            "a_sig_legs": rower.a_sig_legs,
            "k_drive_legs": rower.k_drive_legs,
            "k_recovery_legs": rower.k_recovery_legs,
            "leg_catch_Zangle": math.degrees(rower.leg_catch_Zangle),

            "a_sig_trunk": rower.a_sig_trunk,
            "k_drive_trunk": rower.k_drive_trunk,
            "k_recovery_trunk": rower.k_recovery_trunk,
            "trunk_catch_Zangle": math.degrees(rower.trunk_catch_Zangle),

            "a_sig_arms": rower.a_sig_arms,
            "k_drive_arms": rower.k_drive_arms,
            "k_recovery_arms": rower.k_recovery_arms,
            "shoulder_elbow_Zangle": math.degrees(rower.shoulder_elbow_Zangle),
        }

    # ------------------------------------------------------------
    def _apply_parameters(self, params):
        """Apply GUI parameters back into BOR_system."""
        rower = self.bor.rower[0]

        rower.stroke_rate = params["cadence"]
        rower.t_stroke = 60.0 / rower.stroke_rate

        # Legs
        rower.a_sig_legs = params["a_sig_legs"]
        rower.k_drive_legs = params["k_drive_legs"]
        rower.k_recovery_legs = params["k_recovery_legs"]
        rower.leg_catch_Zangle = math.radians(params["leg_catch_Zangle"])

        # Trunk
        rower.a_sig_trunk = params["a_sig_trunk"]
        rower.k_drive_trunk = params["k_drive_trunk"]
        rower.k_recovery_trunk = params["k_recovery_trunk"]
        rower.trunk_catch_Zangle = math.radians(params["trunk_catch_Zangle"])

        # Arms
        rower.a_sig_arms = params["a_sig_arms"]
        rower.k_drive_arms = params["k_drive_arms"]
        rower.k_recovery_arms = params["k_recovery_arms"]
        rower.shoulder_elbow_Zangle = math.radians(params["shoulder_elbow_Zangle"])

    # ------------------------------------------------------------
    def run_simulation(self, params):
        """
        GUI calls this to animate.
        Returns: frames, dt
        """
        self._load_bor()
        self._apply_parameters(params)

        rower = self.bor.rower[0]
        rower.t_release_t_stroke_ratio = 1.0 / (1.0 + 1.0 / rower.drive2recovery_ratio)

        v_moy, frames = self.bor.solv_Newton_law_one_stroke(save=True)

        dt = self.bor.timestep_dtc

        return frames, dt

    # ------------------------------------------------------------
    def generate_csv(self, params):
        """
        Produces ONE CSV for entire stroke:
        time, segment_name, x1,y1,z1, x2,y2,z2
        """

        # Reset clean BOR system before run
        self._load_bor()
        self._apply_parameters(params)

        # >>> Perform full stroke and capture segments
        v_moy, frames = self.bor.solv_Newton_law_one_stroke(save=True)

        # Get dt
        dt = self.bor.timestep_dtc

        # ---------------------------------------------------
        # Prepare CSV directory
        # ---------------------------------------------------
        data_dir = os.path.join(os.getcwd(), "data")
        os.makedirs(data_dir, exist_ok=True)

        timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M")
        base_name = f"data_{timestamp}.csv"
        filepath = os.path.join(data_dir, base_name)

        # Handle duplicates: add (1), (2), ...
        n = 1
        while os.path.exists(filepath):
            filepath = os.path.join(
                data_dir, f"data_{timestamp}({n}).csv"
            )
            n += 1

        # ---------------------------------------------------
        # WRITE CSV
        # ---------------------------------------------------
        with open(filepath, "w", newline="") as f:
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "time",
                    "segment",
                    "x1","y1","z1",
                    "x2","y2","z2"
                ]
            )
            writer.writeheader()

            time_t = 0.0
            for frame in frames:
                for name, (p1, p2) in frame.items():
                    writer.writerow({
                        "time": time_t,
                        "segment": name,
                        "x1": p1[0], "y1": p1[1], "z1": p1[2],
                        "x2": p2[0], "y2": p2[1], "z2": p2[2],
                    })
                time_t += dt

        return filepath



# ============================================================
#  EVERYTHING BELOW THIS LINE = ORIGINAL FILE, UNCHANGED
# ============================================================

def init():
    return lines

def update(frame):
    global lines
    for line in lines:
        line.remove()
    lines = []

    segments = segments_GUI[frame]
    i = 0
    for name, seg in segments.items():
        i += 1
        (x1, y1, z1), (x2, y2, z2) = seg
        c = colors_palette[i % len(colors_palette)]
        line, = ax.plot([x1, x2], [y1, y2], [z1, z2], color=c, lw=2)
        lines.append(line)

    ax.set_title(f"Segments 3D — Frame {frame+1}")
    return lines



if __name__ == "__main__":
    print("""
    S2R           o    o    o    o
               /\/) /\/) /\/) /\/)
        ______/__/_/__/_/__/_/__/______     
    -~-~ `---/----/----/----/-------'  -~-~
     -~-~-~-~  -~-~  -~-~-~-~    Version : {0} 
    \n\n""")
    
    
    def arg_parse_args():
        parser = argparse.ArgumentParser()
        parser.add_argument("-gui","--gui",
                            action="store_true",
                            help="active the Graphical User Interface")
        
        parser.add_argument('yaml_sim_file',
                            help="the name of the simulation yaml file necessary to run S2R you have to launch S2R from the path of the sim_file.yaml")

        return parser.parse_args()
    
    args = arg_parse_args()

    if os.path.isfile(args.yaml_sim_file):      
        bor = BOR_system(yaml_sim_file=args.yaml_sim_file)
    else:
        print(
        'ERROR : invalid yaml_sim_file, you must give the name of the simulation yaml file, you have to launch S2R from the path of the sim_file.yaml.')
        sys.exit()
        
    
    ################        
    # run simulation
    ################
    bor.compute_mass()
    bor.init_pos()
    bor.update_rowers_pos()
    
    
    if (args.gui):
        print("Launch the GUI !")
    

    v_moy, segments_GUI = bor.solv_Newton_law_one_stroke(save=False)
    v_moy, segments_GUI = bor.solv_Newton_law_one_stroke(save=True)
    

    print("v_moy", v_moy)

    
    if (args.gui):
       
        lines = []
 
        fig = plt.figure()
        ax = fig.add_subplot(111, projection='3d')
        ax.set_xlim(-2, 2)
        ax.set_ylim(-2, 2)
        ax.set_zlim(-2, 2)
        ax.set_box_aspect([1, 1, 1])
        ax.set_title("Segments 3D")

        max_segments = 20
        colors_palette = cm.plasma(np.linspace(0, 1, max_segments))
    
        ani = FuncAnimation(fig, update, frames=len(segments_GUI),
                            init_func=init, interval=500, blit=False)

        writer = FFMpegWriter(fps=30, metadata={'test':'anim'})
        ani.save("animation.mp4", writer=writer)
        plt.show()

        
    
    print("End s2r_run")
