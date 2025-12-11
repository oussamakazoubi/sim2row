"""

boat_oars_rower_s_system.py module: define the class BOR_system

"""
import os
import math
import yaml
import numpy as np
from body_boat_oar_rower import Boat,Oar,Rower
from utils.yml_check import get_nested_value_with_check
import copy
from models.compute_initial_heave import compute_initial_heave
from utils.misc import Xmin_Point_circle_line_intersectionXZ, \
                       Xmax_Point_circle_line_intersectionXY, \
                       Xmax_Point_circle_line_intersectionXZ, \
                       Xmax_Point_sphere_2points_line_intersection, \
                       line_line_intersectionXZ, \
                       rotate_Y_axis,angle_intersection2spheres, \
                       angle_3points, \
                       distance_via_angle, \
                       circle_intersection_2spheres,\
                       circle_plane_intersection, \
                       invert_y_component, \
                       Xmin_Point_intersection_circleXY_sphere, \
                       Zmax_Point_circle_line_intersectionXZ, \
                       Zmax_Point_circle_circle_intersectionXZ
from utils.compute_derivative import compute_derivative
from utils.compute_integral import compute_integral
                       
                       
from functools import cached_property
from models.rower_stretching_law import stretch_law_0_1_0
import csv

class BOR_system:

    """

    A BOR system is a mechanical system which contains:
    - a hull
    - oars
    - one or several rowers

    :Author: AL

    :Attributes:
        • **boat** *(Body)*
        • **oar** *(Oar)*
        • **rower** *(Oar)*         

    """ 
    mass: float = 0.0
    # center of mass of the BOR system with respect to R0
    center_of_mass : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    # moment of inertia along the Y-axis at the reference point of the boat Ob
    moment_of_inertia_Ob_y: float = 0.0
    moment_of_inertia_Ob_y_tc: float = 0.0
    moment_of_inertia_Ob_y_tp: float = 0.0
    moment_of_inertia_Ob_y_tq: float = 0.0
    
    # vector ObCG (=pos_cg_Rb), CG velocity of the center of mass
    # of the BOR system with respect to the boat frame of reference Rb
    # at the time configuration tc, tp and tq, expressed in R0 
    pos_cg_Rb_tc : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z] 
    pos_cg_Rb_tp : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    pos_cg_Rb_tq : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    
    vel_cg_Rb_tc : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z] 
    vel_cg_Rb_tp : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    vel_cg_Rb_tq : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    
    # position and velocity of the reference point of the BOR system 
    # (= reference point of the boat boat.Ob_R0) with respect to R0
    # at time configuration td, tc, tp and tq, expressed in R0 

 
    pos_Ob_tc : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    pos_Ob_tp : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    pos_Ob_tq : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
  
    vel_Ob_tc : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    vel_Ob_tp : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    vel_Ob_tq : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]
    
    acc_Ob_tc : np.array([0.0, 0.0, 0.0])   # coordinates [x, y, z]


    
    # angular variables are the one of the boat with respect to R0
    # (= rotation angle of the boat boat.rotation_angle) 
    # at time configuration  td, tc, tp and tq, 
    ang_rot_tc : float = 0.0 
    ang_rot_tp : float = 0.0 
    ang_rot_tq : float = 0.0
    
    ang_vel_tc : float = 0.0 
    ang_vel_tp : float = 0.0 
    ang_vel_tq : float = 0.0 
    
    ang_acc_tc : float = 0.0 

    
    sum_Mi_ObGi_vect_velGi_Rb_tc : float = 0.0
    sum_Mi_ObGi_vect_velGi_Rb_tp : float = 0.0
    sum_Mi_ObGi_vect_velGi_Rb_tq : float = 0.0      
        
    sum_I_GiSi_omega_i_b_tc : float = 0.0
    sum_I_GiSi_omega_i_b_tp : float = 0.0
    sum_I_GiSi_omega_i_b_tq : float = 0.0    

    
    time_tc : float = 0.0
    time_tp : float = 0.0    
    time_tq : float = 0.0
    
    timestep_dtc : float = 0.0
    timestep_dtp : float = 0.0
    
    time_disc_order: int = 2
    
    nb_dt_stroke: int = 100
    
    first_stroke: bool = True
    
    
    def __init__(self, yaml_sim_file):
        
        self.mass= 0.0        
        self.center_of_mass=np.array([0.0, 0.0, 0.0])
        
        self.moment_of_inertia_Ob_y=0.0 
        
        self.moment_of_inertia_Ob_y_tc=0.0
        self.moment_of_inertia_Ob_y_tp=0.0        
        self.moment_of_inertia_Ob_y_tq=0.0
        
        self.sum_Mi_ObGi_vect_velGi_Rb_tc=0.0
        self.sum_Mi_ObGi_vect_velGi_Rb_tp=0.0
        self.sum_Mi_ObGi_vect_velGi_Rb_tq=0.0        
        
        self.sum_I_GiSi_omega_i_b_tc=0.0
        self.sum_I_GiSi_omega_i_b_tp=0.0
        self.sum_I_GiSi_omega_i_b_tq=0.0        
        
        self.pos_cg_Rb_tc=np.array([0.0, 0.0, 0.0])
        self.pos_cg_Rb_tp=np.array([0.0, 0.0, 0.0])        
        self.pos_cg_Rb_tq=np.array([0.0, 0.0, 0.0])
        self.vel_cg_Rb_tc=np.array([0.0, 0.0, 0.0])
        self.vel_cg_Rb_tp=np.array([0.0, 0.0, 0.0])        
        self.vel_cg_Rb_tq=np.array([0.0, 0.0, 0.0])


        self.pos_Ob_tc=np.array([0.0, 0.0, 0.0])
        self.pos_Ob_tp=np.array([0.0, 0.0, 0.0])
        self.pos_Ob_tq=np.array([0.0, 0.0, 0.0])
               
        self.vel_Ob_tc=np.array([0.0, 0.0, 0.0])
        self.vel_Ob_tp=np.array([0.0, 0.0, 0.0])
        self.vel_Ob_tq=np.array([0.0, 0.0, 0.0])    
        
        self.acc_Ob_tc=np.array([0.0, 0.0, 0.0])   
               
        self.ang_rot_tc=0.0
        self.ang_rot_tp=0.0
        self.ang_rot_tq=0.0
              
        self.ang_vel_tc=0.0
        self.ang_vel_tp=0.0
        self.ang_vel_tq=0.0     
        
        self.ang_acc_tc=0.0           
        
        
        self._heel2ankle_Rb= None
        self._heel2ankle= None
        
        self.time_tc= 0.0
        self.time_tp= 0.0
        self.time_tq= 0.0
               
        self.timestep_dtc = 0.0
        self.timestep_dtp = 0.0
        

        
        self.time_disc_order = 2
        self.first_stroke = True
        
        # ---- Load sim file as dictionary ----
        if os.path.isfile(yaml_sim_file):
            with open(yaml_sim_file, 'r') as sim_data_file:
                sim_data = yaml.full_load(sim_data_file)
        else:
            print(os.path.abspath(yaml_sim_file))
            raise FileNotFoundError("Cannot find the simulation yaml input file.\n{0} doesn't exist.".format(yaml_sim_file))
        
        self.nb_dt_stroke=get_nested_value_with_check(sim_data,"numerical_settings:nb_time_step_per_stroke",int)
        self.input_files_directory=get_nested_value_with_check(sim_data,"input_files_directory",str)
        self.boat_oars_rowers_yaml=get_nested_value_with_check(sim_data,"boat_oars_rowers_yaml",str)
        self.bor_yaml_file_path=f"{self.input_files_directory}{os.sep}{self.boat_oars_rowers_yaml}"

        if not os.path.isfile(self.bor_yaml_file_path):
            raise ValueError("Invalid input file, Can't find %s" % self.bor_yaml_file_path)  
        
        # Boat/Oar(s)/Rower(s) creation
        # =============================
    
        with open(self.bor_yaml_file_path, 'r') as data_file:
            data = yaml.full_load(data_file)
            
            # Boat     
            self.boat=Boat.create_from_data(key_level0="boat", data=data)
            #print("boat")
            #print(self.boat)

            # Oars         
            self.oar_L=[]
            i=1
            while (key := f"oars_{i}") in data:
                self.oar_L.append(Oar.create_from_data(key_level0=f"oars_{i}", data=data))
                #print("oar",i)
                #print(self.oar_L[0])
                i +=1
            self.oar_R=[]
            self.oar_R=copy.deepcopy(self.oar_L)
            
            
            # Rowers
            
            self.rower=[]
            i=1
            while (key :=f"rower_{i}" ) in data["rowers"]:
                rower_data = data["rowers"].get(key)
                rower_yaml_file=get_nested_value_with_check(rower_data,"yaml_file",str)
                rower_yaml_file_path=f"{self.input_files_directory}{os.sep}{rower_yaml_file}"
                if not os.path.isfile(rower_yaml_file_path):
                    raise ValueError("Invalid input file, Can't find %s" % rower_yaml_file_path) 
                with open(rower_yaml_file_path, 'r') as data_rower_yaml_file:
                    rower_yaml_file_data=yaml.full_load(data_rower_yaml_file)
                rower_data_and_file= rower_data | rower_yaml_file_data
                self.rower.append(Rower.create_from_data_and_file(data=rower_data_and_file))
                
                # settings
                self.rower[i-1].release_handle_handle_distance=get_nested_value_with_check(rower_data,"settings:release_handle_handle_distance",float)
                self.rower[i-1].release_handle_trunk_distance=get_nested_value_with_check(rower_data,"settings:release_handle_trunk_distance",float)

                # style
                self.rower[i-1].a_sig_legs=get_nested_value_with_check(rower_data,"style:legs:a_sig",float)
                self.rower[i-1].k_drive_legs=get_nested_value_with_check(rower_data,"style:legs:k_drive",float)
                self.rower[i-1].k_recovery_legs=get_nested_value_with_check(rower_data,"style:legs:k_recovery",float)
                self.rower[i-1].leg_catch_Zangle=np.deg2rad(get_nested_value_with_check(rower_data,"style:legs:catch_angle",float))
                
                self.rower[i-1].a_sig_trunk=get_nested_value_with_check(rower_data,"style:trunk:a_sig",float)
                self.rower[i-1].k_drive_trunk=get_nested_value_with_check(rower_data,"style:trunk:k_drive",float)
                self.rower[i-1].k_recovery_trunk=get_nested_value_with_check(rower_data,"style:trunk:k_recovery",float)
                
                self.rower[i-1].trunk_catch_Zangle=np.deg2rad(get_nested_value_with_check(rower_data,"style:trunk:catch_angle",float))
                self.rower[i-1].trunk_release_Zangle=np.deg2rad(get_nested_value_with_check(rower_data,"style:trunk:release_angle",float))
                
                self.rower[i-1].trunk_catch_hip_shoulder_pelvis_angle=np.deg2rad(get_nested_value_with_check(rower_data,"style:trunk:catch_hip_shoulder_pelvis_angle",float))
                self.rower[i-1].trunk_release_hip_shoulder_pelvis_angle=np.deg2rad(get_nested_value_with_check(rower_data,"style:trunk:release_hip_shoulder_pelvis_angle",float))
                
                self.rower[i-1].trunk_catch_abdomen_thorax_angle=np.deg2rad(get_nested_value_with_check(rower_data,"style:trunk:catch_abdomen_thorax_angle",float))
                self.rower[i-1].trunk_release_abdomen_thorax_angle=np.deg2rad(get_nested_value_with_check(rower_data,"style:trunk:release_abdomen_thorax_angle",float))
                
                self.rower[i-1].a_sig_arms=get_nested_value_with_check(rower_data,"style:arms:a_sig",float)
                self.rower[i-1].k_drive_arms=get_nested_value_with_check(rower_data,"style:arms:k_drive",float)
                self.rower[i-1].k_recovery_arms=get_nested_value_with_check(rower_data,"style:arms:k_recovery",float)

                # stroke_rate and drive2recovery_ratio
                self.rower[i-1].stroke_rate=get_nested_value_with_check(data,"rowers:stroke_rate",float)
                self.rower[i-1].drive2recovery_ratio=get_nested_value_with_check(data,"rowers:drive2recovery_ratio",float)
                self.rower[i-1].t_release_t_stroke_ratio=1./(1.+1./self.rower[i-1].drive2recovery_ratio)
                self.rower[i-1].t_stroke=60./self.rower[i-1].stroke_rate
                i +=1
                #print("rower",i-2)
                #print(self.rower[i-2])
            
            self.hip_at_catch_Rb=np.empty_like(self.boat._foot_stretcher_Rb)
            self.hip_at_release_Rb=np.empty_like(self.boat._foot_stretcher_Rb)
        

    @cached_property
    def heel2ankle_Rb(self):
        if self._heel2ankle_Rb is None:
            self._heel2ankle_Rb=np.empty_like(self.boat._foot_stretcher_Rb)
            for i in range(len(self.rower)):
                self._heel2ankle_Rb[i]= rotate_Y_axis(vector=np.array([-self.rower[i].foot_R.length*self.rower[i].heel2ankle_ankle_height_ratio,0.0,self.rower[i].foot_R.length]),
                                                     angle=self.boat.foot_stretcher_angle_Rb[i])
        return self._heel2ankle_Rb        
    


    @cached_property
    def hip2ankle_z_angle(self):
        _hip2ankle_z_angle=np.zeros(len(self.rower))
        for i in range(len(self.rower)):
            _hip2ankle_z_angle[i]= math.asin( (self.rower[i].hip2hip_dist/2-self.boat._foot_stretcher_Rb[i][1])
                                             /(self.rower[i].leg_R.length+self.rower[i].thigh_R.length) )
        return _hip2ankle_z_angle

    @cached_property
    # y-cooordinate of the right knee
    def knee_R_y(self):
        _knee_R_y=np.zeros(len(self.rower))
        for i in range(len(self.rower)):
            _knee_R_y[i] = (self.boat._foot_stretcher_Rb[i][1]
                         + (self.rower[i].hip2hip_dist/2-self.boat._foot_stretcher_Rb[i][1])
                         * self.rower[i].leg_R.length
                         /(self.rower[i].leg_R.length+self.rower[i].thigh_R.length))
        return _knee_R_y
    
    @property
    def vertical_oar_angle(self):
        _vertical_oar_angle=np.zeros(len(self.rower))
        for i in range(len(self.rower)):
            _vertical_oar_angle[i] = math.asin(self.boat.oarlock_pin[i][2]
                                              / (self.oar_R[i].length
                                               -(self.oar_R[i].inboard
                                                +self.boat.oarlock_width/2
                                                +self.oar_R[i].blade_length)))
        return _vertical_oar_angle
    
    
    
    def heel2ankle(self,i):
        self._heel2ankle = rotate_Y_axis(vector=np.array(self.heel2ankle_Rb[i]),
                                         angle=self.boat.rotation_angle)
        return self._heel2ankle   
    
    def sweep_angle(self,i):
        _hand_pos=self.rower[i].forearm_hand_R.end_points[1]
        _hand_oarlock_angle=np.arctan2(self.boat.oarlock_pin[i][1]-_hand_pos[1],self.boat.oarlock_pin[i][0]-_hand_pos[0])
        _sweep_angle=_hand_oarlock_angle+np.atan(self.boat.oarlock_length/( (self.oar_R[i].inboard
                                                                             +self.boat.oarlock_width/2
                                                                             -self.rower[i].hand_width/2
                                                                             )*np.cos(self.vertical_oar_angle[i])
                                                                           )
                                                 )
        return _sweep_angle
    
    def oar_handle_pos(self,i):
        _sweep_angle=self.sweep_angle(i)
        _oar_handle_pos=self.boat.oarlock_pin[i] \
                       + [self.boat.oarlock_length*np.cos(_sweep_angle+math.pi/2),
                          self.boat.oarlock_length*np.sin(_sweep_angle+math.pi/2),
                          0.0] \
                       + [-np.cos(_sweep_angle)*(self.oar_R[i].inboard+self.boat.oarlock_width/2)*np.cos(self.vertical_oar_angle[i]), 
                          -np.sin(_sweep_angle)*(self.oar_R[i].inboard+self.boat.oarlock_width/2)*np.cos(self.vertical_oar_angle[i]),
                          (self.oar_R[i].inboard+self.boat.oarlock_width/2)*np.sin(self.vertical_oar_angle[i])]
        return _oar_handle_pos
    
    def oar_blade_root_nodef_pos(self,i):
        _sweep_angle=self.sweep_angle(i)
        _oar_blade_root_nodef_pos = self.oar_handle_pos(i) \
                                  + [np.cos(_sweep_angle)*(self.oar_R[i].length-self.oar_R[i].blade_length)*np.cos(self.vertical_oar_angle[i]),
                                     np.sin(_sweep_angle)*(self.oar_R[i].length-self.oar_R[i].blade_length)*np.cos(self.vertical_oar_angle[i]),
                                     -(self.oar_R[i].length-self.oar_R[i].blade_length)*np.sin(self.vertical_oar_angle[i])]
        return _oar_blade_root_nodef_pos
               
    
    def oar_blade_root_def_pos(self,i,normal_fluid_force):
        _sweep_angle=self.sweep_angle(i)
        linear_dev=normal_fluid_force/self.oar_R[i].shaft_linear_stiffness
        
        _oar_blade_root_def_pos = self.oar_blade_root_nodef_pos(i) \
                                + [ np.sin(_sweep_angle)*linear_dev,
                                   -np.cos(_sweep_angle)*linear_dev,
                                    0.0]
        return _oar_blade_root_def_pos
    
    def oar_blade_center_def_pos(self,i,normal_fluid_force):
        _sweep_angle=self.sweep_angle(i)    
        angular_dev=normal_fluid_force/self.oar_R[i].shaft_angular_stiffness
        
        _blade_angle=_sweep_angle+self.oar_R[i].shaft_blade_angle-angular_dev
        
        _root_blade_center_dist=self.oar_R[i].blade_length/2.0
        _oar_blade_center_def_pos = self.oar_blade_root_def_pos(i,normal_fluid_force) \
                                  + [np.cos(_blade_angle)*_root_blade_center_dist*np.cos(self.vertical_oar_angle[i]),
                                     np.sin(_blade_angle)*_root_blade_center_dist*np.cos(self.vertical_oar_angle[i]),
                                     -_root_blade_center_dist*np.sin(self.vertical_oar_angle[i])]
        return _oar_blade_center_def_pos

        
    def compute_mass(self):
        self.mass = self.boat.mass \
                  + sum(r.mass for r in self.rower) \
                  #+ sum(o.mass for o in self.oar_L) \
                  #+ sum(o.mass for o in self.oar_R)
        print(self.mass)
        
    def compute_center_of_mass(self):
        self.center_of_mass = ( self.boat.mass*self.boat.center_of_mass 
                              + sum(r.mass*r.center_of_mass for r in self.rower) 
                              #+ sum(o.mass*o.center_of_mass for o in self.oar_L) 
                              #+ sum(o.mass*o.center_of_mass for o in self.oar_R)
                              ) / self.mass

    def compute_inertia(self):
        # inertia of oar not taken into account for the Y-axis rotation
        self.moment_of_inertia_Ob_y = ( self.boat.moment_of_inertia_y 
                                      + sum( r.inertia_cg_y 
                                           + r.mass*(np.dot(self.boat.Ob_R0-r.center_of_mass,
                                                            self.boat.Ob_R0-r.center_of_mass)
                                                    )
                                           for r in self.rower)
                                      )

    def pos_Rb2R0(self,P_Rb):
        P_R0=self.boat.Ob_R0+rotate_Y_axis(vector=np.array(P_Rb),
                                           angle=self.boat.rotation_angle)
        return P_R0
        
    def pos_R02Rb(self,P_R0):
        P_Rb=rotate_Y_axis(vector=np.array(P_R0-self.boat.Ob_R0),
                           angle=-self.boat.rotation_angle)
        return P_Rb
            
    
#    def update_inertia_properties(self):
        
                
    def init_pos(self):
        
        # computation of the initial heave and set the initial reference point
        self.boat.Ob_R0=[0,0,compute_initial_heave(f"{self.input_files_directory}{os.sep}{self.boat.hydrostatic_database}",self.mass)]
        # computation of the initial pitch
        # WARNING : set to zero if only the surge motion is solved
        self.boat.rotation_angle=0.0
        
        
        # computation of the foot stretcher position according to the setting of each rower
        
        for i in range(len(self.rower)):

            # first step: computation of the intersection in the plane XY of the circle describe by the handle and the x-axis translated along the y-axis by half ot the distance between handle in the release position of the rower. Computation done in the hydrostatic position of the hull !
            #vertical_oar_angle= math.asin(self.boat.oarlock_pin[i][2]/(self.oar_R[i].length-(self.oar_R[i].inboard+self.boat.oarlock_width/2+self.oar_R[i].blade_length))) 
            # => now defined as a @cached_property
            
            # the distance between the center of the sleeve and the oarlock_pin is not taken into account here since the sweep angle is not required here
            # the real sweep angle will be deduced using a geometry approximation (shift of an offset angle using a rectangular triangle oarlock pin - center of sleeve - handle)
            handle_at_release= Xmax_Point_circle_line_intersectionXY(circle_center=self.boat.oarlock_pin[i],
                                                                     radius=(self.oar_R[i].inboard+
                                                                             self.boat.oarlock_width/2)*math.cos(self.vertical_oar_angle[i]),
                                                                     point_line=[0.0,
                                                                                 self.rower[i].release_handle_handle_distance/2.,
                                                                                 self.boat.oarlock_pin[i][2]+
                                                                                 (self.oar_R[i].inboard+self.boat.oarlock_width/2)
                                                                                 *math.sin(self.vertical_oar_angle[i])],
                                                                     orientation_line=0.0)
                                                                     
 
        


            # computation of the position of the handle at release with respect to the reference configuration
            handle_at_release=handle_at_release-self.boat.Ob_R0
            
            print("handle_at_release",handle_at_release)
           
            vec = np.array([
                -(handle_at_release[1] - self.boat.oarlock_pin[i][1]),
                 (handle_at_release[0] - self.boat.oarlock_pin[i][0]),
                  0.0
                          ])
            
            normal2sleeve_at_release =vec/np.linalg.norm(vec)
           
            sleeve_center_at_release=self.boat.oarlock_pin[i]+normal2sleeve_at_release*self.boat.oarlock_length
           
            hand_at_release = ( handle_at_release 
                              + (sleeve_center_at_release-handle_at_release)/np.linalg.norm(sleeve_center_at_release-handle_at_release)*self.rower[i].hand_width/2.
                              )
           
          
            # second step: computation of the intersection in the plane XZ between the line describing the trunk in the release position and the line describing the seat path. Computation done in the refernce configuration of the hull.
            
            
            hip_at_release_Y0=line_line_intersectionXZ(Pt1=[0.0,0.0,self.boat.sliding_seat_z+self.boat.sliding_seat_dz+self.rower[i].seat2hip_dist], #+self.rower[i].seat2hip_dist], #+self.rower[i].seat2hip_dist],
                                                      orientation1=0.0,
                                                      Pt2=[handle_at_release[0]+self.rower[i].release_handle_trunk_distance,0.0,handle_at_release[2]],
                                                      orientation2=math.pi/2.0-self.rower[i].trunk_release_Zangle)
            
            # WARNING: to set the foot stretcher, the bending of the trunk is not taken into account
            shoulder_at_release_Y0=hip_at_release_Y0+rotate_Y_axis(vector=np.array([self.rower[i].pelvis.length
                                                                           +self.rower[i].abdomen.length
                                                                           +self.rower[i].thorax.length,0.,0.]), 
                                                                   angle=-math.pi/2+self.rower[i].trunk_release_Zangle)
            
            
            hip_at_release=hip_at_release_Y0+[0.,self.rower[i].hip2hip_dist/2,0.]
            
            shoulder_at_release=shoulder_at_release_Y0+[0.,self.rower[i].shoulder2shoulder_dist/2,0.]
            
            
            self.rower[i].elbow_joint_release_angle=angle_intersection2spheres(hand_at_release,
                                                                               shoulder_at_release,
                                                                               self.rower[i].forearm_hand_R.length,
                                                                               self.rower[i].upper_arm_R.length)
            
            

            
            # third step: computation of the intersection in the plane XZ between the circle with center the seat position at release and radius the length pelvis-heel
            # and the horizontal line crossing a point at the vertical position of the heel foot stretcher
            # warning: access to internal variables of the boat class to complete the initialization step
            
            # computation of the Z position of the ankle 
            ankle_z=float(self.boat.sliding_seat_z)-float(self.boat._foot_stretcher_Rb[i][2])+float(self.heel2ankle_Rb[i][2])
            
            # computation of the X position of the ankle using an intersection point (only X coordinate is useful)
            ankle_x=Xmin_Point_circle_line_intersectionXZ(circle_center=hip_at_release,
                                                          radius=(self.rower[i].leg_R.length+self.rower[i].thigh_R.length)*math.cos(self.hip2ankle_z_angle[i]),
                                                          point_line=[0.0,0.0,ankle_z],
                                                          orientation_line=0.0)

            # setting of the value self.boat._heel_foot_stretcher_Rb[i] using ankle_x[0] and ankle_z
            self.boat._heel_foot_stretcher_Rb[i]=np.array([ankle_x[0]-float(self.heel2ankle_Rb[i][0]),
                                                 self.boat._foot_stretcher_Rb[i][1],
                                                 ankle_z-float(self.heel2ankle_Rb[i][2])])
           
            # computation of the angle of the knee joint at catch (= minimum angle)
            
            print("self.boat.Ob_R0",self.boat.Ob_R0)
            ankle_at_catch=self.boat._heel_foot_stretcher_Rb[i]+self.heel2ankle(i)

            knee_at_catch=[ankle_at_catch[0],0.,ankle_at_catch[2]]+rotate_Y_axis(vector=np.array([self.rower[i].leg_R.length*math.cos(self.hip2ankle_z_angle[i]),self.knee_R_y[i],0.]), angle=-math.pi/2.0+self.rower[i].leg_catch_Zangle)

            # Calculation of the hip at catch
            # regarding the height of the seat, it is considered it is self.boat.sliding_seat_z at catch 
            # and self.boat.sliding_seat_z+self.boat.sliding_seat_dz at release
            hip_at_catch_Y0=Xmax_Point_circle_line_intersectionXZ(circle_center=knee_at_catch,
                                                                  radius=self.rower[i].thigh_R.length*math.cos(self.hip2ankle_z_angle[i]),
                                                                  point_line=[0.,0.,self.boat.sliding_seat_z+self.rower[i].seat2hip_dist], orientation_line=0.0)
            
            hip_at_catch=hip_at_catch_Y0+[0.,self.rower[i].hip2hip_dist/2,0.]
            
            
            # Computation of the knee joint angle at catch (minimum angle)
            self.rower[i].knee_joint_catch_angle=angle_3points(ankle_at_catch,knee_at_catch,hip_at_catch)
            # other way to compute knee_joint_catch_angle
            #self.rower[i].knee_joint_catch_angle=angle_intersection2spheres(ankle_at_catch,hip_at_catch,self.rower[i].leg_R.length,self.rower[i].thigh_R.length)
            
            # Setting the BOR attribute hip_at_catch_Rb and hip_at_release_Rb
            self.hip_at_catch_Rb[i]=hip_at_catch
            self.hip_at_release_Rb[i]=hip_at_release            
            
            
            print("end init_pos")
            
        # Impose not writeable fixed attributes    
        self.hip_at_catch_Rb.flags.writeable = False
        self.hip_at_release_Rb.flags.writeable = False
       
    def update_rowers_pos(self):        
        # use self.boat. Ob_R0, self.boat.rotation_angle
        for i in range(len(self.rower)):       
         
            # computation of the ankle-knee-hip position
            time_ratio=(self.time_tc % self.rower[i].t_stroke)/self.rower[i].t_stroke 

            stretch_knee_joint = stretch_law_0_1_0(t=time_ratio,
                                                   t_inv=self.rower[i].t_release_t_stroke_ratio,
                                                   a_sig=self.rower[i].a_sig_legs,
                                                   k_drive=self.rower[i].k_drive_legs,
                                                   k_recovery=self.rower[i].k_recovery_legs)
            
            knee_joint_angle = self.rower[i].knee_joint_catch_angle + (
                             + stretch_knee_joint*( self.rower[i].knee_joint_release_angle
                                                   -self.rower[i].knee_joint_catch_angle ) )
         
            # computation of the distance ankle-hip
            ankle_hip_dist = distance_via_angle(self.rower[i].leg_R.length,self.rower[i].thigh_R.length,knee_joint_angle)
               
            # computation of the ankle position
            ankle_pos = self.boat.heel_foot_stretcher[i] + self.heel2ankle(i)
               
            # computation of the hip position
            hip_at_catch = self.pos_Rb2R0(self.hip_at_catch_Rb[i])
            hip_at_release = self.pos_Rb2R0(self.hip_at_release_Rb[i])
            
            hip_pos=Xmax_Point_sphere_2points_line_intersection(circle_center=ankle_pos, 
                                                                radius=ankle_hip_dist, 
                                                                point1_line=hip_at_catch,
                                                                point2_line=hip_at_release)
   
            # computation of the knee position
            ankle_hip_circ_intersec=circle_intersection_2spheres(
                                    C1=ankle_pos,
                                    C2=hip_pos,
                                    r1=self.rower[i].leg_R.length,
                                    r2=self.rower[i].thigh_R.length)

            
            if (ankle_hip_circ_intersec == []):
                # leg and thigh are aligned
                knee_pos=ankle_pos+(hip_pos-ankle_pos)/np.linalg.norm(hip_pos-ankle_pos)*self.rower[i].leg_R.length                
            else :
                list_knee_pos=circle_plane_intersection(ankle_hip_circ_intersec["centre"],
                                                        ankle_hip_circ_intersec["normal"],
                                                        ankle_hip_circ_intersec["radius"],
                                                        ([0.0,self.knee_R_y[i],0.0]),
                                                        ([0.0,1.0,0.0]))
            
                if (len(list_knee_pos) == 0):
                    # leg and thigh are aligned
                    knee_pos=ankle_pos+(hip_pos-ankle_pos)/np.linalg.norm(hip_pos-ankle_pos)*self.rower[i].leg_R.length
                else :
                    idx_max_z = np.argmax(list_knee_pos[:, 2])
                    knee_pos = list_knee_pos[idx_max_z]


            # LEG - THIGH
            self.rower[i].leg_R.end_points=(ankle_pos,knee_pos)
            self.rower[i].leg_L.end_points=invert_y_component(self.rower[i].leg_R.end_points)
            self.rower[i].thigh_R.end_points=(knee_pos,hip_pos)
            self.rower[i].thigh_L.end_points=invert_y_component(self.rower[i].thigh_R.end_points)
            

            # computation of the foot tip
            foot_tip=self.boat.heel_foot_stretcher[i]+rotate_Y_axis(vector=np.array([-self.rower[i].foot_R.length*self.rower[i].foot_size_ratio,0.0,0.0]),
                                                 angle=self.boat.foot_stretcher_angle_Rb[i]+self.boat.rotation_angle)
            
            # FOOT
            self.rower[i].foot_R.end_points=(np.array(self.boat.heel_foot_stretcher[i]),np.array(foot_tip))
            self.rower[i].foot_L.end_points=invert_y_component(self.rower[i].foot_R.end_points)


    
            # computation of the hip position
            stretch_trunk_joint = stretch_law_0_1_0(t=time_ratio,
                                                    t_inv=self.rower[i].t_release_t_stroke_ratio,
                                                    a_sig=self.rower[i].a_sig_trunk,
                                                    k_drive=self.rower[i].k_drive_trunk,
                                                    k_recovery=self.rower[i].k_recovery_trunk)

            trunk_joint_Zangle = self.rower[i].trunk_catch_Zangle + (
                               + stretch_trunk_joint*( self.rower[i].trunk_release_Zangle
                                                      -self.rower[i].trunk_catch_Zangle ) 
                                                                    )
            trunk_angle=-math.pi/2+trunk_joint_Zangle+self.boat.rotation_angle
            
            # evolution law of pelvis angle to be modified to simulate technical default (as rounding of the back during release)
            trunk_additional_pelvis_angle = self.rower[i].trunk_catch_hip_shoulder_pelvis_angle + (
                                            stretch_trunk_joint*( self.rower[i].trunk_release_hip_shoulder_pelvis_angle
                                                                 -self.rower[i].trunk_catch_hip_shoulder_pelvis_angle ) )

            hip_pos_middle=np.array([hip_pos[0],0.,hip_pos[2]])
            
            pelvis_pos = hip_pos_middle \
                       + rotate_Y_axis(vector=np.array([self.rower[i].pelvis.length,0.,0.]),
                                       angle=trunk_angle
                                            +trunk_additional_pelvis_angle)
            # PELVIS           
            self.rower[i].pelvis.end_points=(hip_pos_middle,pelvis_pos)   
            
            # evolution law of abdomen_thorax_angle to be modified to simulate technical default (as rounding of the back during release)
            abdomen_thorax_angle = math.pi- ( self.rower[i].trunk_catch_abdomen_thorax_angle + (
                                            + stretch_trunk_joint*( self.rower[i].trunk_release_abdomen_thorax_angle
                                                                   -self.rower[i].trunk_catch_abdomen_thorax_angle ) )
                                            )

            abdomen_thorax_dist=distance_via_angle(self.rower[i].abdomen.length,self.rower[i].thorax.length,abdomen_thorax_angle)
            shoulder_pos_middle=Zmax_Point_circle_line_intersectionXZ(pelvis_pos,abdomen_thorax_dist,hip_pos_middle,trunk_angle)
            

            abdomen_thorax_joint_pos=Zmax_Point_circle_circle_intersectionXZ(pelvis_pos,
                                                                             self.rower[i].abdomen.length,
                                                                             shoulder_pos_middle,
                                                                             self.rower[i].thorax.length)
            

            # ABDOMEN - THORAX
            self.rower[i].abdomen.end_points=(pelvis_pos,abdomen_thorax_joint_pos)              
            self.rower[i].thorax.end_points=(abdomen_thorax_joint_pos,shoulder_pos_middle)
            
            # NECK_HEAD
            self.rower[i].neck_head.end_points=(shoulder_pos_middle+[0.0,0.0,self.rower[i].neck_head.length/2.],
                                                shoulder_pos_middle
                                                +[0.0,0.0,self.rower[i].neck_head.length]
                                                )
            
            # computation of the arms'position
            
            shoulder_pos = np.array([shoulder_pos_middle[0],self.rower[i].shoulder2shoulder_dist/2,shoulder_pos_middle[2]])
            
            stretch_elbow_joint = stretch_law_0_1_0(t=time_ratio,
                                                    t_inv=self.rower[i].t_release_t_stroke_ratio,
                                                    a_sig=self.rower[i].a_sig_arms,
                                                    k_drive=self.rower[i].k_drive_arms,
                                                    k_recovery=self.rower[i].k_recovery_arms)
            
            elbow_joint_angle = self.rower[i].elbow_joint_catch_angle + (
                             + stretch_elbow_joint*( self.rower[i].elbow_joint_release_angle
                                                   -self.rower[i].elbow_joint_catch_angle ) )
            
            # computation of the distance shoulder-hand
            shoulder_hand_dist = distance_via_angle(self.rower[i].upper_arm_R.length, 
                                                    self.rower[i].forearm_hand_R.length,
                                                    elbow_joint_angle)
            
            
            # computation of the hand position  
            hand_pos = Xmin_Point_intersection_circleXY_sphere(C_c=np.array([self.boat.oarlock_pin[i][0],
                                                                             self.boat.oarlock_pin[i][1],
                                                                             self.boat.oarlock_pin[i][2]+
                                                                             (self.oar_R[i].inboard+
                                                                              self.boat.oarlock_width/2
                                                                              -self.rower[i].hand_width/2)
                                                                             *math.sin(self.vertical_oar_angle[i])]),
                                                               r_c=(self.oar_R[i].inboard
                                                                   +self.boat.oarlock_width/2
                                                                   -self.rower[i].hand_width/2)*
                                                                    math.cos(self.vertical_oar_angle[i]),
                                                               C_s=shoulder_pos,
                                                               r_s=shoulder_hand_dist)
            
 
            hand_shoulder_circ_intersec=circle_intersection_2spheres(
                                        C1=hand_pos,
                                        C2=shoulder_pos,
                                        r1=self.rower[i].forearm_hand_R.length,
                                        r2=self.rower[i].upper_arm_R.length)
           
            
            if (hand_shoulder_circ_intersec==[]):
                # forearm_hand and upper_arm are aligned
                #print("pas intersection forearm_hand and upper_arm are aligned")
                elbow_pos=hand_pos+(shoulder_pos-hand_pos)/np.linalg.norm(shoulder_pos-hand_pos)*self.rower[i].forearm_hand_R.length
            else :
                
                shoulder_elbow_hand_n=np.cross(shoulder_pos-hand_pos,
                                               np.array([0.0,
                                                         math.sin(self.rower[i].shoulder_elbow_Zangle),
                                                         math.cos(self.rower[i].shoulder_elbow_Zangle)
                                                         ])
                                               )
                # shoulder_elbow_hand_n=np.array([0.0,
                #                                          math.sin(self.rower[i].shoulder_elbow_Zangle),
                #                                          math.cos(self.rower[i].shoulder_elbow_Zangle)
                #                                          ])
                     
                list_elbow_pos=circle_plane_intersection(hand_shoulder_circ_intersec["centre"],
                                                         hand_shoulder_circ_intersec["normal"],
                                                         hand_shoulder_circ_intersec["radius"],
                                                         shoulder_pos,
                                                         shoulder_elbow_hand_n)                             

                if (len(list_elbow_pos)==0):
                    #print("coude droit")                    
                    elbow_pos=hand_pos+(shoulder_pos-hand_pos)/np.linalg.norm(shoulder_pos-hand_pos)*self.rower[i].forearm_hand_R.length
                else :
                    #print("coude plie")
                    idx_max_y = np.argmax(list_elbow_pos[:, 1])
                    elbow_pos = list_elbow_pos[idx_max_y]     
                    

             # ARMS       
            self.rower[i].forearm_hand_R.end_points=(elbow_pos,hand_pos)
            self.rower[i].upper_arm_R.end_points=(shoulder_pos,elbow_pos)
            
            self.rower[i].forearm_hand_L.end_points=invert_y_component(self.rower[i].forearm_hand_R.end_points)
            self.rower[i].upper_arm_L.end_points=invert_y_component(self.rower[i].upper_arm_R.end_points)        
            
            
            
            # OAR
            self.oar_R[i].end_points=(self.oar_handle_pos(i),self.oar_blade_root_nodef_pos(i))
            self.oar_L[i].end_points=invert_y_component(self.oar_R[i].end_points)


    def shift_time_config(self):
        
        self.time_tq = self.time_tq
        self.time_tp = self.time_tc
        self.time_tc = self.time_tc + self.timestep_dtc


        
        for i in range(len(self.rower)):        
            
            for name, body in self.rower[i].iter_bodies() :
                
                body.pos_cg_Rb_tq = body.pos_cg_Rb_tp
                body.pos_cg_Rb_tp = body.pos_cg_Rb_tc  
                
                body.ang_rot_Rb_tq = body.ang_rot_Rb_tp
                body.ang_rot_Rb_tp = body.ang_rot_Rb_tc


        self.moment_of_inertia_Ob_y_tq = self.moment_of_inertia_Ob_y_tp
        self.moment_of_inertia_Ob_y_tp = self.moment_of_inertia_Ob_y_tc

        self.pos_cg_Rb_tq = self.pos_cg_Rb_tp
        self.pos_cg_Rb_tp = self.pos_cg_Rb_tc
        
        self.vel_cg_Rb_tq = self.vel_cg_Rb_tp
        self.vel_cg_Rb_tp = self.vel_cg_Rb_tc
        
        self.pos_Ob_tq = self.pos_Ob_tp
        self.pos_Ob_tp = self.pos_Ob_tc        

        self.vel_Ob_tq = self.vel_Ob_tp
        self.vel_Ob_tp = self.vel_Ob_tc        
         
        self.ang_rot_tq = self.ang_rot_tp
        self.ang_rot_tp = self.ang_rot_tc

        self.ang_vel_tq = self.ang_vel_tp
        self.ang_vel_tp = self.ang_vel_tc
      
        self.sum_I_GiSi_omega_i_b_tq = self.sum_I_GiSi_omega_i_b_tp
        self.sum_I_GiSi_omega_i_b_tp = self.sum_I_GiSi_omega_i_b_tc
          
        self.sum_Mi_ObGi_vect_velGi_Rb_tq = self.sum_Mi_ObGi_vect_velGi_Rb_tp
        self.sum_Mi_ObGi_vect_velGi_Rb_tp = self.sum_Mi_ObGi_vect_velGi_Rb_tc


    def update_tc_config(self):
        
        # Update of quantities relative to the BOR system
        # update of the center of mass        
        self.compute_center_of_mass()
        self.compute_inertia()
        
        self.moment_of_inertia_Ob_y_tc = self.moment_of_inertia_Ob_y
        
        self.pos_cg_Rb_tc = self.center_of_mass - self.pos_Ob_tc
        
        vel_cg_Rb_tc_Rb = compute_derivative(rotate_Y_axis(vector=self.pos_cg_Rb_tc,
                                                           angle=-self.ang_rot_tc),
                                             rotate_Y_axis(vector=self.pos_cg_Rb_tp,
                                                           angle=-self.ang_rot_tp),
                                             self.timestep_dtc,
                                             rotate_Y_axis(vector=self.pos_cg_Rb_tq,
                                                           angle=-self.ang_rot_tq),
                                             self.timestep_dtp,
                                             order=self.time_disc_order)
        
        self.vel_cg_Rb_tc = rotate_Y_axis(vector=np.array(vel_cg_Rb_tc_Rb),
                                          angle=self.ang_rot_tc)
        


        self.sum_Mi_ObGi_vect_velGi_Rb_tc=0.0
        self.sum_I_GiSi_omega_i_b_tc=0.0
         
        # Update of quantities relative to the bodies 
        
        # for self.sum_Mi_ObGi_vect_velGi_Rb_tc and self.sum_I_GiSi_omega_i_b_tc,
        # contribution from oars can be neglected (and contribution from boat is null)
        
        for i in range(len(self.rower)):        
            
            for name, body in self.rower[i].iter_bodies() :
                
                body.pos_cg_Rb_tc = body.center_of_mass - self.pos_Ob_tc
    
                body_vel_cg_Rb_tc_Rb = compute_derivative(rotate_Y_axis(vector=body.pos_cg_Rb_tc,
                                                                        angle=-self.ang_rot_tc),
                                                          rotate_Y_axis(vector=body.pos_cg_Rb_tp,
                                                                        angle=-self.ang_rot_tp),
                                                          self.timestep_dtc,
                                                          rotate_Y_axis(vector=body.pos_cg_Rb_tq,
                                                                        angle=-self.ang_rot_tq),
                                                          self.timestep_dtp,
                                                          order=self.time_disc_order)

                body_vel_cg_Rb_tc = rotate_Y_axis(vector=np.array(body_vel_cg_Rb_tc_Rb),
                                                  angle=self.ang_rot_tc)
                    
                body.ang_rot_Rb_tc = body.rotation_angle - self.ang_rot_tc

                body_ang_vel_Rb_tc = compute_derivative(body.ang_rot_Rb_tc,
                                                        body.ang_rot_Rb_tp,
                                                        self.timestep_dtc,
                                                        body.ang_rot_Rb_tq,
                                                        self.timestep_dtp,
                                                        order=self.time_disc_order)
                
                self.sum_Mi_ObGi_vect_velGi_Rb_tc = self.sum_Mi_ObGi_vect_velGi_Rb_tc \
                                                  + body.mass*(-body.pos_cg_Rb_tc[0]*body_vel_cg_Rb_tc[2]
                                                               +body.pos_cg_Rb_tc[2]*body_vel_cg_Rb_tc[0])

                self.sum_I_GiSi_omega_i_b_tc = self.sum_I_GiSi_omega_i_b_tc \
                                             + body.moment_of_inertia_y*body_ang_vel_Rb_tc
                
                
    def init_config(self):
        
        if (self.first_stroke) :
            
            # Update of quantities relative to the BOR system
            # update of the center of mass        
            self.compute_center_of_mass()
            self.compute_inertia()
            
            self.moment_of_inertia_Ob_y_tc = self.moment_of_inertia_Ob_y
            self.moment_of_inertia_Ob_y_tp = self.moment_of_inertia_Ob_y_tc
            self.moment_of_inertia_Ob_y_tq = self.moment_of_inertia_Ob_y_tp
            

            self.pos_Ob_tc = self.boat.Ob_R0
            self.pos_Ob_tp = self.pos_Ob_tc        
            self.pos_Ob_tq = self.pos_Ob_tp  
        
            self.pos_cg_Rb_tc = self.center_of_mass - self.pos_Ob_tc
            self.pos_cg_Rb_tp = self.pos_cg_Rb_tc
            self.pos_cg_Rb_tq = self.pos_cg_Rb_tp
        
            self.ang_rot_tp = self.ang_rot_tc
            self.ang_rot_tq = self.ang_rot_tp
            
            self.sum_I_GiSi_omega_i_b_tc = 0.0
            self.sum_I_GiSi_omega_i_b_tp = self.sum_I_GiSi_omega_i_b_tc
            self.sum_I_GiSi_omega_i_b_tq = self.sum_I_GiSi_omega_i_b_tp
            
            self.sum_Mi_ObGi_vect_velGi_Rb_tc = 0.0
            self.sum_Mi_ObGi_vect_velGi_Rb_tp = self.sum_Mi_ObGi_vect_velGi_Rb_tc
            self.sum_Mi_ObGi_vect_velGi_Rb_tq = self.sum_Mi_ObGi_vect_velGi_Rb_tp
            

            # Update of quantities relative to the bodies 
            for i in range(len(self.rower)):        
            
                for name, body in self.rower[i].iter_bodies() :
                
                    body.pos_cg_Rb_tc = body.center_of_mass - self.pos_Ob_tc
                    body.pos_cg_Rb_tp = body.pos_cg_Rb_tc
                    body.pos_cg_Rb_tq = body.pos_cg_Rb_tp
                   
                    body.ang_rot_Rb_tc = body.rotation_angle - self.ang_rot_tc
                    body.ang_rot_Rb_tp = body.ang_rot_Rb_tc
                    body.ang_rot_Rb_tq = body.ang_rot_Rb_tp
                    
            self.first_stroke = False
            
        else:
            
            # Reset of the X-position at X=0 at tp
            
            x_reinit=np.array([self.pos_Ob_tp[0],0.0,0.0])

            self.pos_Ob_tc = self.pos_Ob_tc - x_reinit
            self.pos_Ob_tp = self.pos_Ob_tp - x_reinit         
            self.pos_Ob_tq = self.pos_Ob_tq - x_reinit
                                                   
            self.pos_cg_Rb_tc = self.pos_cg_Rb_tc - x_reinit
            self.pos_cg_Rb_tp = self.pos_cg_Rb_tp - x_reinit            
            self.pos_cg_Rb_tq = self.pos_cg_Rb_tq - x_reinit
            
            for i in range(len(self.rower)):        
            
                for name, body in self.rower[i].iter_bodies() :
                
                    body.pos_cg_Rb_tc = body.pos_cg_Rb_tc - x_reinit

                    body.pos_cg_Rb_tp = body.pos_cg_Rb_tp - x_reinit
                
                    body.pos_cg_Rb_tq = body.pos_cg_Rb_tq - x_reinit         
            
    
    def solv_Newton_law_one_stroke(self,save):
        
        data_csv=[]  
        segments_GUI=[]
        # Use of a constant time step
        self.timestep_dtd = self.rower[0].t_stroke/self.nb_dt_stroke        
        self.timestep_dtc = self.rower[0].t_stroke/self.nb_dt_stroke
        self.timestep_dtp = self.rower[0].t_stroke/self.nb_dt_stroke      
        
        self.time_tp = 0.0        
        self.time_tc = self.timestep_dtc    
        self.time_tq = -self.timestep_dtp

        self.init_config()


        vel_moy = 0.0
        
  
        for itt in range(self.nb_dt_stroke):
        #for _ in range(self.nb_dt_stroke):     
        #for _ in range(30): 
            

            # convergence loop
            for it in range(10):
                
                # Prediction
                if (it == 0) :
                    self.pos_Ob_tc= self.pos_Ob_tp \
                                    + np.array(self.vel_Ob_tp) \
                                    * self.timestep_dtc
                                    
                    self.boat.Ob_R0 = self.pos_Ob_tc
                    self.ang_rot_tc = self.ang_rot_tp \
                                    + self.ang_vel_tp \
                                    * self.timestep_dtc
                    self.boat.rotation_angle = self.ang_rot_tc               
                    self.ang_vel_tc = self.ang_vel_tp \
                                    + self.ang_acc_tc \
                                    * self.timestep_dtc
                
                
                self.update_rowers_pos()
              
                self.update_tc_config()

                omega_1_0 = self.ang_vel_tc

                dObG_dt= compute_derivative(self.pos_cg_Rb_tc,
                                            self.pos_cg_Rb_tp,
                                            self.timestep_dtc,
                                            self.pos_cg_Rb_tq,
                                            self.timestep_dtp,
                                            order=self.time_disc_order) \
          
                sres_mass = compute_derivative(self.vel_cg_Rb_tc,
                                               self.vel_cg_Rb_tp,
                                               self.timestep_dtc,
                                               self.vel_cg_Rb_tq,
                                               self.timestep_dtp,
                                               order=self.time_disc_order) \
                          + np.array([omega_1_0*dObG_dt[2],
                                      0.0,
                                     -omega_1_0*dObG_dt[0]])
                                                   
    
                smom =  compute_derivative(self.moment_of_inertia_Ob_y_tc,
                                           self.moment_of_inertia_Ob_y_tp,
                                           self.timestep_dtc,
                                           self.moment_of_inertia_Ob_y_tq,
                                           self.timestep_dtp,
                                           order=self.time_disc_order) \
                        * float(omega_1_0) \
                        + compute_derivative(self.sum_Mi_ObGi_vect_velGi_Rb_tc,
                                             self.sum_Mi_ObGi_vect_velGi_Rb_tp,
                                             self.timestep_dtc,
                                             self.sum_Mi_ObGi_vect_velGi_Rb_tq,
                                             self.timestep_dtp,
                                             order=self.time_disc_order) \
                        + compute_derivative(self.sum_I_GiSi_omega_i_b_tc,
                                             self.sum_I_GiSi_omega_i_b_tp,
                                             self.timestep_dtc,
                                             self.sum_I_GiSi_omega_i_b_tq,
                                             self.timestep_dtp,
                                             order=self.time_disc_order)
                 
               
                # Buiding the 3x3 system for the Newton's law
                A11 = np.eye(2)
                A12 = np.array([[self.pos_cg_Rb_tc[2]], [-self.pos_cg_Rb_tc[0]]])
                #A12 = np.array([[0.0], [0.0]])
                A22 = np.array([self.moment_of_inertia_Ob_y_tc/self.mass ]) 
                    
            
                mat_A = np.block([[A11, A12], [A12.T, A22]])

                b = np.array([-sres_mass[0],
                              -sres_mass[2],
                              -smom/self.mass])


                acc=np.array([self.acc_Ob_tc[0],self.acc_Ob_tc[2],self.ang_acc_tc])

                if (np.linalg.norm(np.dot(mat_A,acc)-b) < 1e-6):
                    break
            
                acc= np.linalg.solve(mat_A,b)

                self.acc_Ob_tc=np.array([acc[0],0.,acc[1]])
                self.ang_acc_tc=acc[2]
    
                                                     
            
                self.vel_Ob_tc = compute_integral(self.acc_Ob_tc,
                                                  self.vel_Ob_tp,
                                                  self.timestep_dtc,
                                                  self.vel_Ob_tq,
                                                  self.timestep_dtp,
                                                  order=self.time_disc_order)
        
                self.pos_Ob_tc = compute_integral(self.vel_Ob_tc,
                                                  self.pos_Ob_tp,
                                                  self.timestep_dtc,
                                                  self.pos_Ob_tq,
                                                  self.timestep_dtp,
                                                  order=self.time_disc_order)                                              
                  
        
                self.ang_vel_tc = compute_integral(self.ang_acc_tc,
                                                   self.ang_vel_tp,
                                                   self.timestep_dtc,
                                                   self.ang_vel_tq,
                                                   self.timestep_dtp,
                                                   order=self.time_disc_order)
            
                self.ang_rot_tc = compute_integral(self.ang_vel_tc,
                                                   self.ang_rot_tp,
                                                   self.timestep_dtc,
                                                   self.ang_rot_tq,
                                                   self.timestep_dtp,
                                                   order=self.time_disc_order)
                # Update position/orientation of the boat
                self.boat.Ob_R0 = self.pos_Ob_tc
                self.boat.rotation_angle = self.ang_rot_tc

        
            vel_moy += (self.vel_Ob_tc[0]+self.vel_Ob_tp[0])/2.0



            if (save) :
                segs_t = self.get_segments_dict()
                segments_GUI.append(segs_t)             
                data_csv.append({
               "time": self.time_tc,
               "X_CG":self.center_of_mass[0],
               "Z_CG":self.center_of_mass[2],
               "AccRot": self.ang_acc_tc,
               "VelRot": self.ang_vel_tc,
               "angle_boat": self.ang_rot_tc,
                 })
            
            self.shift_time_config()
   
           
            vel_moy = vel_moy / float(self.nb_dt_stroke)
            with open("data.csv", "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=["time","X_CG", "Z_CG","AccRot","VelRot","angle_boat"])
                writer.writeheader()
                writer.writerows(data_csv)      
                
        return vel_moy,segments_GUI
    
    
    
    def get_segments_dict(self):
        """
        Return a dict of 3D segments at time t.
        Each segment = [[x1, y1, z1], [x2, y2, z2]].
        Number of segments can vary with time.
        """        
        for i in range(len(self.rower)):   
            segments_dict = {}
            segments_dict["leg_R"]=self.rower[i].leg_R.end_points
            segments_dict["leg_L"]=self.rower[i].leg_L.end_points
            segments_dict["thigh_L"]=self.rower[i].thigh_L.end_points
            segments_dict["thigh_R"]=self.rower[i].thigh_R.end_points       
            segments_dict["foot_L"]=self.rower[i].foot_L.end_points
            segments_dict["foot_R"]=self.rower[i].foot_R.end_points
            segments_dict["pelvis"]=self.rower[i].pelvis.end_points 
            segments_dict["abdomen"]=self.rower[i].abdomen.end_points
            segments_dict["thorax"]=self.rower[i].thorax.end_points
            segments_dict["upper_arm_R"]=self.rower[i].upper_arm_R.end_points
            segments_dict["upper_arm_L"]=self.rower[i].upper_arm_L.end_points
            segments_dict["forearm_hand_R"]=self.rower[i].forearm_hand_R.end_points
            segments_dict["forearm_hand_L"]=self.rower[i].forearm_hand_L.end_points
            segments_dict["neck_head"]=self.rower[i].neck_head.end_points
            segments_dict["oar_R"]=self.oar_R[i].end_points   
            segments_dict["oar_L"]=self.oar_L[i].end_points     
            segments_dict["blade_R"]=(self.oar_blade_root_def_pos(i,0.),self.oar_blade_center_def_pos(i,0.))
            segments_dict["blade_L"]=invert_y_component(segments_dict["blade_R"])
            segments_dict["CoG"]=(self.rower[i].center_of_mass-[0.,0.1,0.],self.rower[i].center_of_mass+[0.,0.1,0.])
            
        segments_dict["boat"]=(self.boat.Ob_R0-rotate_Y_axis(vector=np.array([1.0,0.0,0.0]),angle=self.boat.rotation_angle),
                               self.boat.Ob_R0+rotate_Y_axis(vector=np.array([1.0,0.0,0.0]),angle=self.boat.rotation_angle))
        segments_dict["CoG_BOR"]=(self.center_of_mass-[0.,0.1,0.],self.center_of_mass+[0.,0.1,0.])
        return segments_dict
