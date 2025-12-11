"""

body_rower.py module: define the class Body and the class Rower

"""

from dataclasses import dataclass, field
import numpy as np
from  utils.yml_check import build_object_with_type_validation
import math
from utils.misc import rotate_Y_axis
from functools import cached_property

@dataclass
class Body:

    """

    A body is a physical body used to define a rigid body.

    :Author: AL

    :Attributes:
        • **name** *(string)* - name of the body.
        • **Ob_R0** *(point)* - Reference point of the body 
        • **mass** *(float)* - mass of the body.
        • **center_of_mass** *(point)* - center of gravity of the body (= center of mass)
        • **moment_of_inertia_y** *(float)* - moment of inertia about the y-axis
        • **rotation_angle** *(float)* - angle of the body with respect to the X-axis

    """ 
        
    name: str = "Unknown"  
    length: float = 0.0 
    mass: float = 0.0
    moment_of_inertia_y: float = 0.0
    
    
    end_points: np.ndarray = field(default_factory=lambda: np.array([[0.0,0.0,0.0],[0.0, 0.0, 0.0]]))   # coordinates [x0, y0, z0],[x1,y1,z1]
    
    _center_of_mass: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))   # coordinates [x, y, z]
    
    # vector ObCG (=pos_cg_Rb), CG velocity of the center of mass
    # of the body with respect to the boat frame of reference Rb
    # at tp, tp and tq time configuration, expressed in R0 
    # WARNING: all these vectors are expressed in R0 frame !
    pos_cg_Rb_tc: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))   # coordinates [x, y, z] 
    pos_cg_Rb_tp: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))   # coordinates [x, y, z]
    pos_cg_Rb_tq: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))   # coordinates [x, y, z]
    vel_cg_Rb_tc: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))   # coordinates [x, y, z] 


    
    # rotation angle in the current configuration with respect to R0
    _rotation_angle: float = 0.0   
    
    # angle of rotation, angular velocity and angular acceleration of the body with respect to the boat frame of reference Rb
    # at tp, tp and tq time configuration
    ang_rot_Rb_tc : float = 0.0
    ang_rot_Rb_tp : float = 0.0 
    ang_rot_Rb_tq : float = 0.0     

    
    x_cg_l: float = 0.0
    mass_m: float = 0.0
    rgyr_l: float = 0.0
    
    @property
    def rotation_angle(self):
        _rotation_angle=-np.arctan2(self.end_points[1][2]-self.end_points[0][2],self.end_points[1][0]-self.end_points[0][0])
        return _rotation_angle

        
    @property
    def center_of_mass(self):
        _center_of_mass=self.end_points[0]+self.x_cg_l*(self.end_points[1]-self.end_points[0])
        return _center_of_mass
    
@dataclass
class Boat(Body):
    
    """    
    A boat is a body with additional attributes
    """  
    
    sliding_seat_z: float = 0.0
    sliding_seat_dz: float = 0.0

    _z_cg: float = 0.0 # height of the center of mass from the bottom of the hull (i.e reference point)
    
    
    oarlock_length: float = 0.045 # distance between the center of the sleeve and the oarlock_pin
    oarlock_width: float = 0.03
   
    _oarlock_pin_Rb: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))
    _oarlock_pin: np.ndarray = field(init=False)
    
    _foot_stretcher_Rb: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0])) # x => stretcher angle, 
                                                                                             # y => defined the distance of the heel along y with the center of the boat
                                                                                             # z => warning defined as a distance heel - top of the seat !
                                                                                             
    _heel_foot_stretcher_Rb: np.ndarray = field(init=False) # coordinates of the heel foot stretcher in the initial configuration                                                             
    _heel_foot_stretcher: np.ndarray = field(init=False) # coordinates of the heel in the current configuration
    
    hydrostatic_database: str = None
    
    
    _Ob_R0: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))

    
    def __post_init__(self):
        # initialise _oarlock_pin from _Ob_R0
        self._oarlock_pin = np.empty_like(self._oarlock_pin_Rb)
        for i in  range(self._oarlock_pin_Rb.shape[0]):
            self._oarlock_pin[i-1] = self._oarlock_pin_Rb[i-1] + self._Ob_R0
            
        self._heel_foot_stretcher_Rb=  np.empty_like(self._foot_stretcher_Rb)
        self._heel_foot_stretcher= np.empty_like(self._foot_stretcher_Rb)
        self.foot_stretcher_angle_Rb = np.zeros(self._foot_stretcher_Rb.shape[0], dtype=float)
        for i in  range(self._foot_stretcher_Rb.shape[0]):
            self._heel_foot_stretcher_Rb[i-1] = self._foot_stretcher_Rb[i-1]-[0.,0,self.sliding_seat_z]
            self._heel_foot_stretcher[i-1] = self._foot_stretcher_Rb[i-1]-[0.,0,self.sliding_seat_z]
            self.foot_stretcher_angle_Rb[i-1]= np.deg2rad(self._foot_stretcher_Rb[i-1][0])


    @property
    def rotation_angle(self):
        return self._rotation_angle
    @rotation_angle.setter
    def rotation_angle(self, value):
        self._rotation_angle = float(value)
    
        
    # The reference point  Ob_R0 (origin of the boat frame of reference) is defined at the bottom of the boat. 
    # It should correspond longitudinally at the position of the center of mass of the boat.
    # It should be not to far from the middle of the boat.
    @property
    def Ob_R0(self):
        return self._Ob_R0
    
    @Ob_R0.setter
    def Ob_R0(self,value):
        self._Ob_R0= np.array(value, dtype=float)
            
    @property
    def oarlock_pin(self):
        for i in  range(self._oarlock_pin_Rb.shape[0]):
            self._oarlock_pin[i-1]=self.Ob_R0+rotate_Y_axis(self._oarlock_pin_Rb[i-1],self.rotation_angle)
        return self._oarlock_pin
    
    @property
    def heel_foot_stretcher(self):
        for i in  range(self._foot_stretcher_Rb.shape[0]):            
            self._heel_foot_stretcher[i-1]=self.Ob_R0+rotate_Y_axis(self._heel_foot_stretcher_Rb[i-1],self.rotation_angle)
        return self._heel_foot_stretcher
            
    # Specific definition of center_of_mass for the Boat class (which inherites from Body class)
    # longitudinal center_of_mass is considered located at the middle of the boat, i.e.
    # at the longitudinal position of the reference point
    # in real life, if reference point is defined as the position of the longitudinal center of mass instead of the middle of the boat, it is ok
    @property
    def center_of_mass(self):
        _center_of_mass=self.Ob_R0+rotate_Y_axis(np.array([0.,0.,self._z_cg]),self.rotation_angle)
        return _center_of_mass
        
    
    

    @classmethod
    def create_from_data(cls, key_level0: str, data: dict):
    #     """
    #     Creates a boat using data extracted from a yaml file.
    #     """

        Boat=build_object_with_type_validation(yaml_data=data,
                                              root_key=key_level0,
                                              target_class=cls,
                                              fixed_schema={"name": str,
                                                            "length": float,
                                                            "mass": float,
                                                            "inertia_y": float,
                                                            "cg_z":float,
                                                            "sliding_seat_z": float,
                                                            "sliding_seat_dz": float,
                                                            "oarlock_length": float,
                                                            "oarlock_width": float,
                                                            "hydrostatic_database": str
                                                            },
                                              fixed_mapping={"name":"name",
                                                             "length":"length",
                                                             "mass":"mass",
                                                             "inertia_y":"moment_of_inertia_y",
                                                             "cg_z":"_z_cg",
                                                             "sliding_seat_z":"sliding_seat_z",
                                                             "sliding_seat_dz":"sliding_seat_dz",
                                                             "oarlock_length":"oarlock_length",
                                                             "oarlock_width":"oarlock_width",
                                                             "hydrostatic_database":"hydrostatic_database"},
                                              dynamic_groups=[{"path": None,"prefix": "oarlock_pin_","fields":{"x": float,"y":float,"z":float},"attr_name": "_oarlock_pin_Rb"},
                                                              {"prefix":"foot_stretcher_", "fields":{"angle":float,"y_heel":float,"z_heel2top_of_the_seat":float}, "attr_name": "_foot_stretcher_Rb"}
                                                              ],
                                              segment_groups=[],
                                             )

        return Boat
   
@dataclass
class Oar(Body):
    
    """    
    An oar is a body with additional attributes
    """     
    
    inboard: float = 0.0
    outboard: float = 0.0
    d_oarlock_cg: float = 0.0
    blade_length: float = 0.0   
    blade_surface: float = 0.0
    shaft_blade_angle: float = 0.0 # \gamma (Barre2010.pdf)
    shaft_linear_stiffness: float = 0.0
    shaft_angular_stiffness: float = 0.0
    effective_outboard: float = 0.0 # Le (Barre2010.pdf)


    # Specific definition of x_cg_l for the Oar class (computed from input)
    # x_cg_l is defined using the direction handle --> tip blade
    @cached_property
    def x_cg_l(self):
        _x_cg_l = (self.inboard+self.d_oarlock_cg)/self.length
        return _x_cg_l
    
    @classmethod
    def create_from_data(cls, key_level0: str, data: dict):
        
        """
        Creates a oar using data extracted from a yaml file.
        """        
        
        Oar=build_object_with_type_validation(yaml_data=data,
                                              root_key=key_level0,
                                              target_class=cls,
                                              fixed_schema={"name": str,
                                                            "mass": float,
                                                            "length": float,
                                                            "d_oarlock_cg": float,
                                                            "inboard":float,
                                                            "blade:length":float,
                                                            "blade:surface":float,
                                                            "blade:shaft_angle":float,
                                                            "shaft:linear_stiffness":float,
                                                            "shaft:angular_stiffness":float},
                                              fixed_mapping={"name":"name",
                                                             "mass":"mass",
                                                             "length":"length",
                                                             "d_oarlock_cg":"d_oarlock_cg",
                                                             "inboard":"inboard",
                                                             "blade:length":"blade_length",
                                                             "blade:surface":"blade_surface",
                                                             "blade:shaft_angle":"shaft_blade_angle",
                                                             "shaft:linear_stiffness":"shaft_linear_stiffness",
                                                             "shaft:angular_stiffness":"shaft_angular_stiffness",
                                                             },
                                              dynamic_groups=[],
                                              segment_groups=[],
                                             )

        Oar.effective_outboard=Oar.length-Oar.blade_length/2.0
        Oar.shaft_blade_angle=np.deg2rad(Oar.shaft_blade_angle)
        
        return Oar
            
   
@dataclass
class Rower:
    
    """
    
    A rower  is a composed of these different limbs, defined as Body instances.

    :Author: AL

    :Attributes:
        • **name** *(string)* - name of the rower.
        • **foot** *(Body)* 
        • **leg** *(Body)*     
    
    """   
    
    #yaml_file: str
     
    name: str
    mass: float
    height: float

    # rower style
    a_sig_legs: float = 0.0
    k_drive_legs: float = 0.0
    k_recovery_legs: float = 0.0

    a_sig_trunk: float = 0.0
    k_drive_trunk: float = 0.0
    k_recovery_trunk: float = 0.0
    
    a_sig_arms: float = 0.0
    k_drive_arms: float = 0.0
    k_recovery_arms: float = 0.0
    
    leg_catch_Zangle: float = 0.0

    
    trunk_catch_Zangle: float = 0.0    
    trunk_release_Zangle: float = 0.0
    
    trunk_catch_hip_shoulder_pelvis_angle: float = 0.0    
    trunk_release_hip_shoulder_pelvis_angle: float = 0.0
    trunk_catch_abdomen_thorax_angle: float = 0.0    
    trunk_release_abdomen_thorax_angle: float = 0.0    

    knee_joint_catch_angle: float = 0.0
    knee_joint_release_angle: float = math.pi
    
    elbow_joint_catch_angle: float = math.pi
    elbow_joint_release_angle: float = 0.0


    


    # rower settings
    release_handle_handle_distance: float = 0.0
    release_handle_trunk_distance: float = 0.0


    foot_L: Body= field(default_factory=Body)
    foot_R: Body= field(default_factory=Body)
   
    leg_L: Body= field(default_factory=Body)
    leg_R: Body= field(default_factory=Body)    
    
    thigh_L: Body= field(default_factory=Body)
    thigh_R: Body= field(default_factory=Body)    
    
    # Trunk:
    pelvis: Body= field(default_factory=Body)
    abdomen: Body= field(default_factory=Body)
    thorax: Body= field(default_factory=Body)
    
    neck_head: Body= field(default_factory=Body)
    
    upper_arm_L: Body= field(default_factory=Body)
    upper_arm_R: Body= field(default_factory=Body)   
    
    forearm_hand_L: Body= field(default_factory=Body)
    forearm_hand_R: Body= field(default_factory=Body)
    

    # additional anthrompometric parameters

    hand_width: float = 0.0
    wrist2handle_dist: float = 0.0
    shoulder2shoulder_dist: float = 0.0
    hip2hip_dist: float = 0.0
    seat2hip_dist: float = 0.0
    hip_at_catch: field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))
    #  
    
    
    # warning : ankle height = foot length 
    heel2ankle_ankle_height_ratio: float= 0.75 # = distance heel-ankle  along the foot direction / ankle height,  considered as a fixed parameter
    foot_size_ratio: float=3.0 # = foot size/ ankle height, considered as a fixed parameter 
    shoulder_elbow_Zangle: float= np.deg2rad(-30.)

    hip_at_catch: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))
    hip_at_release: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))
    
    # common properties of the rowers
    stroke_rate: float = 30.
    drive2recovery_ratio: float = 0.666
    t_release_t_stroke_ratio: float = 0.4
    t_stroke: float = 2.

    
    
    @classmethod
    def create_from_data_and_file(cls, data: dict):
        
        """
        Creates a rower using data extracted from yaml files.
        """        
          
        Rower=build_object_with_type_validation(yaml_data=data,
                                                root_key=None,
                                                target_class=cls,
                                                fixed_schema={"rower_info:name": str,
                                                              "rower_info:mass": float,
                                                              "rower_info:height": float,
                                                              "rower_info:hand_width": float,
                                                              "rower_info:wrist2handle_length": float,
                                                              "rower_info:shoulder2shoulder_ratio": float,
                                                              "rower_info:hip2hip_ratio": float,
                                                              "rower_info:seat2hip_ratio": float},
                                                fixed_mapping={"rower_info:name":"name",
                                                               "rower_info:mass":"mass",
                                                               "rower_info:height":"height",
                                                               "rower_info:hand_width":"hand_width",
                                                               "rower_info:wrist2handle_length":"wrist2handle_dist",
                                                               "rower_info:shoulder2shoulder_ratio":"shoulder2shoulder_dist",
                                                               "rower_info:hip2hip_ratio":"hip2hip_dist",
                                                               "rower_info:seat2hip_ratio":"seat2hip_dist"
                                                               },
                                                dynamic_groups=[],
                                                segment_groups=[{"path": "rower_segment_info",
                                                                 "class":Body,
                                                                 "fields":{"length": ("length", float),
                                                                           "mass": ("mass_m", float),
                                                                           "cg": ("x_cg_l", float),
                                                                           "rgyr": ("rgyr_l", float)},
                                                                 "attr_mapping":{"foot":["foot_L","foot_R"],
                                                                                 "leg":["leg_L","leg_R"],
                                                                                 "thigh":["thigh_L","thigh_R"],
                                                                                 "pelvis":"pelvis",
                                                                                 "abdomen":"abdomen",
                                                                                 "thorax":"thorax",
                                                                                 "neck_head":"neck_head",
                                                                                 "upper_arm":["upper_arm_L","upper_arm_R"],
                                                                                 "forearm_hand":["forearm_hand_L","forearm_hand_R"]}}]
                                             )
                                                
        Rower.shoulder2shoulder_dist=Rower.shoulder2shoulder_dist*Rower.height
        Rower.hip2hip_dist=Rower.hip2hip_dist*Rower.height
        Rower.seat2hip_dist=Rower.seat2hip_dist*Rower.height
        for name, body in Rower.iter_bodies() :
            body.length=body.length*Rower.height
            body.mass=body.mass_m*Rower.mass
            body.moment_of_inertia_y=body.mass*(body.rgyr_l*body.length)**2
            #print(name,":",body.length,body.mass,body.moment_of_inertia_y)

        return Rower     

    def iter_bodies(self):
        """Yield all attributes of self that are instances of Body."""
        for name, value in vars(self).items():
            if isinstance(value, Body):
                yield name, value
                
    @property            
    def center_of_mass(self):
        """Return center of mass of all Body parts for the Rower."""
        return np.array(sum(body.mass_m*body.center_of_mass
                             for _, body in self.iter_bodies())
                             )

    @property            
    def inertia_cg_y(self):
        """Return the Y-axis inertia at the rower center of mass of all Body parts for the Rower."""
        cg_rower=self.center_of_mass
        _inertia_cg_y=0.0
        for _, body in self.iter_bodies() :
            _inertia_cg_y = _inertia_cg_y \
                          + body.moment_of_inertia_y  \
                          + body.mass*( np.dot( cg_rower
                                              - np.array([body.center_of_mass[0],
                                                          0.0,
                                                          body.center_of_mass[2]]),
                                                cg_rower
                                              - np.array([body.center_of_mass[0],
                                                          0.0,
                                                          body.center_of_mass[2]])                                                        
                                              )
                                      )
                                      
        return _inertia_cg_y