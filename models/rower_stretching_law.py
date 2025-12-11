import numpy as np
import math

def smoothstep_0_1_0(a_sig,x): 
    return 1/2-1/2*( np.cos( (a_sig*x**3-3/2*a_sig*x**2+(1+1/2*a_sig)*x) * (2*math.pi) ) )

def smoothstep_1_0_1(a_sig,x): 
    return 1/2+1/2*( np.cos( (a_sig*x**3-3/2*a_sig*x**2+(1+1/2*a_sig)*x) * (2*math.pi) ) )

def stretch_law_1_0_1(t,t_inv,a_sig,k_drive,k_recovery):

# _pos : -> faster evolution at the beginning
# _neg : -> slower evolution at the beginning

    t_def_drive_pos =  ( 1- (1-t/t_inv)**k_drive ) / 2
     
    t_def_drive_neg =  (t/t_inv)**(abs(k_drive))/2
      
    t_def_recovery_pos =  ( 1- (1-(t-t_inv)/(1-t_inv))**k_recovery ) / 2 + 0.5
    
    t_def_recovery_neg =  ( ((t-t_inv)/(1-t_inv))**(abs(k_recovery)) ) / 2 + 0.5 
    
    conditions = [ (0 <= t) & (t< t_inv) & (k_drive<0.) , (0 <= t) & (t< t_inv) & (k_drive>=0.) , 
                   (t>= t_inv) & (t<=1) & (k_recovery<0.) , (t>= t_inv) & (t<=1) & (k_recovery>=0.) ]
    
    fonctions = [ smoothstep_1_0_1(a_sig,t_def_drive_neg), smoothstep_1_0_1(a_sig,t_def_drive_pos),  smoothstep_1_0_1(a_sig,t_def_recovery_neg), smoothstep_1_0_1(a_sig,t_def_recovery_pos)  ]
    
    return np.real_if_close(np.select(conditions,fonctions , default=np.nan),tol=1e-9)


def stretch_law_0_1_0(t,t_inv,a_sig,k_drive,k_recovery):

# _pos : -> faster evolution at the beginning
# _neg : -> slower evolution at the beginning

    t_def_drive_pos =  ( 1- (1-t/t_inv)**(k_drive+1) ) / 2
     
    t_def_drive_neg =  (t/t_inv)**(abs(k_drive-1))/2
      
    t_def_recovery_pos =  ( 1- (1-(t-t_inv)/(1-t_inv))**(k_recovery+1) ) / 2 + 0.5
    
    t_def_recovery_neg =  ( ((t-t_inv)/(1-t_inv))**(abs(k_recovery-1)) ) / 2 + 0.5  
     
    conditions = [ (0 <= t) & (t< t_inv) & (k_drive<0.) , (0 <= t) & (t< t_inv) & (k_drive>=0.) , 
                   (t>= t_inv) & (t<=1) & (k_recovery<0.) , (t>= t_inv) & (t<=1) & (k_recovery>=0.) ]

    fonctions = [ smoothstep_0_1_0(a_sig,t_def_drive_neg), smoothstep_0_1_0(a_sig,t_def_drive_pos),  smoothstep_0_1_0(a_sig,t_def_recovery_neg), smoothstep_0_1_0(a_sig,t_def_recovery_pos)  ]
    
    # fonctions = [ smoothstep_0_1_0(smoothstep_0_1_0(t_def_drive_neg)), smoothstep_0_1_0(smoothstep_0_1_0(t_def_drive_pos)),  smoothstep_0_1_0(smoothstep_0_1_0(t_def_recovery_neg)), smoothstep_0_1_0(smoothstep_0_1_0(t_def_recovery_pos)  ]
    
    return np.real_if_close(np.select(conditions,fonctions , default=np.nan),tol=1e-9)
