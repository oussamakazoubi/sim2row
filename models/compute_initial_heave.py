import pandas as pd
from scipy import interpolate
from constants import GRAVITY

def compute_initial_heave(hydrostatic_database_file,mass):
   # Reading the file
   data = pd.read_csv(hydrostatic_database_file)
   # Known values for pitch=0
   extract_pitch0 = data[(data["pitch"]==0.0)]
   #print(extract_pitch0)
                          
   heave_fn_Fz = interpolate.interp1d(extract_pitch0["Hydrostatic resultant /z"],extract_pitch0["heave"], kind='linear')  
   
   initial_heave=heave_fn_Fz(mass*GRAVITY)
   
   print("- Initial heave:",initial_heave)
   
   return initial_heave
   
    
