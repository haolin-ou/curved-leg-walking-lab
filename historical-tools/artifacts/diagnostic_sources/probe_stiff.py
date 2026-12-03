import numpy as np
import verify_walking as v
Base=v.WalkingSimulation
class Stiff(Base):
 def __init__(self):
  super().__init__()
  for i,n in enumerate(self.names):
   if n.startswith(('hip','knee','ankle')):
    self.model.actuator_gainprm[i,0]*=2
    self.model.actuator_biasprm[i,1]*=2
    self.model.actuator_biasprm[i,2]*=1.414
v.WalkingSimulation=Stiff
r=v.trial('stiff',32,(.25,0,0))
