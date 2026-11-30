from pathlib import Path
import json,unittest
import numpy as np
import mujoco
from runtime import WalkingSimulation,P
class WalkingStructureTests(unittest.TestCase):
 def test_exported_blender_frames_and_axes_match(self):
  s=WalkingSimulation();src=json.loads((P/'model/blender_export.json').read_text(encoding='utf-8'));sample=src['poses'][0]
  s.data.qpos[:3]=sample['root_position'];s.data.qpos[3:7]=sample['root_quaternion'];mujoco.mj_forward(s.model,s.data)
  self.assertEqual(s.model.nu,14)
  for b in src['bodies']:
   np.testing.assert_allclose(s.data.xpos[s.model.body(b['name']).id],sample['joint_world_positions'][b['name']],atol=2e-6)
   if b['parent']:np.testing.assert_allclose(s.model.joint(b['name']).axis,b['axis'],atol=1e-7)
 def test_each_foot_can_move_in_three_directions(self):
  s=WalkingSimulation()
  for side,b in s.foot_ids.items():
   jp=np.zeros((3,s.model.nv));jr=np.zeros_like(jp);mujoco.mj_jacBody(s.model,s.data,jp,jr,b)
   cols=[s.model.joint(n+'_'+side).dofadr[0] for n in ['hip_roll','hip','knee','ankle','ankle_roll']]
   self.assertEqual(np.linalg.matrix_rank(jp[:,cols],tol=1e-8),3)
 def test_lateral_transfer_keeps_both_soles_level(self):
  s=WalkingSimulation();feet={k:s.data.xpos[b].copy() for k,b in s.foot_ids.items()}
  for y in [-.035,.035]:
   s.solve([.010,y],feet)
   for side,b in s.foot_ids.items():
    np.testing.assert_allclose(s.plan.xpos[b],feet[side],atol=2e-6)
    np.testing.assert_allclose(s.plan.xmat[b].reshape(3,3)[2],[0,0,1],atol=2e-6)
 def test_no_hidden_support_and_bounded_motor_forces(self):
  s=WalkingSimulation();m=s.model
  self.assertEqual(m.neq,0);self.assertEqual(sum(m.jnt_type==mujoco.mjtJoint.mjJNT_FREE),1)
  self.assertTrue(np.all(m.actuator_forcelimited));self.assertLessEqual(float(abs(m.actuator_forcerange).max()),.96)
  self.assertAlmostEqual(float(m.body_mass.sum()),.869)
  m.actuator_gainprm[:]=0;m.actuator_biasprm[:]=0;s.data.qpos[2]=.5;mujoco.mj_forward(m,s.data)
  for _ in range(100):mujoco.mj_step(m,s.data)
  self.assertLess(float(s.data.qpos[2]),.48)
  self.assertEqual(np.count_nonzero(s.data.xfrc_applied)+np.count_nonzero(s.data.qfrc_applied),0)
if __name__=='__main__':unittest.main(verbosity=2)
