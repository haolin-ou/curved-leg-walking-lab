"""Acceptance checks for the genuine Blender-to-MuJoCo transfer."""
from pathlib import Path
import json, unittest
import numpy as np
import mujoco
HERE=Path(__file__).resolve().parent
SCENE=HERE/'model/scene.xml'
class IntegrationTests(unittest.TestCase):
 def load(self):
  self.assertTrue(SCENE.is_file(),'Blender robot has not been integrated into MuJoCo yet')
  m=mujoco.MjModel.from_xml_string(SCENE.read_text(encoding='utf-8'),assets={'assets/'+p.name:p.read_bytes() for p in (SCENE.parent/'assets').glob('*.obj')});return m,mujoco.MjData(m)
 def test_physics_root_and_actuators(self):
  m,d=self.load()
  self.assertEqual(m.nu,10)
  self.assertEqual(sum(m.jnt_type==mujoco.mjtJoint.mjJNT_FREE),1)
  self.assertEqual(m.neq,0)
  self.assertTrue(np.all(m.actuator_forcelimited))
  self.assertTrue(np.all(m.body_mass[1:]>0))
  self.assertTrue(np.all(m.body_inertia[1:]>0))
 def test_joint_locations_match_blender(self):
  m,d=self.load();source=json.loads((HERE/'model/blender_export.json').read_text(encoding='utf-8'))
  for sample in source['poses']:
   mujoco.mj_resetData(m,d)
   d.qpos[:3]=sample['root_position'];d.qpos[3:7]=sample['root_quaternion']
   for name,angle in sample['joint_angles'].items():d.qpos[m.joint(name).qposadr]=angle
   mujoco.mj_forward(m,d)
   for name,expected in sample['joint_world_positions'].items():
    np.testing.assert_allclose(d.xpos[m.body(name).id],expected,atol=2e-6,err_msg=f"{sample['frame']} {name}")
 def test_collision_and_source_meshes_exist(self):
  m,d=self.load()
  self.assertGreater(sum(m.geom_group==3),20)
  self.assertGreater(sum((m.geom_contype>0)&(m.geom_bodyid>0)),20)
  self.assertGreater(sum(m.geom_group==1),0)
  self.assertGreater(sum(m.geom_group==2),0)
 def test_gravity_is_not_a_pose_animation(self):
  m,d=self.load();m.actuator_gainprm[:]=0;m.actuator_biasprm[:]=0
  d.qpos[2]=.5;mujoco.mj_forward(m,d);z=float(d.qpos[2])
  for _ in range(round(.1/m.opt.timestep)):mujoco.mj_step(m,d)
  self.assertLess(d.qpos[2],z-.02)
  self.assertEqual(np.count_nonzero(d.xfrc_applied),0)
if __name__=='__main__':unittest.main(verbosity=2)



