"""Check source URDF FK against the deployed viewer's XYZ interpretation."""
import math
import random
import unittest
import xml.etree.ElementTree as ET
from cards import ModelPlugin


def mul(a,b):return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def identity():return [[int(i==j) for j in range(4)] for i in range(4)]
def rotation(axis,q):
    n=math.sqrt(sum(x*x for x in axis));x,y,z=[v/n for v in axis]
    c,s,t=math.cos(q),math.sin(q),1-math.cos(q)
    return [[t*x*x+c,t*x*y-s*z,t*x*z+s*y,0],
            [t*x*y+s*z,t*y*y+c,t*y*z-s*x,0],
            [t*x*z-s*y,t*y*z+s*x,t*z*z+c,0],[0,0,0,1]]

def fk(xml,positions,viewer=False):
    root=ET.fromstring(xml);joints=root.findall('joint')
    children={j.find('child').get('link') for j in joints}
    poses={l.get('name'):identity() for l in root.findall('link') if l.get('name') not in children}
    pending=list(joints)
    while pending:
        progressed=False
        for j in pending[:]:
            parent=j.find('parent').get('link')
            if parent not in poses:continue
            o=j.find('origin');xyz=[float(v) for v in o.get('xyz','0 0 0').split()] if o is not None else [0]*3
            rpy=[float(v) for v in o.get('rpy','0 0 0').split()] if o is not None else [0]*3
            parts=[rotation([1,0,0],rpy[0]),rotation([0,1,0],rpy[1]),rotation([0,0,1],rpy[2])]
            transform=identity()
            for part in (parts if viewer else reversed(parts)):transform=mul(transform,part)
            for i in range(3):transform[i][3]=xyz[i]
            axis=j.find('axis');axis=[float(v) for v in axis.get('xyz','1 0 0').split()] if axis is not None else [1,0,0]
            q=positions.get(j.get('name'),0)
            motion=identity()
            if j.get('type')=='revolute':motion=rotation(axis,q)
            elif j.get('type')=='prismatic':
                for i in range(3):motion[i][3]=axis[i]*q
            poses[j.find('child').get('link')]=mul(poses[parent],mul(transform,motion))
            pending.remove(j);progressed=True
        if not progressed:raise AssertionError('broken model tree')
    return poses


class ModelKinematicsTests(unittest.TestCase):
    def test_display_chain_matches_standard_fk_for_all_source_links_and_poses(self):
        model=ModelPlugin({});randomizer=random.Random(123)
        for sample in range(12):
            positions={name:randomizer.uniform(-1.4,1.4) for name,kind in model.joint_types.items() if kind=='revolute'}
            positions['prismatic_joint']=.2
            model.render_positions={'prismatic_joint':.2}
            result=model.dispatch('model',{})
            source=fk(model.urdf,positions)
            for viewer in (False,True):
                rendered=fk(result['urdf'],positions,viewer)
                for link,expected in source.items():
                    for row in range(4):
                        for col in range(4):
                            self.assertAlmostEqual(expected[row][col],rendered[link][row][col],places=10,
                                msg=f'{sample} viewer={viewer} {link}')
            self.assertEqual(model.sha256,result['source_model_sha256'])
            self.assertIn('L_shoulder_pitch_joint',result['factored_origin_joints'])
            self.assertIn('R_shoulder_yaw_joint',result['factored_origin_joints'])
            parsed=ET.fromstring(result['urdf'])
            names=[e.get('name') for tag in ('link','joint') for e in parsed.findall(tag)]
            self.assertEqual(len(names),len(set(names)))
            for joint in parsed.findall('joint'):
                values=[float(x) for x in joint.find('origin').get('rpy','0 0 0').split()]
                self.assertLessEqual(sum(abs(x)>1e-12 for x in values),1)

    def test_original_viewer_order_is_materially_wrong_at_live_rest_pose(self):
        model=ModelPlugin({})
        positions={'L_shoulder_pitch_joint':-1.32,'R_shoulder_pitch_joint':1.32,
                   'L_shoulder_roll_joint':-.13,'R_shoulder_roll_joint':-.13,'prismatic_joint':.34952}
        source=fk(model.urdf,positions);wrong=fk(model.urdf,positions,True)
        for side in ('L','R'):
            name=side+'_wrist_pitch_link'
            error=math.sqrt(sum((source[name][i][3]-wrong[name][i][3])**2 for i in range(3)))
            self.assertGreater(error,.1)
