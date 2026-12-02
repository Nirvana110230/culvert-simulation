import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from inspection_model import motion, plan, ptz_target, segments, wall_correction, wrap
from inspection_score import branch_clearance, evaluate, full_contacts


class InspectionTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ROOT/'config/inspection.json').read_text())
        self.branch = {'x':12.,'side':1,'width':.8,'length':25.}
        self.scene = {'length':100.,'width':2.,'spawn':[1.,0.,0.,0.],'branches':[self.branch]}
        self.resolved = {'world':'real-short','scene':self.scene}

    def test_route_order_and_reverse_correction(self):
        route = plan('representative',self.resolved,self.cfg)
        names = [r.name for r in route]
        self.assertLess(names.index('align_in_main'),names.index('branch_enter'))
        self.assertLess(names.index('branch_enter_stop'),names.index('branch_front'))
        self.assertLess(names.index('branch_front'),names.index('branch_reverse'))
        self.assertLess(names.index('branch_reverse_stop'),names.index('rejoin_in_main'))
        self.assertEqual(names[-1], 'park')
        v,w,done = motion(route[names.index('branch_reverse')],(12.02,3.,math.pi/2),self.cfg)
        self.assertFalse(done)
        self.assertLess(v,0)
        self.assertLess(w,0)  # While reversing, this rotates the rear toward negative x.
        self.assertAlmostEqual(ptz_target('L_wall',(5,0,0),self.scene,self.cfg)[0],math.pi/2)
        self.assertAlmostEqual(ptz_target('R_wall',(5,0,math.pi),self.scene,self.cfg)[0],math.pi/2)

    def test_representative_survey_turns_only_in_main_and_returns_forward(self):
        override = json.loads((ROOT/'config/s2/main_survey.json').read_text())
        route = plan('representative',self.resolved,self.cfg | override)
        self.assertEqual([s.name for s in route if s.mode=='drive' and s.speed<0],['branch_reverse'])
        self.assertEqual([s.name for s in route if s.mode=='turn'],
                         ['align_in_main','rejoin_in_main','terminal_turn'])
        names = [s.name for s in route]
        self.assertLess(names.index('main_to_turn_stop'),names.index('terminal_turn'))
        self.assertLess(names.index('terminal_turn_settle'),names.index('main_return'))
        for stage in route:
            if stage.mode=='drive' and stage.name.startswith(('return_', 'main_return')):
                self.assertGreater(stage.speed,0)
                self.assertAlmostEqual(stage.axis,math.pi)

    def test_nominal_route_and_right_branch(self):
        for side in (1,-1):
            self.branch['side']=side
            pose = [1.,0.,0.]
            for stage in plan('representative',self.resolved,self.cfg):
                if stage.mode not in ('drive','turn'):
                    continue
                for _ in range(10000):
                    v,w,done=motion(stage,pose,self.cfg)
                    if done:
                        break
                    pose[0]+=.05*v*math.cos(pose[2])
                    pose[1]+=.05*v*math.sin(pose[2])
                    pose[2]=wrap(pose[2]+.05*w)
                self.assertTrue(done,stage.name)
            self.assertLess(abs(pose[0]-1),.022)
            self.assertLess(abs(pose[1]),.01)

    def test_signed_clearance_and_partial_entry(self):
        p={'x':12.,'y':2.,'yaw':math.pi/2}
        d=branch_clearance(p,self.branch,1.,.60,.80)
        self.assertAlmostEqual(d['lower_chainage_wall_m'],.1)
        tilted=branch_clearance(dict(p,roll=.04),self.branch,1.,.60,.80,(.32,.67))
        self.assertLess(tilted['higher_chainage_wall_m'],.08)
        p['yaw']+=math.radians(10)
        d=branch_clearance(p,self.branch,1.,.60,.80)
        self.assertAlmostEqual(d['higher_chainage_wall_m'],.4-.3*math.cos(math.radians(10))
                               -.4*math.sin(math.radians(10)))
        p.update(x=12.2,y=2.)
        self.assertLess(branch_clearance(p,self.branch,1.,.60,.80)['higher_chainage_wall_m'],0)
        p.update(x=12.,y=0.)
        self.assertIsNone(branch_clearance(p,self.branch,1.,.60,.80))
        p.update(y=.68)
        self.assertIsNotNone(branch_clearance(p,self.branch,1.,.60,.80))

    def test_straight_wall_fit_does_not_invent_axial_position(self):
        x=np.linspace(-2.5,2.5,240)
        pts=np.vstack([np.array([x,np.full_like(x,side*.4),np.full_like(x,.7)]).T for side in (-1,1)])
        # In a +y branch, body-left points toward smaller main chainage.
        delta,n=wall_correction(pts,(12.04,10.,math.pi/2+.018),segments(self.scene))
        self.assertGreater(n,100)
        self.assertLess(delta[0],-.015)
        self.assertAlmostEqual(delta[1],0.,places=5)
        self.assertLess(delta[2],-.005)

    def test_missing_physical_contact_heartbeat_is_inconclusive(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'contacts.jsonl'
            self.assertFalse(full_contacts(path,0,1)['clear'])
            def row(t,pairs=(),level=0):
                return json.dumps(dict(t=t,statuses=[dict(name='robot_external_contacts',
                                       level=level,pairs=pairs)]))+'\n'
            path.write_text(''.join(row(t) for t in (0,.2,.4,.6,.8,1.)))
            self.assertTrue(full_contacts(path,0,1)['clear'])
            with path.open('a') as f:
                f.write(row(1,[['chassis','wall']]))
            self.assertFalse(full_contacts(path,0,1)['clear'])
            path.write_text(row(.2)+row(.99))
            self.assertFalse(full_contacts(path,0,1)['clear'])

    def test_truth_evaluation_rejects_stationary_scripted_turn(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)
            settings={'route':'terminal','settings':self.cfg,
                      'resolved':dict(self.resolved,robot=dict(width=.60,length=.8,height=.67))}
            (path/'mission_input.json').write_text(json.dumps(settings))
            phase=dict(name='terminal_turn',mode='turn',start=0.,end=1.,axis=math.pi)
            status=dict(completed=True,error=None,phases=[phase],static_tf={'frame':'sim_camera_optical'},
                        static_tf_violations=[])
            (path/'mission.json').write_text(json.dumps(status))
            (path/'truth.csv').write_text('t,x,y,z,yaw,vx,vy,vz,wz,roll,pitch\n'+
                ''.join(f'{i*.05},99,0,.5,0,0,0,0,0,0,0\n' for i in range(21)))
            contacts=[dict(t=i*.05,statuses=[dict(name='robot_external_contacts',level=0,pairs=[])])
                      for i in range(21)]
            (path/'contacts.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in contacts))
            result=evaluate(path)
            self.assertTrue(result['script_completed'])
            self.assertTrue(result['truth_coverage'])
            self.assertTrue(result['contacts']['clear'])
            self.assertFalse(result['phases']['terminal_turn']['pass'])
            self.assertFalse(result['finite_checks_pass'])


if __name__=='__main__':
    unittest.main()
