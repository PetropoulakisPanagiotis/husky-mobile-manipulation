"""Run: python3 -m unittest discover -s tests -v (from evaluation/)."""
from __future__ import annotations
import math
import unittest
from types import SimpleNamespace
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tracking_metrics import summary, ProgressProjector, wrap, duration_above
from bag_reader import TFHistory, topic_map
from evaluate_navigation import DEFAULT_NAMESPACE, gen_intervals, evaluate_events, asof


def tf(parent,child,sec,x,y=0.0,yaw=0.0):
    obj=lambda **kwargs:SimpleNamespace(**kwargs)
    return obj(header=obj(frame_id=parent,stamp=obj(sec=int(sec),nanosec=int((sec-int(sec))*1e9))),
               child_frame_id=child,
               transform=obj(translation=obj(x=x,y=y,z=0.0),
               rotation=obj(x=0.0,y=0.0,z=math.sin(yaw/2),w=math.cos(yaw/2))))


class PureTests(unittest.TestCase):
    def test_controller_topics(self):
        current='/husky/navigation_controller/'
        legacy='/husky/adaptive_pure_pursuit/'
        topics=topic_map(DEFAULT_NAMESPACE,{current+'state',legacy+'tracking_error'})
        self.assertEqual(topics[current+'state'],'state')
        self.assertEqual(topics[current+'tracking_error'],'app_xy')
        self.assertNotIn(legacy+'tracking_error',topics)
        self.assertEqual(topics['/husky/navigation/global_plan'],'plan')
        self.assertEqual(topics['/tf'],'tf')
        self.assertEqual(topics['/husky/tf_static'],'tf_static')

    def test_simulator_command_chain(self):
        prefix='/robot1/'
        supplied={'cmd_vel','safety/cmd_vel','platform/cmd_vel_unstamped',
                  'navigation_controller/cmd_vel','navigation_controller/cmd_vel_collision_filtered'}
        topics=topic_map('robot1',{prefix+topic for topic in supplied})
        self.assertEqual(topics[prefix+'platform/cmd_vel_unstamped'],'cmd_mux')
        self.assertEqual(topics[prefix+'navigation_controller/cmd_vel'],'cmd_app')
        self.assertEqual(topics[prefix+'navigation_controller/cmd_vel_collision_filtered'],'cmd_safety')
        self.assertNotIn(prefix+'cmd_vel',topics)
        self.assertNotIn(prefix+'safety/cmd_vel',topics)

    def test_legacy_bag_with_custom_namespace(self):
        legacy='/robot1/adaptive_pure_pursuit/'
        topics=topic_map('/robot1/',{legacy+'completion','/husky/navigation_controller/state'})
        self.assertEqual(topics[legacy+'completion'],'completion')
        self.assertEqual(topics[legacy+'cmd_vel'],'cmd_app')
        self.assertNotIn('/robot1/navigation_controller/state',topics)

    def test_summary(self):
        self.assertIsNone(summary([])['mean'])
        r=summary([0,1,2,3,4]);self.assertAlmostEqual(r['mean'],2);self.assertAlmostEqual(r['p95'],3.8)

    def test_wrap(self):self.assertAlmostEqual(wrap(math.pi),-math.pi)

    def test_project_and_progress_gate(self):
        p=ProgressProjector([{'x':0,'y':0,'yaw':0},{'x':2,'y':0,'yaw':0},{'x':2,'y':2,'yaw':math.pi/2}])
        a=p.project(.2,.3,2_000_000_000)
        self.assertAlmostEqual(a['distance'],.3)
        self.assertAlmostEqual(a['s'],.2)
        self.assertIsNone(p.project(2,1.9,2_010_000_000)) # no path association jump
        b=p.project(.4,.1,2_100_000_000)
        self.assertAlmostEqual(b['s'],.4)
        self.assertAlmostEqual(b['signed_distance'],.1)

    def test_sample_time_above(self):
        row=[{'t_ns':x*100_000_000,'e':v} for x,v in [(0,.1),(1,.3),(2,.0),(20,.5)]]
        out=duration_above(row,'e',.2)
        self.assertAlmostEqual(out['observed_s'],.2)
        self.assertAlmostEqual(out['above_s'],.1)

    def test_tf_chain_and_staleness(self):
        hist=TFHistory()
        hist.add(tf('map','odom',1,10),0)
        hist.add(tf('map','odom',2,12),0)
        hist.add(tf('odom','base_footprint',1,1),0)
        hist.add(tf('odom','base_footprint',2,2),0)
        hist.prepare()
        pose=hist.pose('map','base_footprint',1_500_000_000,.75)
        self.assertAlmostEqual(pose['x'],12.5)
        self.assertIsNone(hist.pose('map','base_footprint',4_000_000_000,.5))
        self.assertIsNone(hist.pose('map','base_footprint',500_000_000,.5))

    def test_tf_ambiguous_parent(self):
        hist=TFHistory()
        hist.add(tf('map','robot',1,1),0)
        hist.add(tf('odom','robot',1,1),0)
        hist.prepare()
        self.assertIsNone(hist.pose('map','robot',1_000_000_000))

    def test_tf_rotations(self):
        hist=TFHistory()
        hist.add(tf('map','odom',1,1,yaw=math.pi/2),0,static=True)
        hist.add(tf('odom','base_footprint',1,2),0)
        p=hist.pose('map','base_footprint',1_000_000_000)
        self.assertAlmostEqual(p['x'],1)
        self.assertAlmostEqual(p['y'],2)
        self.assertAlmostEqual(p['yaw'],math.pi/2)

    def test_plan_window_invalidation_and_replan(self):
        e=[{'t_ns':10,'session_id':12,'plan_id':2,'frame':'map','points':[{'x':0,'y':0},{'x':1,'y':0}]},
           {'t_ns':20,'session_id':12,'plan_id':3,'frame':'map','points':[]},
           {'t_ns':30,'session_id':12,'plan_id':4,'frame':'map','points':[{'x':1,'y':0},{'x':2,'y':0}]},
           {'t_ns':35,'session_id':12,'plan_id':3,'frame':'map','points':[{'x':0,'y':0}]}]
        p=gen_intervals(e,40)
        self.assertEqual(len(p),2);self.assertEqual(p[0]['end_ns'],20)
        self.assertEqual(p[0]['end_reason'],'invalidated')
        self.assertEqual(p[1]['end_ns'],40)

    def test_asof_no_future(self):
        r=[{'t_ns':100,'value':1},{'t_ns':200,'value':2}]
        self.assertIsNone(asof(r,99));self.assertEqual(asof(r,150)['value'],1)
        self.assertIsNone(asof(r,150,max_age_ns=20))

    def test_evaluator_synthetic(self):
        z=1_000_000_000
        g={'session_id':1,'plan_id':5,'t_ns':z,'frame':'map',
           'points':[{'x':0,'y':0,'yaw':0},{'x':2,'y':0,'yaw':0}]}
        hist=TFHistory()
        for i in range(11):hist.add(tf('map','base_footprint',1+i*.1,i*.1),0)
        events={
          'plan':[g],
          'odom':[{'t_ns':z+i*100_000_000,'stamp_ns':z+i*100_000_000,'v':.1,'w':0} for i in range(11)],
          'app_xy':[{'t_ns':z+i*100_000_000,'value':.05} for i in range(11)],
          'app_yaw':[{'t_ns':z+i*100_000_000,'value':.1} for i in range(11)],
          'state':[{'t_ns':z,'value':'TRACKING_FORWARD'}],
          'enabled':[{'t_ns':z,'value':True}],
          'completion':[{'t_ns':z+1_000_000_000,'session_id':1,'plan_id':5,'reached':True,'error_valid':True,'xy_error_m':0.02,'yaw_error_rad':0.0}]
        }
        m,s,ev,g,w=evaluate_events(events,hist,'map','base_footprint')
        self.assertEqual(len(m),1);self.assertEqual(m[0]['controller_outcome'],'CONTROLLER_REPORTED_REACHED')
        self.assertAlmostEqual(m[0]['app_xy_tracking_m']['mean'],.05)
        self.assertGreaterEqual(len(s),8)
        self.assertTrue(all(x['session_id']==1 for x in s))


if __name__=='__main__':unittest.main()

class ReportTests(unittest.TestCase):
    def test_end_to_end_file_outputs_without_ros(self):
        import tempfile
        import json
        from unittest.mock import patch
        from evaluate_navigation import make_evaluation
        z=2_000_000_000
        hist=TFHistory()
        for i in range(21):hist.add(tf('map','base_footprint',2+i*.1,.10*i),0)
        points=[{'x':0.,'y':0.,'yaw':0.},{'x':3.,'y':0.,'yaw':0.}]
        events={'plan':[{'t_ns':z,'session_id':2,'plan_id':1,'frame':'map','points':points}],
                'odom':[{'t_ns':z+i*100_000_000,'stamp_ns':z+i*100_000_000,'v':.1,'w':0} for i in range(21)],
                'state':[{'t_ns':z,'value':'ALIGNING_TO_PATH'},{'t_ns':z+500_000_000,'value':'TRACKING_FORWARD'}],
                'enabled':[{'t_ns':z,'value':True}],
                'app_xy':[{'t_ns':z+i*100_000_000,'value':.03} for i in range(21)],
                'app_yaw':[{'t_ns':z,'value':math.radians(54)}]+[
                    {'t_ns':z+i*100_000_000,'value':math.radians(4)} for i in range(1,21)],
                'app_yaw_peak':[{'t_ns':z+i*100_000_000,'value':math.radians(54)} for i in range(21)]}
        try:import matplotlib
        except ImportError:self.skipTest('matplotlib not installed')
        with tempfile.TemporaryDirectory() as d:
            with patch('evaluate_navigation.read_bag',return_value=(events,hist,['plan','odom','tf'])):
                meta=make_evaluation(Path(d),Path(d)/'report')
            self.assertEqual(meta['namespace'],'husky')
            dest=Path(d)/'report';p=meta['plans'][0]
            self.assertGreater(p['app_abs_yaw_all_states_deg']['max'],53)
            self.assertLess(p['app_abs_yaw_tracking_deg']['max'],5)
            self.assertEqual(p['app_max_current_yaw_state'],'ALIGNING_TO_PATH')
            self.assertEqual(p['app_peak_yaw_reported_deg'],54.0)
            self.assertTrue((dest/'summary.json').is_file())
            self.assertTrue((dest/'samples.csv').is_file())
            self.assertTrue((dest/'plans.csv').is_file())
            self.assertEqual(len(list((dest/'plots').glob('*.png'))),5)
            self.assertEqual(json.loads((dest/'summary.json').read_text())['n_plans'],1)
