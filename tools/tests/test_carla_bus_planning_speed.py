from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import math,sys,unittest
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_service_profile import PlanningSpeedProfile
from autoware_internal_planning_msgs.msg import VelocityLimit
from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterType,ParameterValue

class PlanningSpeedTests(unittest.TestCase):
    def fixture(self,baseline=13.8888888889):
        value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=baseline)
        client=Mock();client.wait_for_service.return_value=True
        client.call_async.return_value=SimpleNamespace(done=lambda:True,result=lambda:SimpleNamespace(values=[value]))
        node=SimpleNamespace(limit_pub=Mock(),latched=object(),result={'cleanup':{}},event=Mock(),spin=Mock(),
            create_client=Mock(return_value=client),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time(sec=100))))
        publisher=Mock();node.create_publisher=Mock(return_value=publisher)
        def subscribe(_,topic,callback,qos):publisher.publish.side_effect=lambda m:callback(deepcopy(m));return object()
        node.create_subscription=subscribe;node.until=lambda predicate,*args:self.assertTrue(predicate())
        profile=PlanningSpeedProfile(node);return node,profile
    def message(self,speed=4/3.6,sender='carla_closed_loop_test'):
        m=VelocityLimit();m.max_velocity=speed;m.sender=sender;m.stamp=Time(sec=100);return m
    def test_initial_and_zone_caps_reach_both_inputs_unchanged(self):
        n,p=self.fixture();p.activate()
        for v in (20/3.6,4/3.6,10/3.6):
            m=self.message(v);before=deepcopy(m);n.limit_pub.publish(m)
            self.assertEqual(p.original_publisher.publish.call_args.args[0],before)
            self.assertEqual(p.publisher.publish.call_args.args[0],before);self.assertEqual(m,before)
    def test_absent_default_restores_selector_fallback(self):
        n,p=self.fixture();original=n.limit_pub;p.activate();p.publish(self.message());p.restore()
        self.assertIs(n.limit_pub,original);self.assertAlmostEqual(p.latest_default.max_velocity,13.8888888889)
        self.assertTrue(n.result['planning_speed_profile']['restored'])
    def test_float32_wire_roundtrip_restoration(self):
        from rclpy.serialization import serialize_message, deserialize_message
        n,p=self.fixture()
        def deliver(message):
            p.receive(deserialize_message(serialize_message(message), VelocityLimit))
        p.publisher.publish.side_effect=deliver
        p.activate();p.publish(self.message());p.restore()
        self.assertTrue(n.result['planning_speed_profile']['restored'])
        self.assertNotEqual(p.latest_default.max_velocity,p.previous.max_velocity)
    def test_prior_default_message_constraints_are_restored(self):
        n,p=self.fixture();previous=self.message(3.,'operator');previous.use_constraints=True;previous.constraints.min_acceleration=-1.2
        p.receive(previous);p.activate();p.publish(self.message());p.restore()
        self.assertEqual(p.latest_default.max_velocity,3.);self.assertEqual(p.latest_default.constraints,previous.constraints)
        self.assertEqual(p.latest_default.sender,'operator')
    def test_lower_prior_default_is_retained_during_trial(self):
        n,p=self.fixture();previous=self.message(2.,'operator');previous.use_constraints=True;previous.constraints.min_acceleration=-1.2
        p.receive(previous);p.activate();m=self.message(20/3.6);p.publish(m)
        self.assertEqual(p.latest_default.max_velocity,2.);self.assertTrue(p.latest_default.use_constraints)
        self.assertEqual(p.latest_default.constraints,previous.constraints)
        self.assertEqual(p.original_publisher.publish.call_args.args[0],m)
        p.publish(self.message(1.));self.assertEqual(p.latest_default.max_velocity,1.)
    def test_new_external_default_is_preserved_and_further_writes_abort(self):
        n,p=self.fixture();p.activate();p.publish(self.message());p.receive(self.message(2.,'operator'))
        count=p.original_publisher.publish.call_count
        with self.assertRaisesRegex(RuntimeError,'externally'):p.publish(self.message())
        self.assertEqual(p.original_publisher.publish.call_count,count);p.restore()
        self.assertEqual(p.latest_default.max_velocity,2.);self.assertTrue(n.result['planning_speed_profile']['new_external_default_preserved'])
    def test_failed_stop_retains_recovery_cap(self):
        n,p=self.fixture();p.activate();p.publish(self.message());n.result['cleanup']['cap_and_fixtures_retained']=True;p.restore()
        self.assertAlmostEqual(p.latest_default.max_velocity,4/3.6);self.assertTrue(n.result['planning_speed_profile']['retained_for_stop_recovery'])
    def test_invalid_baseline_never_replaces_original_publisher(self):
        for v in (0.,-1.,math.nan,math.inf):
            n,p=self.fixture(v);original=n.limit_pub
            with self.assertRaises(RuntimeError):p.activate()
            self.assertIs(n.limit_pub,original);p.publisher.publish.assert_not_called()
    def test_invalid_cap_is_not_published(self):
        n,p=self.fixture();p.activate()
        for v in (-1.,math.nan,math.inf):
            with self.assertRaises(ValueError):p.publish(self.message(v))
        p.original_publisher.publish.assert_not_called();p.publisher.publish.assert_not_called()

if __name__=='__main__':unittest.main()
