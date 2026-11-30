"""Validate lossless deferred observer messages in the CARLA/ROS runtime."""
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
try:
    from carla_closed_loop_validation import DeferredRosMessage, perceived_object_count
    from autoware_perception_msgs.msg import PredictedObjects, PredictedObject, PredictedPath
    from autoware_internal_debug_msgs.msg import Float64MultiArrayStamped
    from geometry_msgs.msg import Pose
    from visualization_msgs.msg import MarkerArray, Marker
    from rclpy.serialization import serialize_message, deserialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(f'CARLA/ROS runtime required: {exc}')

class DeferredMessageTest(unittest.TestCase):
    def test_object_count_skips_predictions_and_snapshot_is_lossless(self):
        for frame in ('', 'm', 'map', 'world', 'frame_with_long_name'):
            for count in (0,1,5):
                msg=PredictedObjects();msg.header.frame_id=frame
                for i in range(count):
                    obj=PredictedObject();obj.object_id.uuid[0]=i
                    prediction=PredictedPath();prediction.confidence=.75
                    prediction.path=[Pose() for _ in range(61)]
                    obj.kinematics.predicted_paths=[prediction];msg.objects.append(obj)
                lazy=DeferredRosMessage(serialize_message(msg),PredictedObjects)
                with patch('carla_closed_loop_validation.deserialize_message',wraps=deserialize_message) as decode:
                    self.assertEqual(perceived_object_count(lazy),count)
                    decode.assert_not_called()
                    self.assertEqual(message_to_ordereddict(lazy),message_to_ordereddict(msg))
                    self.assertEqual(len(lazy.objects),count)
                    decode.assert_called_once()

    def test_big_endian_empty_header_count(self):
        raw=b'\x00\x00\x00\x00'+struct.pack('>iiI',2,3,4)+b'map\x00'+struct.pack('>I',0)
        lazy=DeferredRosMessage(raw,PredictedObjects)
        self.assertEqual(perceived_object_count(lazy),0)
        self.assertIsNone(lazy.decoded)

    def test_unsupported_encoding_uses_normal_decoder(self):
        msg=PredictedObjects(objects=[PredictedObject()])
        lazy=DeferredRosMessage(b'\x00\x07'+b'\x00'*30,PredictedObjects)
        with patch('carla_closed_loop_validation.deserialize_message',return_value=msg) as decode:
            self.assertEqual(perceived_object_count(lazy),1)
            decode.assert_called_once()

    def test_timing_snapshot_preserves_numeric_data_field(self):
        msg=Float64MultiArrayStamped()
        msg.data=[0.0, 1.25, 27.0]
        lazy=DeferredRosMessage(serialize_message(msg),Float64MultiArrayStamped)
        self.assertEqual(message_to_ordereddict(lazy),message_to_ordereddict(msg))

    def test_debug_marker_snapshot_preserves_text_and_geometry(self):
        marker=Marker();marker.text='collision evidence';marker.ns='debug';marker.id=2
        msg=MarkerArray(markers=[marker]);lazy=DeferredRosMessage(serialize_message(msg),MarkerArray)
        self.assertIsNone(lazy.decoded)
        self.assertEqual(message_to_ordereddict(lazy),message_to_ordereddict(msg))

if __name__=='__main__':unittest.main()
