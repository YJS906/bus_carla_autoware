"""CARLA actor truth as tracked objects, for planning/control simulation only.

This deliberately bypasses detection and tracking, but not map-based prediction.
It never reads future actor motion, ticks the world, or sends vehicle controls.
The existing bridge calls it once per frame with its own /clock timestamp.
"""

import math
import uuid

import carla
import numpy as np
from autoware_perception_msgs.msg import ObjectClassification, Shape, TrackedObject, TrackedObjects
from transforms3d.quaternions import mat2quat


_REFLECT = np.diag([1.0, -1.0, 1.0])


def classify_actor(actor):
    """Map semantic blueprint metadata, retaining UNKNOWN for unsupported actors."""
    if actor.type_id.startswith("walker.pedestrian."):
        return ObjectClassification.PEDESTRIAN
    if not actor.type_id.startswith("vehicle."):
        return None
    base = actor.attributes.get("base_type", "").lower()
    labels = {
        "car": ObjectClassification.CAR,
        "truck": ObjectClassification.TRUCK,
        "bus": ObjectClassification.BUS,
        "motorcycle": ObjectClassification.MOTORCYCLE,
        "bicycle": ObjectClassification.BICYCLE,
        "van": ObjectClassification.CAR,
    }
    if base in labels:
        return labels[base]
    # CARLA 0.9.x blueprints do not all expose base_type.
    if actor.type_id in {"vehicle.bh.crossbike", "vehicle.diamondback.century", "vehicle.gazelle.omafiets"}:
        return ObjectClassification.BICYCLE
    if actor.attributes.get("number_of_wheels") == "2":
        return ObjectClassification.MOTORCYCLE
    if actor.attributes.get("number_of_wheels") == "4":
        return ObjectClassification.CAR
    return ObjectClassification.UNKNOWN


def vector(value):
    return np.array([value.x, value.y, value.z], dtype=float)


def assign_vector(target, value):
    target.x, target.y, target.z = map(float, value)


def covariance(translation, rotation):
    result = [0.0] * 36
    for index in (0, 7, 14):
        result[index] = translation
    for index in (21, 28, 35):
        result[index] = rotation
    return result


class WorldVelocityAcceleration:
    """Causal 0.5s regression of box-centre world velocity, never future truth.

    World axes matter: differentiating body-frame speed loses centripetal
    acceleration. Repeated frames are cached; discontinuous history is unknown.
    """
    def __init__(self):
        self.history = {}

    def update(self, actor_id, stamp, velocity):
        unknown = (np.zeros(3), False, 100.0)
        velocity = np.asarray(velocity, dtype=float)
        if not math.isfinite(stamp) or velocity.shape != (3,) or not np.isfinite(velocity).all():
            self.history.pop(actor_id, None)
            return unknown
        previous = self.history.get(actor_id)
        if previous is not None and stamp == previous[0][-1][0]:
            return previous[1]
        samples = previous[0] if previous is not None else []
        if samples and not 0 < stamp-samples[-1][0] <= .5:
            samples = []
        samples = [(t,v) for t,v in samples if stamp-t <= .5+1e-9]
        samples.append((stamp,velocity.copy()))
        result = unknown
        if len(samples) >= 4 and stamp-samples[0][0] >= .2-1e-9:
            times = np.array([t-stamp for t,_ in samples])
            values = np.array([v for _,v in samples])
            centred = times-times.mean()
            denominator = float(centred@centred)
            acceleration = centred@(values-values.mean(axis=0))/denominator
            residual = values-values.mean(axis=0)-centred[:,None]*acceleration
            variance = float(np.max(np.sum(residual**2,axis=0)/(len(samples)-2)/denominator))
            result = (acceleration, True, max(1.0,variance))
        self.history[actor_id] = (samples,result)
        return result


class GroundTruthObjects:
    def __init__(self, max_distance=150.0, session_namespace=None, *, estimate_vehicle_acceleration=False):
        if not math.isfinite(max_distance) or max_distance <= 0:
            raise ValueError("ground_truth_range_m must be finite and positive")
        self.max_distance = max_distance
        # IDs are stable during a bridge session, distinct after simulator restart.
        self.namespace = session_namespace or uuid.uuid4()
        self._walker_history = {}
        # Opt-in until prediction/control integration has been validated.
        self.estimate_vehicle_acceleration = estimate_vehicle_acceleration
        self._vehicle_acceleration = WorldVelocityAcceleration()
        # Persist the session identity in bridge logs so recorded prediction UUIDs
        # can be joined exactly to CARLA actor IDs and blueprint types afterward.
        print(f"[ground_truth_objects] session_namespace={self.namespace}", flush=True)

    def walker_motion(self, actor, state, stamp):
        """Causal box-centre motion for native AI walkers (native velocity is zero).

        AI navigation moves transforms with CharacterMovement disabled. Keep this
        correction restricted to attached AI walkers; vehicle/manual-walker truth
        is unchanged. Gaps/reset/first frames retain an object with unknown motion,
        rather than confidently declaring a moving pedestrian stationary.
        """
        bbox = actor.bounding_box
        transform = np.asarray(state.get_transform().get_matrix(), dtype=float)
        box = np.asarray(carla.Transform(bbox.location, bbox.rotation).get_matrix(), dtype=float)
        matrix = transform @ box
        position = _REFLECT @ matrix[:3, 3]
        rotation = _REFLECT @ matrix[:3, :3] @ _REFLECT
        previous = self._walker_history.get(actor.id)
        if previous is not None and stamp == previous[0]:
            return previous[3]
        motion = (np.zeros(3), np.zeros(3), np.zeros(3), False, False)
        if previous is not None:
            dt = stamp - previous[0]
            if 0 < dt <= 0.5:
                velocity = (position - previous[1]) / dt
                # Quaternion logarithm of the relative world rotation, shortest arc.
                q = mat2quat(rotation @ previous[2].T)
                if q[0] < 0:
                    q = -q
                sine = np.linalg.norm(q[1:])
                angular = (q[1:] * (2 * math.atan2(sine, q[0]) / (sine * dt))
                           if sine > 1e-12 else np.zeros(3))
                acceleration_known = previous[3][3]
                acceleration = ((velocity - previous[3][0]) / dt
                                if acceleration_known else np.zeros(3))
                motion = (velocity, angular, acceleration, True, acceleration_known)
        self._walker_history[actor.id] = (stamp, position, rotation, motion)
        return motion

    def actor_message(self, actor, state, walker_motion=None, stamp=None):
        label = classify_actor(actor)
        if label is None:
            return None
        bbox = actor.bounding_box
        actor_matrix = np.asarray(state.get_transform().get_matrix(), dtype=float)
        box_matrix = np.asarray(carla.Transform(bbox.location, bbox.rotation).get_matrix(), dtype=float)
        matrix = actor_matrix @ box_matrix
        position = _REFLECT @ matrix[:3, 3]
        rotation = _REFLECT @ matrix[:3, :3] @ _REFLECT
        dimensions = 2.0 * vector(bbox.extent)
        if not np.isfinite(matrix).all() or not np.isfinite(dimensions).all() or np.any(dimensions <= 0):
            return None

        # CARLA linear velocity is in world axes; Autoware twist is in object axes.
        # Angular velocity is an axial vector in degrees/s: det(S) * S reflects it.
        angular_world = -_REFLECT @ np.radians(vector(state.get_angular_velocity()))
        offset_world = _REFLECT @ (actor_matrix[:3, :3] @ vector(bbox.location))
        velocity_world = _REFLECT @ vector(state.get_velocity()) + np.cross(angular_world, offset_world)
        acceleration_world = _REFLECT @ vector(state.get_acceleration())
        acceleration_variance = 1.0
        if self.estimate_vehicle_acceleration and actor.type_id.startswith('vehicle.'):
            if stamp is None:
                acceleration_world, acceleration_variance = np.zeros(3), 100.0
            else:
                acceleration_world, _, acceleration_variance = self._vehicle_acceleration.update(
                    actor.id, stamp, velocity_world)
        if walker_motion is not None:
            velocity_world, angular_world, acceleration_world, _, _ = walker_motion
        if not all(np.isfinite(value).all() for value in (angular_world, velocity_world, acceleration_world)):
            return None

        message = TrackedObject()
        message.object_id.uuid = list(uuid.uuid5(self.namespace, f"{actor.id}:{actor.type_id}").bytes)
        message.existence_probability = 1.0
        message.classification = [ObjectClassification(label=label, probability=1.0)]
        message.shape.type = Shape.BOUNDING_BOX
        assign_vector(message.shape.dimensions, dimensions)
        kinematics = message.kinematics
        pose = kinematics.pose_with_covariance.pose
        assign_vector(pose.position, position)
        qw, qx, qy, qz = mat2quat(rotation)
        pose.orientation.w, pose.orientation.x = float(qw), float(qx)
        pose.orientation.y, pose.orientation.z = float(qy), float(qz)
        kinematics.pose_with_covariance.covariance = covariance(1e-4, 1e-4)
        assign_vector(kinematics.twist_with_covariance.twist.linear, rotation.T @ velocity_world)
        assign_vector(kinematics.twist_with_covariance.twist.angular, rotation.T @ angular_world)
        kinematics.twist_with_covariance.covariance = covariance(1e-4, 1e-4)
        # CARLA reports acceleration at the actor reference. Rotational offset
        # acceleration is not available; retain uncertainty on this unused estimate.
        assign_vector(kinematics.acceleration_with_covariance.accel.linear, rotation.T @ acceleration_world)
        kinematics.acceleration_with_covariance.covariance = covariance(acceleration_variance, 100.0)
        kinematics.orientation_availability = kinematics.AVAILABLE
        kinematics.is_stationary = bool(np.linalg.norm(velocity_world) < 0.05)
        if walker_motion is not None:
            known, acceleration_known = walker_motion[3:]
            # Finite differences are measured interval averages, not exact native
            # derivatives. Unknown initial/reset motion must not look certain.
            kinematics.twist_with_covariance.covariance = covariance(
                0.04 if known else 100.0, 0.25 if known else 100.0)
            kinematics.acceleration_with_covariance.covariance = covariance(
                1.0 if acceleration_known else 100.0, 100.0)
            kinematics.is_stationary = known and kinematics.is_stationary
        return message

    def build(self, actors, snapshot, ego_id, header):
        """Construct a fresh full list; missing/destroyed actors never persist."""
        message = TrackedObjects(header=header)
        actors = list(actors)
        visible_vehicle_ids = {a.id for a in actors if a.type_id.startswith('vehicle.') and
                               a.id != ego_id and snapshot.find(a.id) is not None}
        self._vehicle_acceleration.history = {
            k:v for k,v in self._vehicle_acceleration.history.items() if k in visible_vehicle_ids}
        ai_walkers = set()
        for actor in actors:
            if actor.type_id == "controller.ai.walker":
                try:
                    parent = actor.parent
                    if parent is not None:
                        ai_walkers.add(parent.id)
                except RuntimeError:
                    continue
        self._walker_history = {
            key: value for key, value in self._walker_history.items()
            if key in ai_walkers and snapshot.find(key) is not None
        }
        ego_state = snapshot.find(ego_id)
        if ego_state is None:
            self._walker_history.clear()
            self._vehicle_acceleration.history.clear()
            return message
        ego_position = vector(ego_state.get_transform().location)
        for actor in actors:
            if actor.id == ego_id or classify_actor(actor) is None:
                continue
            state = snapshot.find(actor.id)
            if state is None:
                continue
            if np.linalg.norm(vector(state.get_transform().location) - ego_position) > self.max_distance:
                continue
            try:
                motion = None
                if actor.id in ai_walkers and actor.type_id.startswith("walker.pedestrian."):
                    motion = self.walker_motion(actor, state, snapshot.timestamp.elapsed_seconds)
                converted = self.actor_message(actor, state, motion, snapshot.timestamp.elapsed_seconds)
            except RuntimeError:
                # An actor can be destroyed by ScenarioRunner after this snapshot.
                continue
            if converted is not None:
                message.objects.append(converted)
        return message
