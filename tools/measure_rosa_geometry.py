"""CARLA static audit. Use only in setup before launching a trial."""
import argparse
import json
import math
from pathlib import Path
import queue

import carla
import numpy as np
import yaml


def xyz(v):
    return np.array([v.x, v.y, v.z])


def sample(world, pose, yaw, pitch, origin):
    bp = world.get_blueprint_library().find('sensor.camera.depth')
    n = 800
    for key, value in [('image_size_x', n), ('image_size_y', n), ('fov', 90)]:
        bp.set_attribute(key, str(value))
    transform = carla.Transform(pose.transform(carla.Location(*origin)),
                                carla.Rotation(yaw=yaw, pitch=pitch))
    cam = world.spawn_actor(bp, transform)
    try:
        frames = queue.Queue()
        cam.listen(frames.put)
        im = frames.get(timeout=6)
        b, g, r, _ = np.frombuffer(im.raw_data, np.uint8).reshape(n,n,4).astype(float).transpose(2,0,1)
        z = (r+256*g+65536*b)*1000/(2**24-1)
        v,u = np.where(z<10)
        rays = np.stack([np.ones(len(v)), (u+.5-n/2)/(n/2), (n/2-v-.5)/(n/2)], axis=1)
        points = origin + (rays*z[v,u,None]) @ np.array(im.transform.get_matrix())[:3,:3].T
        return points[(abs(points[:,0]+.45)<5.4)&(abs(points[:,1])<2.4)&
                      (points[:,2]>-.1)&(points[:,2]<4.5)]
    finally:
        cam.stop()
        cam.destroy()


def audit(out):
    client = carla.Client('localhost', 2000)
    client.set_timeout(6)
    w = client.get_world()
    snap = w.wait_for_tick(4)
    a, = [v for v in w.get_actors().filter('vehicle.mitsubishi.fusorosa')
          if v.attributes.get('role_name')=='ego_vehicle']
    t = snap.find(a.id).get_transform()
    assert snap.find(a.id).get_velocity().length()<.03
    b = a.bounding_box
    pc = a.get_physics_control()
    inv = np.array(t.get_inverse_matrix())
    wheels = np.array([(inv @ np.r_[xyz(i.position)/100,1])[:3] for i in pc.wheels])
    wp = w.get_map().get_waypoint(t.location)
    y = (inv @ np.r_[xyz(wp.transform.location),1])[1]
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/carla/vehicle_profiles/fusorosa/vehicle_info.param.yaml').read_text())['/**']['ros__parameters']
    data = dict(actor=a.id, frame=snap.frame, transform=t.get_matrix(), wheels=wheels.tolist(),
                radii_cm=[i.radius for i in pc.wheels], com=xyz(pc.center_of_mass).tolist(),
                bbox=[xyz(b.location).tolist(),xyz(b.extent).tolist()],
                vertices=[xyz(i).tolist() for i in b.get_world_vertices(t)],
                lane=[wp.road_id,wp.lane_id,wp.s,y,wp.lane_width],profile=cfg)
    # Separate stationary copy beyond GT range to avoid occlusion by traffic.
    temp = w.spawn_actor(w.get_blueprint_library().find(a.type_id),
                         carla.Transform(carla.Location(10,10,260)))
    try:
        temp.set_simulate_physics(False)
        pose = w.wait_for_tick(4).find(temp.id).get_transform()
        pts = np.vstack([sample(w,pose,angle,0,[x,side,2]) for angle,side in
                         [(90,-4.5),(-90,4.5)] for x in (-3.6,0,3.1)] +
                        [sample(w,pose,0,-90,[x,0,7]) for x in (-3.1,1.9)])
    finally:
        temp.destroy()
    rays = []
    for x in np.arange(-5.58,4.7,.04):
        for z in [.12,.4,.63,.85,1.1,1.22,1.7,2.5,3.5]:
            for side in (-1,1):
                q = t.transform(carla.Location(x,side*2.14,z))
                for label,end in [('Bus',0),('GuardRail',-4)]:
                    if label=='GuardRail' and (side==1 or z>1.22):
                        continue
                    hits = [h for h in w.cast_ray(q,t.transform(carla.Location(x,end,z))) if str(h.label)==label]
                    if hits:
                        point = min(hits,key=lambda h:q.distance(h.location)).location
                        rays.append([x,(inv@np.r_[xyz(point),1])[1],z,int(label=='Bus')])
    if a.get_transform().location.distance(t.location)>.01:
        raise RuntimeError('ego moved during scan')
    np.savez_compressed(out/'scan.npz',mesh=pts.astype('f'),rays=rays)
    data['mesh_extrema']=[pts.min(0).tolist(),pts.max(0).tolist()]
    (out/'geometry.json').write_text(json.dumps(data,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    audit(parser.parse_args().out)
