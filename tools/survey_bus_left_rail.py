"""Survey marking-to-left-barrier distances in CARLA map coordinates, metres."""
import argparse
import math
import carla

def survey():
    parser = argparse.ArgumentParser()
    for name in ('road','lane','start','end'):
        parser.add_argument(name,type=int)
    parser.add_argument('--ray-offset',type=float,default=0.,
                        help='Start inside the lane at this offset toward the barrier (m)')
    args=parser.parse_args()
    client=carla.Client('localhost',2000)
    client.set_timeout(8)
    world=client.get_world()
    world.wait_for_tick(6)
    road=world.get_map()
    for i in range(args.start*10,args.end*10+1):
        wp=road.get_waypoint_xodr(args.road,args.lane,i/10)
        if not wp or wp.road_id!=args.road: continue
        if not 0 <= args.ray_offset < wp.lane_width/2:
            parser.error('Ray must start inside the lane')
        t=wp.transform
        def ray(z):
            a=t.transform(carla.Location(0,-args.ray_offset,z))
            b=t.transform(carla.Location(0,-2.65,z))
            hits=world.cast_ray(a,b)
            return min(((args.ray_offset+a.distance(h.location),str(h.label)) for h in hits),default=(9.,''))
        lower=[ray(h*.1) for h in range(1,21)]
        gap,label=min(lower)
        if gap<wp.lane_width/2: continue
        if gap==9.:
            # Survey the paved approach to the rail. Only use continuous road at grade.
            def paved(offset):
                a=t.transform(carla.Location(0,-offset,.6))
                hit=world.project_point(a,carla.Vector3D(0,0,-1),1.)
                return (hit and str(hit.label) in ('Roads','RoadLines') and
                        abs(hit.location.z-t.location.z)<.04)
            if not all(paved(wp.lane_width/2+.05*j) for j in range(14)): continue
            gap=wp.lane_width/2+.63
        elif label!='GuardRail': continue
        if any(ray(h*.1)[0]<2.65 for h in range(20,45)): continue
        q=t.transform(carla.Location(0,-wp.lane_width/2,0))
        print(q.x,-q.y,q.z,-math.radians(t.rotation.yaw),gap-wp.lane_width/2,flush=True)

if __name__=='__main__':
    survey()
