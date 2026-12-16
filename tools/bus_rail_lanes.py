"""Add contiguous same-direction road width and adjacent centre to a CARLA rail survey."""
import sys, math
import carla

def annotate(rows,road,lane,half_width):
    client=carla.Client('localhost',2000)
    client.set_timeout(8)
    world=client.get_world()
    world.wait_for_tick(6)
    m=world.get_map()
    for line in rows:
        x,y,z,yaw,depth=map(float,line.split())
        wp=m.get_waypoint(carla.Location(x-math.sin(yaw),-y+math.cos(yaw),z))
        if not wp or wp.road_id!=road or wp.lane_id!=lane or wp.is_junction:continue
        width=wp.lane_width
        adjacent=0.
        nxt=wp.get_right_lane()
        while (nxt and nxt.lane_type==carla.LaneType.Driving and nxt.road_id==road
               and nxt.lane_id*lane>0 and not nxt.is_junction):
            if not adjacent: adjacent=width+nxt.lane_width/2
            width+=nxt.lane_width
            nxt=nxt.get_right_lane()
        if adjacent: print(x,y,z,yaw,depth,width,adjacent-half_width)

if __name__=='__main__':
    annotate(sys.stdin,int(sys.argv[1]),int(sys.argv[2]),float(sys.argv[3]))
