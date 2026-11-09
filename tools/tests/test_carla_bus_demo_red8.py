from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import sys
import threading

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_signal_timing import RouteSignalTimingProfile, route_signal_visits


def test_route_geometry_retains_repeated_intersection_visits_and_rejects_wrong_direction():
    first,second=Mock(id=1),Mock(id=2)
    for a in (first,second):a.get_group_traffic_lights.return_value=[first,second]
    reference=[dict(carla=dict(x=float(x),y=0.,z=0.),route_distance_m=float(x)) for x in range(120)]
    lines=[({},first,(10.,-2.,0.),(10.,2.,0.),[(1.,0.)]),
           ({},second,(100.,-2.,0.),(100.,2.,0.),[(1.,0.)]),
           ({},second,(50.,-2.,0.),(50.,2.,0.),[(-1.,0.)])]
    lights,visits=route_signal_visits(lines,reference)
    assert set(lights)=={1,2}
    assert [i for s,i in visits[(1,2)]]==[1,2]


def test_red_eight_seconds_is_independent_of_ros_planning_and_does_not_tick_world():
    profile=object.__new__(RouteSignalTimingProfile)
    profile.state=SimpleNamespace(Red='Red',Green='Green',Yellow='Yellow')
    light=Mock(id=1);light.is_frozen.return_value=True
    state=['Red'];light.get_state.side_effect=lambda:state[0]
    light.set_state.side_effect=lambda v:state.__setitem__(0,v)
    other=Mock(id=2);other.is_frozen.return_value=True;other.get_state.return_value='Red'
    profile.all_lights=[light,other];profile.lights={1:light,2:other}
    profile.expected={1:'Red',2:'Red'};profile.visits={(1,2):[(10.,1)]}
    profile.progress=0.;profile.length=200.;profile.report={};profile.error=None
    profile.groups={(1,2):dict(phase='Red',since=0.,deadline=8.,selected=1)}
    profile.stop_event=threading.Event();events=[]
    times=iter([7.95,8.,32.95,33.,35.95,36.,43.95,44.])
    profile.world=Mock()
    profile.world.wait_for_tick.side_effect=lambda timeout:SimpleNamespace(timestamp=SimpleNamespace(elapsed_seconds=next(times)))
    def event(name,**row):
        events.append(row)
        if row['transition_sim_time']==44.:profile.stop_event.set()
    profile.event=event;profile._run()
    assert profile.error is None
    assert [(e['previous'],e['phase'],e['previous_duration_s']) for e in events]==[
        ('Red','Green',8.),('Green','Yellow',25.),('Yellow','Red',3.),('Red','Green',8.)]
    other.set_state.assert_not_called()
    profile.world.tick.assert_not_called()
