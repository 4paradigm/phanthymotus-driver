"""Observed objects block swept solid hand motion; unobserved space is ignored."""
import math
from pathlib import Path
import sys
from unittest.mock import Mock
import numpy as np
import pytest
from scipy.interpolate import BPoly
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'franka/fr3')]
from franka.fr3.pick_place.grasp_obstacles import Guard,from_points,CELL
from franka.fr3.pick_place.hand_collision import solid_boxes,frame,vertices
from franka.fr3.pick_place.planning import rigid,rotation


def box(kind='finger',half=(.01,.01,.01)):
    return dict(kind=kind,center=[0,0,0],axes=np.eye(3).tolist(),half=list(half))


def field(centre=(0,0,.05),half=(.02,.02,.05),kind=0):
    return dict(axes=np.eye(3).tolist(),origin=[0,0,0],centres=[list(centre)],
                half=[list(half)],kinds=[kind],margin=.008)


@pytest.mark.parametrize('kind,word',[(0,'GRASP_OBSTACLE'),(2,'target_housing')])
def test_solid_housing_rejects_neighbour_and_target(kind,word):
    guard=Guard(field(kind=kind),[box('housing')])
    with pytest.raises(ValueError,match=word): guard.check(rigid(np.eye(3),[0,0,.05]),'descend')
    assert guard.last_contact['hand_part']=='housing'
    assert guard.last_contact['obstacle_centre_base_mm']==[0.,0.,50.]
    assert guard.check(rigid(np.eye(3),[.10,0,.05]),'descend')>0


def test_fingers_can_touch_only_the_selected_source():
    ee=rigid(np.eye(3),[0,0,.05])
    Guard(field(kind=2),[box()]).check(ee,'descend')
    for kind in (0,):
        with pytest.raises(ValueError): Guard(field(kind=kind),[box()]).check(ee,'descend')


def test_rotated_solids_and_nonvertex_intersection():
    # Small obstacle wholly within the housing: vertex-only tests miss this.
    guard=Guard(field(half=(.001,.001,.001)),[box('housing',(.05,.02,.02))])
    with pytest.raises(ValueError): guard.check(rigid(rotation((0,0,1),math.pi/3),[0,0,.05]),'approach')
    f=field(centre=(.05,.05,.05),half=(.003,.003,.01));f['axes']=rotation((0,0,1),math.pi/4).tolist()
    with pytest.raises(ValueError): Guard(f,[box()]).check(rigid(np.eye(3),[.05,.05,.05]),'descend')


def test_continuous_curve_detects_midway_collision_with_clear_endpoints():
    guard=Guard(field(),[box()])
    model=Mock();model.pose.side_effect=lambda q:rigid(np.eye(3),[q[0],0,.05])
    curve=BPoly(np.array([[-.1],[.1]])[:,None,:],[0,1])
    guard.check(model.pose(curve(0)),'descend');guard.check(model.pose(curve(1)),'descend')
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'): guard.check_curve(model,curve,'descend',lambda:None)
    model.pose.side_effect=lambda q:rigid(np.eye(3),[q[0],.10,.05])
    assert guard.check_curve(model,curve,'descend',lambda:None)>0


def test_bowed_curve_is_not_checked_only_at_ends():
    guard=Guard(field(),[box()])
    model=Mock();model.pose.side_effect=lambda q:rigid(np.eye(3),[q[0],0,.05])
    curve=BPoly(np.array([[.10],[-.10],[.10]])[:,None,:],[0,1])
    with pytest.raises(ValueError): guard.check_curve(model,curve,'lift',lambda:None)


def cloud_scene():
    x,y=np.mgrid[-.21:.211:.002,-.21:.211:.002]
    points=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))
    scene=dict(centre_base_mm=[0,0,15],diameter_mm=30,height_mm=30,
               table_point_base_mm=[0,0,0],table_normal_base=[0,0,1],
               footprint_base_mm=[[-15,-15,15],[15,-15,15],[15,15,15],[-15,15,15]])
    source=points[np.all(np.abs(points[:,:2])<.014,axis=1)].copy();source[:,2]=.03
    return np.vstack((points,source)),scene


def test_depth_columns_extrude_lip_downwards_and_block_fingers():
    points,scene=cloud_scene()
    # Just the top of a wall is observed, descent at half its height still collides.
    wall=np.array([[x,y,.10]for x in np.arange(.08,.094,.002)for y in np.arange(-.04,.04,.002)])
    f=from_points(np.vstack((points,wall)),scene)
    guard=Guard(f,[box()])
    with pytest.raises(ValueError,match='neighbour'):guard.check(rigid(np.eye(3),[.085,0,.05]),'descend')
    assert f['diagnostics']['obstacle_columns']>0
    guard.check(rigid(np.eye(3),[-.085,0,.05]),'descend')


def test_missing_depth_is_ignored_without_creating_an_obstacle():
    points,scene=cloud_scene()
    points=points[~((points[:,0]>.06)&(points[:,0]<.12)&(np.abs(points[:,1])<.05))]
    f=from_points(points,scene)
    Guard(f,[box()]).check(rigid(np.eye(3),[.085,0,.15]),'descend')
    assert f['diagnostics']['unknown_columns']==0
    assert f['diagnostics']['unmeasured_cells_ignored']>0
    assert f['diagnostics']['unknown_space_policy']=='ignore'


def test_nearby_object_is_not_swallowed_by_target_exemption():
    points,scene=cloud_scene()
    neighbour=np.array([[x,y,.04]for x in np.arange(.025,.038,.002)for y in np.arange(-.01,.01,.002)])
    f=from_points(np.vstack((points,neighbour)),scene)
    with pytest.raises(ValueError,match='neighbour'):
        Guard(f,[box(half=(.003,.003,.003))]).check(rigid(np.eye(3),[.03,0,.025]),'descend')
    Guard(f,[box(half=(.003,.003,.003))]).check(rigid(np.eye(3),[0,0,.025]),'descend')


def test_solid_swept_boxes_cover_existing_mesh_and_actual_sdk_tcp():
    measured=rigid(rotation((0,0,1),.2),[.02,-.01,.12])
    ee_hand=frame({},measured.flatten(order='F'))
    expected=np.linalg.solve(measured,rigid(rotation((0,0,1),-math.pi/4),[0,0,0]))
    np.testing.assert_allclose(ee_hand,expected)
    boxes=solid_boxes(ee_hand);points=vertices(ee_hand)
    covered=np.zeros(len(points),bool)
    for b in boxes: covered|=np.all(np.abs((points-b['center'])@np.asarray(b['axes']))<=np.asarray(b['half'])+1e-10,axis=1)
    assert covered.all()


def test_legacy_unknown_entries_are_ignored_but_observed_solids_remain():
    ee=rigid(np.eye(3),[0,0,.05])
    Guard(field(kind=1),[box('housing')]).check(ee,'approach')
    f=field();f['centres'].append([0,0,.05]);f['half'].append([.01]*3);f['kinds'].append(1)
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'):
        Guard(f,[box('housing')]).check(ee,'approach')


def test_worker_receives_guard_and_rejects_same_collision_as_local():
    import io,json,time,copy
    from contextlib import redirect_stdout
    from types import SimpleNamespace
    from franka.fr3.pick_place import spline_worker
    from franka.fr3.pick_place.kinematics import Kinematics
    from franka.fr3.pick_place.remote_execution import RemoteExecution
    worker_state={}
    def call(source,request,timeout):
        output=io.StringIO()
        with redirect_stdout(output):
            exec(source,dict(worker_state=worker_state,json=json,request=json.loads(json.dumps(request))))
        return json.loads(next(x[11:]for x in output.getvalue().splitlines()if x.startswith('FR3_RESULT ')))
    q=[0.,-.3,0.,-1.5,0.,1.5,0.]
    execution=RemoteExecution.__new__(RemoteExecution)
    execution.arm=SimpleNamespace(call=call)
    execution.q,execution.active=q,{}
    execution.profile,execution.scene,execution.visible_surface={},None,None
    execution.options,execution.hand_points={'speed_deg_s':8.},np.zeros((1,3))
    execution.deadline,execution.planning_deadline=time.monotonic()+15,None
    execution.check=lambda:None
    execution.model=Kinematics(q,np.eye(4))
    execution.hand_boxes=[box()]
    execution.open_hand_boxes=execution.hand_boxes
    execution.obstacle_field=field(centre=execution.model.pose(q)[:3,3])
    execution.obstacle_guard=Guard(execution.obstacle_field,execution.hand_boxes)
    plan=dict(code=1,succeeded=True,joint_names=[f'fr3_joint{i}'for i in range(1,8)],points=[
        dict(positions=q,velocities=[],accelerations=[],time_ns=0),
        dict(positions=[.01,*q[1:]],velocities=[],accelerations=[],time_ns=10**9)])
    spline_worker.load(execution.arm)
    spline_worker.initialize(execution,{'O_T_EE':np.eye(4).flatten(order='F').tolist()})
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'):
        execution.build_trajectory('approach',q,copy.deepcopy(plan),False,False)
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'):
        spline_worker.checked_spline(execution,'approach',q,copy.deepcopy(plan),False,False)


def test_measured_pose_guard_blocks_command_before_controller_move():
    import time
    from threading import Event
    from franka.fr3.pick_place.remote_execution import RemoteExecution
    execution=RemoteExecution.__new__(RemoteExecution)
    q=[0.]*7
    execution.active=dict(cancel=Event(),owner='test')
    execution.deadline,execution.planning_deadline=time.monotonic()+10,None
    execution.arm,execution.hand=Mock(),Mock()
    execution.idle=lambda:dict(q=q)
    execution.opening=.08
    collision_pose=rigid(np.eye(3),[0,0,.05])
    execution.fresh=lambda session:dict(width=.08,is_grasped=False) if session is execution.hand else dict(O_T_EE=collision_pose.flatten(order='F').tolist())
    execution.options={'speed_deg_s':5}
    execution.obstacle_guard=Guard(field(),[box()])
    execution.open_obstacle_guard=execution.obstacle_guard
    trajectory=dict(joint_names=[f'fr3_joint{i}'for i in range(1,8)],points=[dict(positions=q)],
                    segments=[(1.,np.zeros((6,7)).tolist())],grasp_scene_guard=True)
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'):
        execution.move_remote(('descend',trajectory))
    execution.arm.local.move_timed.assert_not_called()


def test_full_depth_build_permits_clear_descent_and_detects_added_wall():
    from franka.fr3.pick_place.grasp_obstacles import build
    intr=dict(width=320,height=240,fx=200.,fy=200.,ppx=159.5,ppy=119.5,coeffs=[0]*5)
    camera=rigid(rotation((1,0,0),math.pi),[0,0,.5])
    depth=np.full((240,320),500,np.uint16)
    yy,xx=np.mgrid[:240,:320]
    source=(np.abs(xx-159.5)<6)&(np.abs(yy-119.5)<6)
    depth[source]=470
    scene=dict(centre_base_mm=[0,0,15],diameter_mm=30,height_mm=30,
               table_point_base_mm=[0,0,0],table_normal_base=[0,0,1],
               footprint_base_mm=[[-15,-15,15],[15,-15,15],[15,15,15],[-15,15,15]])
    obs=dict(metadata=dict(O_T_EE=camera.flatten(order='F').tolist(),calibration=dict(rgb_intrinsics=intr)))
    boxes=solid_boxes(frame({}))
    f=build(obs,scene,dict(EE_T_camera=np.eye(4).tolist()),depth,boxes)
    guard=Guard(f,boxes)
    for z in np.linspace(.15,.03,30):guard.check(rigid(rotation((1,0,0),math.pi),[0,0,z]),'descend')
    # Partial descent above a well-observed table is clear. A nearby wall blocks it.
    depth[(np.abs(xx-159.5)<12)&(yy>85)&(yy<95)]=420
    f=build(obs,scene,dict(EE_T_camera=np.eye(4).tolist()),depth,boxes)
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'):
        Guard(f,boxes).check(rigid(rotation((1,0,0),math.pi),[0,0,.05]),'descend')


@pytest.mark.parametrize('mode',['missing','occluded','out_of_view'])
def test_unobserved_space_does_not_reject_grasp_but_visible_neighbour_still_does(mode):
    points,scene=cloud_scene()
    if mode=='out_of_view':
        points=points[points[:,0]<.025]
    else:
        # Missing and occluded space have no returns in this local region.
        points=points[~((points[:,0]>.04)&(points[:,0]<.15)&(np.abs(points[:,1])<.06))]
    f=from_points(points,scene)
    guard=Guard(f,[box()])
    guard.check(rigid(np.eye(3),[.085,0,.05]),'descend')
    wall=np.array([[x,y,.08]for x in np.arange(.08,.094,.002)for y in np.arange(-.04,.04,.002)])
    f=from_points(np.vstack((points,wall)),scene)
    with pytest.raises(ValueError,match='GRASP_OBSTACLE'):
        Guard(f,[box()]).check(rigid(np.eye(3),[.085,0,.05]),'descend')


def test_target_surface_outside_projected_outline_stays_target_not_neighbour():
    points,scene=cloud_scene()
    # Real target points extend just beyond its mid-height projected footprint.
    fringe=np.array([[x,y,.03]for x in np.arange(.014,.020,.001)for y in np.arange(-.01,.011,.001)])
    source=np.vstack((points[points[:,2]>.008],fringe))
    scene['visible_surface_base_mm']=(source*1000).tolist()
    f=from_points(np.vstack((points,fringe)),scene)
    assert f['diagnostics']['target_ownership']=='observed_target_surface'
    assert f['diagnostics']['obstacle_columns']==0
    Guard(f,[box()]).check(rigid(np.eye(3),[.017,0,.03]),'descend')
    with pytest.raises(ValueError,match='target_housing'):
        Guard(f,[box('housing')]).check(rigid(np.eye(3),[.017,0,.03]),'descend')


def test_real_neighbour_is_kept_even_when_sharing_a_target_grid_cell():
    points,scene=cloud_scene()
    scene['visible_surface_base_mm']=(points[points[:,2]>.008]*1000).tolist()
    # Distinct observed geometry 4 mm above the selected surface, same XY cell.
    neighbour=np.array([[.004,.004,.034],[.005,.005,.034]])
    f=from_points(np.vstack((points,neighbour)),scene)
    assert f['diagnostics']['mixed_object_cells']>0
    assert f['diagnostics']['obstacle_columns']>0
    with pytest.raises(ValueError,match='neighbour'):
        Guard(f,[box()]).check(rigid(np.eye(3),[.004,.004,.034]),'descend')


def test_close_neighbour_is_not_absorbed_by_target_surface_association():
    points,scene=cloud_scene()
    scene['visible_surface_base_mm']=(points[points[:,2]>.008]*1000).tolist()
    neighbour=np.array([[x,y,.03]for x in np.arange(.024,.032,.001)for y in np.arange(-.01,.011,.001)])
    f=from_points(np.vstack((points,neighbour)),scene)
    with pytest.raises(ValueError,match='neighbour'):
        Guard(f,[box(half=(.002,.002,.002))]).check(rigid(np.eye(3),[.027,0,.03]),'descend')
def test_single_frame_depth_spike_requires_two_measured_contradictions():
    from franka.fr3.pick_place.grasp_obstacles import _transient_near_returns

    measured = np.full((9, 9), 650, dtype=np.uint16)
    measured[2, 2] = 510                 # Isolated transient foreground point.
    measured[5:7, 5] = 530               # Narrow, spatially supported feature.
    measured[2, 6] = 550                 # Narrow, temporally supported feature.
    measured[7, 2] = 545                 # The older frames have no measurement here.
    before = np.full_like(measured, 650)
    before[2, 6] = 551
    before[7, 2] = 0
    after = before.copy()
    result = _transient_near_returns(measured, [before, after])
    assert np.argwhere(result).tolist() == [[2, 2]]
    assert not _transient_near_returns(measured, [before]).any()


def test_vop_box_support_extends_only_to_consistent_adjacent_target_pixels():
    from franka.fr3.pick_place.grasp_obstacles import _target_pixel_support

    depth = np.full((20, 20), 550, dtype=np.uint16)
    depth[10, 11] = 553
    depth[11, 10] = 540
    scene = dict(target_pixel=[10, 10], visible_surface_pixels=np.array([[10, 10], [16, 16]]))
    box = dict(position=[0, 0], bbox=[7, 7, 13, 13], confidence=.7)
    y, x = np.array([[10, 11, 10, 16], [11, 10, 13, 17]])
    actual = _target_pixel_support(dict(object_boxes=[box]), scene, depth, y, x)
    assert actual.tolist() == [True, False, False, False]
    assert _target_pixel_support({}, scene, depth, y, x) is None


@pytest.mark.parametrize("part", ["finger", "housing"])
@pytest.mark.parametrize("kind", [0, 3])
def test_neighbour_and_wall_use_one_mm(part, kind):
    hand = box(part)
    near = rigid(np.eye(3), [.0305, 0, .05])
    clear = rigid(np.eye(3), [.032, 0, .05])
    neighbour = Guard(field(kind=kind), [hand])
    with pytest.raises(ValueError, match="1 mm"):
        neighbour.check(near, "descend")
    assert neighbour.check(clear, "descend") > 0
