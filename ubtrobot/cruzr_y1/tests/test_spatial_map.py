"""ROS-free map geometry, fleet wire format and read-only lifecycle checks."""
from collections import deque
import json
import math
import struct
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

from canvas_lifecycle import CanvasCard
from external_ros import SnapshotBackend
from spatial_backend import SpatialBackend
from spatial_map import SpatialMapPlugin, grid_points, map_geometry, payload, tag_points, MARKER


def saved_map(uuid='m1', name='office'):
    return {'uuid':uuid, 'name':name, 'w':2, 'h':2, 'resolution':.5, 'origin':{'x':1.,'y':2.},
            'markers':[{'id':'vendor', 'name':'dock', 'position':{'x':1.,'y':3.},'rotation':.2}],
            'virtual_walls':[{'start':{'x':1.,'y':2.},'end':{'x':2.,'y':2.}}]}


def grid(sequence=1):
    return {'source_state':'running', 'sequence':sequence, 'width':2,'height':2,'resolution':.5,
            'data_bytes':bytes([0,100,255,50]), 'header':{'frame_id':'map'},
            'origin':{'position':{'x':1.,'y':2.,'z':0.},
                      'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}}}


def snapshot(uuid='m1'):
    return {'active_map_uuid':uuid, 'map':saved_map(uuid), 'maps':[{'uuid':uuid,'name':'office'}],
            'tags':[{'id':'driver', 'name':'desk','position':{'x':2.,'y':4.},'rotation':.3}]}


def pose(uuid='m1', **kwargs):
    return {'available':True,'map_uuid':uuid,'pose':{'position':{'x':1.2,'y':2.3},'rotation':.5},**kwargs}


def decode(raw):
    x,y,yaw,flags,count = struct.unpack_from('<fffBI',raw)
    end = 17+12*count
    length = struct.unpack_from('<I',raw,end)[0]
    assert len(raw) == end+4+length
    return (x,y,yaw,flags,count), json.loads(raw[end+4:])


class GeometryTests(unittest.TestCase):
    def test_tianyi_markers_have_pillar_and_filled_arrowhead(self):
        points=tag_points([{'x':0.,'y':0.,'yaw':0.}])
        self.assertEqual(len(MARKER),len(points))
        self.assertAlmostEqual(.82,max(p[2] for p in points))
        self.assertAlmostEqual(.55,max(p[0] for p in points))
        self.assertTrue(any(.3<x<.55 and abs(y)>.05 for x,y,z in points))
        self.assertLessEqual(len(tag_points([{'x':i,'y':0.,'yaw':0.} for i in range(2000)])),20000)

    def test_green_cone_and_tag_arrows_agree_in_renderer_coordinates(self):
        # Independently apply Three.js Y rotation to its +X cone. The mapping
        # renderer uses rotationY=-wireYaw and maps world +Y to screen -Z.
        for yaw in (0.,math.pi/2,math.pi,-math.pi/2,.7):
            with self.subTest(yaw=yaw):
                p=pose();p['pose']['rotation']=math.degrees(yaw)
                wire,_=payload(snapshot(),p,deque(),([],None,None))
                wire_yaw=decode(wire)[0][2]
                rotation=-wire_yaw
                cone=(math.cos(rotation),-math.sin(rotation))
                expected=(math.cos(yaw),-math.sin(yaw))
                self.assertAlmostEqual(expected[0],cone[0],places=6)
                self.assertAlmostEqual(expected[1],cone[1],places=6)
                arrow=tag_points([{'x':0.,'y':0.,'yaw':yaw}])
                tip=max(arrow,key=lambda p:p[0]*math.cos(yaw)+p[1]*math.sin(yaw))
                self.assertAlmostEqual(.55*expected[0],tip[0],places=6)
                self.assertAlmostEqual(.55*expected[1],-tip[1],places=6)

    def test_known_floor_and_obstacles_are_separate_unknown_is_blank(self):
        points,error = grid_points(grid(),saved_map())
        self.assertIsNone(error)
        self.assertEqual([(1.25,2.25,-.03),(1.75,2.25,.20),(1.75,2.75,.20)],points)

    def test_cell_centres_rotate_about_native_grid_origin(self):
        raw=grid();raw['origin']['orientation'].update(z=math.sin(math.pi/4),w=math.cos(math.pi/4))
        points,error=grid_points(raw,saved_map())
        self.assertAlmostEqual(.75,points[1][0])
        self.assertAlmostEqual(2.75,points[1][1])

    def test_geometry_frame_and_map_mismatch_are_not_overlaid(self):
        for change,error in [({'width':3,'data_bytes':bytes(6)},'geometry_mismatch'),
                             ({'resolution':.1},'geometry_mismatch'),
                             ({'header':{'frame_id':'odom'}},'frame_unverified')]:
            with self.subTest(change=change):
                points,reason=grid_points({**grid(),**change},saved_map())
                self.assertEqual([],points);self.assertIn(error,reason)

    def test_bad_grid_rejected_and_boundary_still_available(self):
        for change in ({'data_bytes':b'1'}, {'width':0}, {'width':True}, {'resolution':-1},
                       {'origin':{'position':{'x':0,'y':0},'orientation':{'x':0,'y':0,'z':0,'w':0}}}):
            with self.subTest(change=change),self.assertRaises((ValueError,KeyError)):
                grid_points({**grid(),**change},saved_map())
        points,bounds,error=map_geometry(saved_map(),{**grid(),'data_bytes':b''})
        self.assertTrue(points);self.assertEqual([1.,2.,1.,1.],bounds)
        self.assertIn('invalid_occupancy_grid',error)

    def test_no_grid_is_explicit_not_thumbnail_or_fake_floor(self):
        m={**saved_map(),'base_map':'http://untrusted/map.png','thumbnail':'pretend'}
        points,bounds,error=map_geometry(m)
        self.assertEqual('occupancy_grid_unavailable',error)
        self.assertTrue(all(p[2]==.12 for p in points))

    def test_point_budget_and_binary_envelope_match_tianyi(self):
        trajectory=deque(maxlen=400)
        wire,meta=payload(snapshot(),pose(),trajectory,map_geometry(saved_map(),grid()))
        header,decoded=decode(wire)
        self.assertAlmostEqual(1.2,header[0]);self.assertAlmostEqual(2.3,header[1])
        self.assertAlmostEqual(-math.radians(.5),header[2]);self.assertEqual(7,header[3])
        self.assertEqual(meta,decoded)
        self.assertTrue(meta['robot']['pose_available'])
        self.assertEqual(['factory','jetson_driver'],[t['source'] for t in meta['tags']])
        self.assertEqual(1,len(trajectory))
        wire,_=payload(snapshot(),pose(),trajectory,([(1.,2.,0.)]*160001,None,None))
        self.assertLessEqual(decode(wire)[0][4],80000)

    def test_reported_p0_p1_p2_native_degrees_convert_only_for_display(self):
        from copy import deepcopy
        s=snapshot()
        s['map']['markers']=[]
        s['tags']=[{'name':name,'position':{'x':x,'y':y},'rotation':angle} for name,x,y,angle in (
            ('P0',-.007605754304677248,-.002483135089278221,359.9636608889905),
            ('P1',-.36887499690055847,-.7577927112579346,266.1588220497117),
            ('P2',-.47651150822639465,-.15316356718540192,179.43387794941066))]
        original=deepcopy(s)
        p=pose();p['pose']['rotation']=s['tags'][0]['rotation']
        wire,meta=payload(s,p,deque(),([],None,None))
        self.assertEqual(original,s)
        expected=(-.0363391110095,-93.8411779502883,179.43387794941066)
        for tag,angle in zip(meta['tags'],expected):
            self.assertAlmostEqual(math.radians(angle),tag['yaw'])
        self.assertAlmostEqual(-math.radians(expected[0]),decode(wire)[0][2],places=6)
        self.assertGreater(math.cos(meta['tags'][0]['yaw']),.999)
        self.assertLess(math.sin(meta['tags'][1]['yaw']),-.99)
        self.assertLess(math.cos(meta['tags'][2]['yaw']),-.999)
        # No radians/degrees guessing for values smaller than 2pi.
        p['pose']['rotation']=1.
        _,meta=payload(s,p,deque(),([],None,None))
        self.assertAlmostEqual(math.pi/180,meta['robot']['yaw'])

    def test_untracked_wrong_map_and_bad_pose_are_never_current_position(self):
        for p in (pose(available=False),pose('other'),{},
                  {'available':True,'map_uuid':'m1','pose':{'position':{'x':float('nan'),'y':1},'rotation':0}}):
            with self.subTest(p=p):
                trajectory=deque()
                wire,meta=payload(snapshot(),p,trajectory,map_geometry(saved_map()))
                self.assertFalse(meta['robot']['pose_available'])
                self.assertEqual(0,len(trajectory));decode(wire)

    def test_invalid_tags_skipped_and_stationary_trajectory_not_duplicated(self):
        s=snapshot();s['tags'] += [{'position':{'x':float('inf'),'y':0}}]
        trajectory=deque(maxlen=400)
        for _ in range(3):
            _,meta=payload(s,pose(),trajectory,map_geometry(saved_map()))
        self.assertEqual(1,len(trajectory));self.assertEqual(2,len(meta['tags']))


class ReaderAndServiceTests(unittest.IsolatedAsyncioTestCase):
    async def test_saved_png_is_flipped_decoded_and_bound_to_uuid(self):
        from io import BytesIO
        from PIL import Image
        b=SpatialBackend(Mock(),Mock())
        b.find=Mock(return_value={**saved_map(),'base_map':'/download/image/m1.png'})
        image=Image.frombytes('L',(2,2),bytes([0,128,255,64]))
        out=BytesIO();image.save(out,format='PNG')
        with patch('urllib.request.build_opener') as opener:
            opener.return_value.open.return_value.__enter__.return_value.read.return_value=out.getvalue()
            decoded=b.saved_grid({'map_uuid':'m1'})
            self.assertEqual(bytes([0,75,100,255]),decoded['data_bytes'])
            self.assertEqual('m1',decoded['map_uuid'])
            self.assertEqual('http://192.168.1.4:8080/download/image/m1.png',opener.return_value.open.call_args.args[0])
            b.find.return_value['base_map']='http://untrusted/image.png'
            with self.assertRaises(ValueError):b.saved_grid({'map_uuid':'m1'})
    async def test_standard_grid_bytes_are_bounded_and_static_map_remains_readable(self):
        clock=[1.]
        backend=SnapshotBackend(clock=lambda:clock[0])
        raw=grid()
        message=Obj(header={'frame_id':'map'},data=[0,100,-1,50],
                    info=Obj(width=2,height=2,resolution=.5,origin=raw['origin']))
        backend.receive('map',message)
        clock[0]=100.
        out=await backend.dispatch('mapping.grid',{})
        self.assertEqual(raw['data_bytes'],out['data_bytes'])
        self.assertEqual('running',out['source_state']);self.assertEqual(99,out['receive_age_s'])
        message.info.width=4_000_001
        backend.receive('map',message)
        self.assertEqual(out['sequence'],(await backend.dispatch('mapping.grid',{}))['sequence'])

    async def test_missing_grid_reports_loading(self):
        from device import WorkerClient
        result=await SnapshotBackend().dispatch('mapping.grid',{})
        client=WorkerClient('http://127.0.0.1:18748',transport=lambda path,p:{'id':p['id'],'result':result})
        self.assertEqual('unavailable',client.call('mapping.grid')['source_state'])

    async def test_visual_map_only_reads_repository_and_driver_tags(self):
        rpc,tags=Mock(),Mock()
        tags.list.return_value=[{'name':'desk'}]
        def call(board,service,method,args=None):
            return {'value':'m1' if method=='GetActiveMapUuid' else [saved_map()]}
        rpc.call.side_effect=call
        b=SpatialBackend(rpc,Mock(),tags)
        out=b.call('spatial.visual_map',{})
        self.assertEqual('m1',out['map']['uuid']);self.assertEqual('desk',out['tags'][0]['name'])
        self.assertEqual({'GetActiveMapUuid','FindAllMaps'},{c.args[2] for c in rpc.call.call_args_list})
        with self.assertRaises(ValueError):b.call('spatial.visual_map',{'map_uuid':'missing'})


class CardTests(unittest.TestCase):
    def test_boot_does_not_publish_or_fetch_and_canvas_requires_start(self):
        worker=Mock();card=SpatialMapPlugin('test',worker,None)
        wrapped=CanvasCard(card)
        self.assertEqual('idle',wrapped.start()['state'])
        self.assertEqual('card_not_started: enable intelligent control first',
                         wrapped.dispatch('select_map',{'map_name':'office'})['error'])
        worker.call.assert_not_called()
        self.assertEqual([{'topic':'/test/controlled_spatial/map','format':'sensor/mapping'}],card.get_tool()['topic_out'])

    def test_selection_changes_display_only_and_clear_trajectory_is_local(self):
        worker=Mock();worker.call.return_value={'map_uuid':'m1'}
        card=SpatialMapPlugin('test',worker,None)
        card.trajectory.append((1.,2.))
        card.dispatch('select_map',{'map_name':'office'})
        worker.call.assert_called_once_with('spatial.resolve_map',map_name='office')
        self.assertEqual('m1',card.selected);self.assertFalse(card.trajectory)
        card.dispatch('select_map',{'map_name':''})
        self.assertIsNone(card.selected)
        card.dispatch('clear_trajectory',{})
        self.assertEqual(1,worker.call.call_count)
        for name in ([],1,'x'*129):
            self.assertEqual('error',card.dispatch('select_map',{'map_name':name})['state'])

    def run_poll(self, maps, grids):
        worker=Mock();card=SpatialMapPlugin('test',worker,None)
        frames=[];index=[0]
        def call(method,**params):
            i=index[0]
            if method=='spatial.visual_map':return maps[i]
            if method=='mapping.grid':return grids[i]
            if method=='spatial.get_pose':return pose(maps[i]['active_map_uuid'])
            raise AssertionError(method)
        worker.call.side_effect=call
        def publish(msg):
            frames.append(decode(bytes(msg.data))[1]);index[0]+=1
            if index[0]==len(maps):card.event.set()
        card.publisher=Mock();card.publisher.publish.side_effect=publish
        card.event.wait=Mock()
        ticks=iter(range(10,100,3))
        with patch.dict(sys.modules,{'std_msgs.msg':Obj(UInt8MultiArray=lambda:Obj(data=None))}), \
             patch('spatial_map.time.monotonic',side_effect=lambda:next(ticks)):
            card._poll()
        return frames

    def test_map_switch_clears_trajectory_and_does_not_relabel_old_pixels(self):
        maps=[snapshot(),snapshot('m2'),snapshot('m2')]
        frames=self.run_poll(maps,[grid(1),grid(1),grid(2)])
        self.assertTrue(frames[0]['grid_available'])
        self.assertFalse(frames[1]['grid_available'])
        self.assertTrue(frames[2]['grid_available'])
        self.assertEqual(1,frames[1]['trajectory_points'])

    def test_selected_inactive_map_has_no_current_grid_or_robot(self):
        s=snapshot();s['map']=saved_map('old','archive')
        frame=self.run_poll([s],[grid()])[0]
        self.assertFalse(frame['grid_available']);self.assertFalse(frame['robot']['pose_available'])

    def test_stop_timeout_blocks_restart_without_duplicate_thread(self):
        card=SpatialMapPlugin('test',Mock(),None)
        card.thread=Mock();card.thread.is_alive.return_value=True
        self.assertEqual('error',card.stop()['state'])
        self.assertEqual('error',card.dispatch('start',{})['state'])

    def test_ros_start_failure_cleans_up_and_can_be_retried(self):
        ros=Obj(ctx_core=object(),executor_core=Mock())
        card=SpatialMapPlugin('test',Mock(),ros)
        node=Mock();node.create_publisher.side_effect=RuntimeError('publisher_failed')
        with patch.dict(sys.modules,{'rclpy.node':Obj(Node=Mock(return_value=node)),
                                     'std_msgs.msg':Obj(UInt8MultiArray=object())}):
            self.assertEqual('error',card.dispatch('start',{})['state'])
        ros.executor_core.remove_node.assert_called_once_with(node)
        node.destroy_node.assert_called_once();self.assertIsNone(card.node)
        node.create_publisher.side_effect=None
        with patch.dict(sys.modules,{'rclpy.node':Obj(Node=Mock(return_value=node)),
                                     'std_msgs.msg':Obj(UInt8MultiArray=object())}), \
             patch('spatial_map.threading.Thread') as thread:
            self.assertEqual('running',card.dispatch('start',{})['state'])
        thread.return_value.start.assert_called_once()

    def test_reader_exception_surfaces_without_publishing_stale_frame(self):
        worker=Mock();card=SpatialMapPlugin('test',worker,None)
        def fail(*args,**kwargs):
            card.event.set();raise RuntimeError('map_service_unavailable')
        worker.call.side_effect=fail
        card.publisher=Mock();card._poll()
        self.assertEqual('map_service_unavailable',card.error)
        self.assertIsNone(card.latest);card.publisher.publish.assert_not_called()
