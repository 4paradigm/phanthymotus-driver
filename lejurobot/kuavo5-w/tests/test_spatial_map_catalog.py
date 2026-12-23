"""Preview discovers chassis maps without loading or relocalizing the robot."""
import tempfile
import json
import struct
import types
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from spatial_map import SpatialMap, encode_frame


class PreviewCatalogTests(unittest.TestCase):
    def test_grid_robot_tags_and_bounds_rotate_into_the_same_origin_frame(self):
        import math
        frame=encode_frame('new',struct.pack('<fff',1.,3.,0.),[1.,2.,1.,1.],
            [{'name':'P','x':1.,'y':3.,'yaw':math.pi/2}],['new'],
            {'x':1.,'y':3.,'yaw':math.pi/2}, {'x':1.,'y':2.,'yaw':math.pi/2})
        x,y,_=struct.unpack_from('<fff',frame,17)
        self.assertAlmostEqual(x,1.);self.assertAlmostEqual(y,0.)
        count=struct.unpack_from('<I',frame,13)[0];offset=17+12*count
        metadata=json.loads(frame[offset+4:])
        self.assertEqual(metadata['frame'],'mapping_origin')
        self.assertAlmostEqual(metadata['robot']['x'],1.)
        self.assertAlmostEqual(metadata['tags'][0]['x'],1.)
        self.assertAlmostEqual(metadata['tags'][0]['yaw'],0.)
        for value,expected in zip(metadata['boundary'],[0.,-1.,1.,1.]):
            self.assertAlmostEqual(value,expected)

    def test_unresolved_coordinates_are_not_drawn_as_valid_map_markers(self):
        frame=encode_frame('new',b'',[0.,0.,1.,1.],
            [{'name':'old','x':10.,'y':20.,'yaw':0.,'coordinate_state':'unresolved'}],['new'])
        count=struct.unpack_from('<I',frame,13)[0]
        self.assertEqual(count,0)
        offset=17+12*count
        size=struct.unpack_from('<I',frame,offset)[0]
        metadata=json.loads(frame[offset+4:offset+4+size])
        self.assertEqual(metadata['tags'],[])
        self.assertEqual(metadata['unresolved_tags'],['old'])

    def test_list_matches_chassis_union_and_selection_only_syncs(self):
        with tempfile.TemporaryDirectory() as directory:
            syncs = []
            archive = types.SimpleNamespace(root=Path(directory),
                client=types.SimpleNamespace(maps=lambda:[{'fileName':'new.pgm'}, {'fileName':'old.pgm'}]),
                sync=syncs.append)
            preview = SpatialMap(None, 'test', archive, None, None)
            with patch.object(preview, 'snapshots', return_value={'local':None, 'old':None}), \
                    patch.object(preview, '_start_locked') as start:
                self.assertEqual(preview.dispatch('list_maps', {})['maps'], ['local','new','old'])
                self.assertEqual(syncs, [])
                result = preview.dispatch('select_map', {'map_name':'new'})
                self.assertEqual(result, {'state':'completed', 'selected_map':'new'})
                self.assertEqual(syncs, ['new'])
                self.assertEqual(preview.selected, 'new')
                start.assert_called_once()

    def test_selection_starts_idle_preview_switches_frames_and_resumes_after_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            frames=[]
            condition=threading.Condition()
            def publish(message):
                count=struct.unpack_from('<I',message.data,13)[0]
                metadata=json.loads(bytes(message.data)[17+12*count+4:])
                with condition:
                    frames.append(metadata['active_map']);condition.notify_all()
            publisher=types.SimpleNamespace(publish=publish)
            node=types.SimpleNamespace(create_publisher=lambda *args:publisher,
                                       destroy_publisher=lambda pub:None)
            archive=types.SimpleNamespace(root=Path(directory),sync=lambda name:None,
                client=types.SimpleNamespace(maps=lambda:[{'fileName':'new.pgm'},{'fileName':'old.pgm'}]))
            store=types.SimpleNamespace(tags=lambda identity:[],state=lambda key:None)
            preview=SpatialMap(node,'test',archive,store,lambda active:iter(()))
            messages=types.ModuleType('std_msgs.msg')
            messages.UInt8MultiArray=type('UInt8MultiArray',(),{})
            snapshots={name:('v',Path(directory),1) for name in ('new','old')}
            def wait_for(name):
                with condition:
                    self.assertTrue(condition.wait_for(lambda:bool(frames) and frames[-1]==name,2))
            with patch.dict(sys.modules,{'std_msgs':types.ModuleType('std_msgs'),'std_msgs.msg':messages}), \
                    patch.object(preview,'snapshots',return_value=snapshots), \
                    patch('spatial_map.read_snapshot',side_effect=lambda name,*args:((name,'fingerprint'),b'',[0,0,1,1])):
                try:
                    preview.dispatch('select_map',{'map_name':'old'});wait_for('old')
                    thread=preview.thread
                    preview.dispatch('select_map',{'map_name':'new'});wait_for('new')
                    self.assertIs(preview.thread,thread)
                    preview.dispatch('stop',{})
                    self.assertIsNone(frames[-1])
                    self.assertFalse(preview.dispatch('info',{})['pose_available'])
                    preview.dispatch('select_map',{'map_name':'old'});wait_for('old')
                    self.assertTrue(preview.running)
                    self.assertIs(preview.thread,thread)
                    self.assertEqual(preview.dispatch('info',{})['displayed_map'],'old')
                finally:preview.close()

    def test_sync_failure_is_not_misreported_as_a_missing_map(self):
        with tempfile.TemporaryDirectory() as directory:
            def sync(name):
                raise InterruptedError('mapping_in_progress')
            archive = types.SimpleNamespace(root=Path(directory),
                client=types.SimpleNamespace(maps=lambda:[{'fileName':'new.pgm'}]), sync=sync)
            preview = SpatialMap(None, 'test', archive, None, None)
            reply = preview.dispatch('select_map', {'map_name':'new'})
            self.assertEqual(reply['error'], 'map_preview_sync_failed')
            self.assertIsNone(preview.selected)
            self.assertEqual(preview.dispatch('list_maps', {})['maps'], ['new'])
