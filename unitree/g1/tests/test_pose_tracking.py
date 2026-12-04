import unittest

from pose_3d.tracking import PersonTracks


class TrackingTest(unittest.TestCase):
    def test_track_ids_survive_misses_and_slow_frames(self):
        tracks = PersonTracks()
        a, b = tracks.update([(.2, .4), (.8, .4)], 10.)
        self.assertEqual(tracks.update([(.79, .4), (.21, .4)], 10.1), [b, a])
        self.assertEqual(tracks.update([(.78, .4)], 10.2), [b])
        self.assertEqual(tracks.update([], 10.3), [])
        self.assertEqual(tracks.update([(.22, .4), (.77, .4)], 11.1), [a, b])
        self.assertNotIn(a, tracks.update([(.22, .4)], 13.1))

    def test_crossing_does_not_allocate_new_ids_each_frame_or_reassign_the_operator(self):
        tracks = PersonTracks()
        a, b = tracks.update([(.40, .4), (.60, .4)], 10.)
        self.assertEqual(tracks.update([(.48, .4), (.52, .4)], 10.1), [a, b])
        for stamp in (10.2, 10.3, 10.4):
            self.assertEqual(tracks.update([(.49, .4), (.51, .4)], stamp), [None, None])
        c, d = tracks.update([(.43, .4), (.57, .4)], 10.5)
        self.assertEqual([c, d], [3, 4])

    def test_distant_bystander_does_not_take_missing_persons_id(self):
        tracks = PersonTracks()
        first, = tracks.update([(.2, .4)], 10.)
        tracks.update([], 10.1)
        other, = tracks.update([(.75, .4)], 10.2)
        self.assertNotEqual(first, other)
        self.assertEqual(tracks.update([(.76, .4), (.20, .4)], 10.3), [other, first])

    def test_single_selected_person_reconnects_only_on_consistent_appearance(self):
        tracks = PersonTracks()
        shirt = (.18, [(80, 120, 140)] * 4)
        other_shirt = (.18, [(170, 130, 70)] * 4)
        operator, = tracks.update([(.48, .40)], 10, clothing=shirt)
        tracks.update([], 10.1, selected=operator)
        self.assertEqual(tracks.update([(.67, .40)], 12.0, selected=operator,
                                       clothing=other_shirt), [None])
        self.assertEqual(tracks.update([(.67, .40)], 12.3, selected=operator,
                                       clothing=shirt), [operator])
        tracks.update([], 13, selected=operator)
        self.assertNotEqual(tracks.update([(.67, .40)], 18, selected=operator,
                                          clothing=shirt), [operator])

    def test_multiplayer_scene_cancels_solitary_recovery(self):
        tracks = PersonTracks()
        shirt = (.18, [(80, 120, 140)] * 4)
        operator, = tracks.update([(.48, .40)], 10, clothing=shirt)
        tracks.update([(.48, .40), (.8, .40)], 10.1, selected=operator)
        self.assertNotEqual(tracks.update([(.70, .40)], 12.5, selected=operator,
                                          clothing=shirt), [operator])
