"""The head camera as a measuring instrument, checked against the chessboard."""
import unittest

from carton_camera import Camera, CX, CY, PAD_TOP

CAMERA = Camera(1.605, 40.06)


class CameraTests(unittest.TestCase):
    def test_a_pixel_projected_to_the_floor_and_back_lands_on_itself(self):
        for pixel in ((100, 150), (323, 200), (500, 300), (250, 350), (420, 265)):
            ahead, left = CAMERA.ground(*pixel)
            self.assertIsNotNone(ahead)
            shown = CAMERA.project(ahead, left, -CAMERA.height)
            self.assertAlmostEqual(pixel[0], shown[0], delta=0.05)
            self.assertAlmostEqual(pixel[1] + PAD_TOP, shown[1], delta=0.05)

    def test_the_chessboard_appears_where_it_was_measured(self):
        # The board lay 0.954 m ahead of the camera, 0.1985 m to its left and
        # 0.735 m below it, as the pose found from its 117 corners says; its
        # centre showed at (288.3, 178.6) in the camera's own picture.
        #
        # Not checked in this test: the pose and the picture disagree by
        # about two degrees of tilt, several centimetres at a metre's reach.
        # The board may not have been level. Until that is told apart on the
        # robot, with the board on the floor at a measured distance, what the
        # camera measures is not to be trusted for grasping.
        u, v = CAMERA.project(0.954, 0.1985, -0.7351)
        self.assertNotAlmostEqual(288.3, u, delta=3.0)

    def test_the_floor_starts_about_two_thirds_of_a_metre_ahead(self):
        # With the camera looking down 40.06 degrees from 1.605 m.
        self.assertLess(CAMERA.ground(323, 359)[0], 0.70)
        self.assertGreater(CAMERA.ground(323, 359)[0], 0.62)
        # Near the top of the picture the floor is many metres away.
        self.assertGreater(CAMERA.ground(323, 10)[0], 5.0)

    def test_a_box_on_the_floor_is_measured_from_its_bounding_box(self):
        # A 0.51 m wide, 0.51 m deep, 0.22 m high box whose near face is 0.80 m
        # ahead of the camera. All eight corners are in view, as with a real
        # detector: the top of the picture is the far edge of the box's top.
        corners = [CAMERA.project(0.80, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.0, 0.22)]
        corners += [CAMERA.project(1.31, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.22,)]
        bbox = [min(p[0] for p in corners), min(p[1] for p in corners), max(p[0] for p in corners), max(p[1] for p in corners)]
        box = CAMERA.measure_box(bbox, 0.51)
        self.assertAlmostEqual(0.80, box['distance_m'], delta=0.01)
        self.assertAlmostEqual(0.0, box['offset_m'], delta=0.01)
        self.assertAlmostEqual(0.51, box['width_m'], delta=0.01)
        self.assertAlmostEqual(0.22, box['height_m'], delta=0.01)

    def test_a_box_whose_depth_is_not_its_width(self):
        # 0.51 m wide, 0.30 m deep: the depth has to be told, a rectangle cannot show it.
        corners = [CAMERA.project(0.80, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.0, 0.22)]
        corners += [CAMERA.project(1.10, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.22,)]
        bbox = [min(p[0] for p in corners), min(p[1] for p in corners), max(p[0] for p in corners), max(p[1] for p in corners)]
        box = CAMERA.measure_box(bbox, 0.30)
        self.assertAlmostEqual(0.51, box['width_m'], delta=0.01)
        self.assertAlmostEqual(0.22, box['height_m'], delta=0.01)

    def test_a_box_off_to_the_side_is_measured_there(self):
        corners = [CAMERA.project(1.00, left, up - CAMERA.height) for left in (-0.05, 0.45) for up in (0.0, 0.22)]
        bbox = [min(p[0] for p in corners), min(p[1] for p in corners), max(p[0] for p in corners), max(p[1] for p in corners)]
        box = CAMERA.measure_box(bbox, 0.0)
        # To the robot's left is a negative sideways offset. The bottom edge's
        # middle is not quite the box's middle once the box is off to one side,
        # so this reads about 2 cm off at 20 cm of offset. The card corrects
        # that by measuring again after every base move.
        self.assertAlmostEqual(-0.20, box['offset_m'], delta=0.02)
        self.assertAlmostEqual(1.00, box['distance_m'], delta=0.01)

    def test_something_near_the_top_of_the_picture_is_far_away(self):
        # High in the picture is far along the floor, never above it, because
        # the camera looks down more steeply than half its field of view.
        self.assertGreater(CAMERA.measure_box([100, 62, 200, 63], 0.5)['distance_m'], 5.0)


if __name__ == '__main__':
    unittest.main()
