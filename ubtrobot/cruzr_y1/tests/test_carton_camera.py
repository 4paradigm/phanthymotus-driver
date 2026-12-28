"""The head camera as a measuring instrument, checked against the chessboard."""
import unittest

from carton_camera import Camera, CX, CY, PAD_TOP

# The head camera as measured on the robot on 2026-12-23.
CAMERA = Camera(1.581, 40.8, 0.4, 0.19)


class CameraTests(unittest.TestCase):
    def test_a_pixel_projected_to_the_floor_and_back_lands_on_itself(self):
        for pixel in ((100, 150), (323, 200), (500, 300), (250, 350), (420, 265)):
            ahead, left = CAMERA.ground(*pixel)
            self.assertIsNotNone(ahead)
            shown = CAMERA.project(ahead, left, -CAMERA.height)
            self.assertAlmostEqual(pixel[0], shown[0], delta=0.05)
            self.assertAlmostEqual(pixel[1] + PAD_TOP, shown[1], delta=0.05)

    def test_the_chessboard_appears_where_it_was_measured(self):
        # A board of 10 by 7 squares, 2.4 cm each, lay flat on the floor with
        # its centre 0.62 m from the robot's front edge and its long side
        # parallel to it. Its centre showed at (327.7, 327.0) in the camera's
        # own picture, 146 pixels below the centre of the picture.
        u, v = CAMERA.project(0.62 + CAMERA.front_offset, -0.06, -CAMERA.height)
        self.assertAlmostEqual(327.7, u, delta=12.0)
        self.assertAlmostEqual(327.0, v - PAD_TOP, delta=8.0)
        # Where the board showed is what fixes the tilt: 146 pixels below the
        # centre of the picture, with the floor 1.58 m down and 0.81 m ahead.
        self.assertAlmostEqual(146.4, v - PAD_TOP - CY, delta=8.0)

    def test_the_floor_starts_about_45_cm_ahead_of_the_front_edge(self):
        # With the camera 1.58 m up, looking down 40.8 degrees, 0.19 m behind the front edge.
        nearest = CAMERA.ground(323, 359)[0] - CAMERA.front_offset
        self.assertLess(nearest, 0.48)
        self.assertGreater(nearest, 0.42)
        # Near the top of the picture the floor is many metres away.
        self.assertGreater(CAMERA.ground(323, 10)[0], 5.0)

    def test_a_box_on_the_floor_is_measured_from_its_bounding_box(self):
        # A 0.51 m wide, 0.51 m deep, 0.22 m high box whose near face is 0.80 m
        # ahead of the camera. All eight corners are in view, as with a real
        # detector: the top of the picture is the far edge of the box's top.
        front = 0.80   # the box's near face, from the robot's front edge
        near = front + CAMERA.front_offset   # the same place, from the camera
        corners = [CAMERA.project(near, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.0, 0.22)]
        corners += [CAMERA.project(near + 0.51, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.22,)]
        bbox = [min(p[0] for p in corners), min(p[1] for p in corners), max(p[0] for p in corners), max(p[1] for p in corners)]
        box = CAMERA.measure_box(bbox, 0.51)
        self.assertAlmostEqual(0.80, box['distance_m'], delta=0.01)
        self.assertAlmostEqual(0.0, box['offset_m'], delta=0.01)
        self.assertAlmostEqual(0.51, box['width_m'], delta=0.01)
        self.assertAlmostEqual(0.22, box['height_m'], delta=0.01)

    def test_a_box_whose_depth_is_not_its_width(self):
        # 0.51 m wide, 0.30 m deep: the depth has to be told, a rectangle cannot show it.
        near = 0.80 + CAMERA.front_offset
        corners = [CAMERA.project(near, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.0, 0.22)]
        corners += [CAMERA.project(near + 0.30, left, up - CAMERA.height) for left in (-0.255, 0.255) for up in (0.22,)]
        bbox = [min(p[0] for p in corners), min(p[1] for p in corners), max(p[0] for p in corners), max(p[1] for p in corners)]
        box = CAMERA.measure_box(bbox, 0.30)
        self.assertAlmostEqual(0.51, box['width_m'], delta=0.01)
        self.assertAlmostEqual(0.22, box['height_m'], delta=0.01)

    def test_a_box_off_to_the_side_is_measured_there(self):
        near = 1.00 + CAMERA.front_offset
        corners = [CAMERA.project(near, left, up - CAMERA.height) for left in (-0.05, 0.45) for up in (0.0, 0.22)]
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

    def test_boxes_read_as_far_as_a_rule_puts_them_with_the_correction(self):
        # On the robot, a box 47 cm wide, 35 cm deep and 29 cm high was put at
        # three distances from the front edge and measured with a rule. These
        # are the rectangles the detector gave for it, and, without the
        # correction, how far it read each time.
        on_robot = Camera(1.581, 40.8, 0.4, 0.19)
        corrected = Camera(1.581, 40.8, 0.4, 0.19, distance_correction_m=0.035)
        for rule, rectangle, read in ((0.63, [287.8, 287.9, 400.2, 386.6], 0.593),
                                      (0.76, [282.2, 267.0, 386.5, 359.2], 0.734),
                                      (0.94, [289.0, 246.9, 386.2, 331.6], 0.896)):
            with self.subTest(rule=rule):
                self.assertAlmostEqual(read, on_robot.measure_box(rectangle, 0.35)['distance_m'], delta=0.002)
                after = corrected.measure_box(rectangle, 0.35)['distance_m']
                self.assertAlmostEqual(rule, after, delta=0.012)
        # The correction moves the sideways offset and the size of a box not at all.
        plain, fixed = on_robot.measure_box([287.8, 287.9, 400.2, 386.6], 0.35), corrected.measure_box([287.8, 287.9, 400.2, 386.6], 0.35)
        for key in ('offset_m', 'width_m', 'height_m'):
            self.assertAlmostEqual(plain[key], fixed[key], places=9)


if __name__ == '__main__':
    unittest.main()
