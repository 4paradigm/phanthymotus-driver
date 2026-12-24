"""The head camera as a measuring instrument.

With the camera's inner parameters (kept by the robot), where it is mounted
(height above the floor and how far it looks down), and a box that stands on
the floor, a box seen in the picture can be measured: how far ahead it is,
how far to the side, how wide and how high.
"""
import math

# From the robot's calibration record for the head camera, colour stream.
FX, FY = 346.1806335449219, 346.13494873046875
CX, CY = 322.8657531738281, 180.64019775390625
DISTORTION = (0.005291562061756849, -0.04446958750486374, 0.00011823677050415426,
              0.00020730923279188573, 0.030948089435696602)
PICTURE_WIDTH, PICTURE_HEIGHT = 640, 360
# The camera card pads the picture to 640x480 before the detector sees it.
PAD_TOP = 60


class Camera:
    def __init__(self, height_m, pitch_down_deg, yaw_deg=0.0, front_offset_m=0.0, sideways_offset_m=0.0,
                 distance_correction_m=0.0):
        self.height = float(height_m)
        self.pitch = math.radians(float(pitch_down_deg))
        self.yaw = math.radians(float(yaw_deg))
        # Where the camera sits relative to the robot's front edge: behind it,
        # and to the side of the robot's centre line (positive to the left).
        self.front_offset = float(front_offset_m)
        self.sideways_offset = float(sideways_offset_m)
        # How much further away boxes are than where the bottom edge of their
        # rectangle puts them. The detector draws its rectangle round what it
        # takes to be the box, and its bottom edge falls a few rows below the
        # edge where the box meets the floor, taking in a little of the floor.
        # A lower row is a nearer point, so boxes read as nearer than they
        # are, by about the same amount at every distance. Measured on the
        # robot with a rule: add it, as a positive distance.
        self.distance_correction = float(distance_correction_m)

    def undistort(self, u, v):
        """Pixel to undistorted pixel, undoing the lens distortion."""
        k1, k2, p1, p2, k3 = DISTORTION
        x, y = (u - CX) / FX, (v - CY) / FY
        x0, y0 = x, y
        for _ in range(20):
            r2 = x * x + y * y
            radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
            dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
            x = (x0 - dx) / radial
            y = (y0 - dy) / radial
        return CX + x * FX, CY + y * FY

    def ray(self, u, v):
        """Direction of the ray through a pixel, in the camera's frame."""
        x, y = self.undistort(u, v)
        return ((x - CX) / FX, (y - CY) / FY, 1.0)

    def to_robot(self, direction):
        """A camera-frame direction as (ahead, left, up) from the camera."""
        x, y, z = direction
        ahead = z * math.cos(self.pitch) - y * math.sin(self.pitch)
        up = -z * math.sin(self.pitch) - y * math.cos(self.pitch)
        left = -x
        # A camera that is turned slightly about the vertical.
        ahead, left = ahead * math.cos(self.yaw) - left * math.sin(self.yaw), ahead * math.sin(self.yaw) + left * math.cos(self.yaw)
        return ahead, left, up

    def ground(self, u, v):
        """Where the ray through a pixel meets the floor: (ahead, left) in metres
        from the point below the camera, or None when the ray does not come down."""
        ahead, left, up = self.to_robot(self.ray(u, v))
        if up >= -1e-9:
            return None
        distance = self.height / -up
        return ahead * distance, left * distance

    def range(self, u, v):
        """Distance along the ray through a pixel to where it meets the floor."""
        ahead, left, up = self.to_robot(self.ray(u, v))
        return None if up >= -1e-9 else self.height / -up

    def measure_box(self, bbox, depth_m):
        """A box standing on the floor, from its bounding box in the detector's picture.

        A box seen from above shows its top as well as its near face, and the
        rectangle the detector gives covers both. Its bottom edge is where the
        near face meets the floor, so that edge gives the distance and the
        sideways offset. Its top edge is the far edge of the top, and how far
        that is above the floor depends on how deep the box is, which a
        rectangle cannot tell: the depth is given, as `depth_m`. The width is
        read at the near face, from the bottom corners of the rectangle.
        """
        left, top, right, bottom = (float(value) for value in bbox)
        top -= PAD_TOP
        bottom -= PAD_TOP
        centre = (left + right) / 2.0
        near = self.ground(centre, bottom)
        if near is None:
            return None
        ahead, sideways = near
        # The far edge of the top, on the ray through the top of the picture.
        upper = self.to_robot(self.ray(centre, top))
        far = ahead + depth_m
        height = self.height + far * upper[2] / upper[0]
        # The far corners of the top lie further in in the picture than the
        # near ones, so the rectangle is as wide as the near face. That edge
        # is higher up and so nearer to the camera than the bottom edge, and
        # looks wider: read the width at its distance.
        near_top_z = self.range(centre, bottom) - height * math.sin(self.pitch)
        width = (right - left) * near_top_z / FX
        return {'distance_m': ahead - self.front_offset + self.distance_correction,
                'offset_m': -(sideways + self.sideways_offset),
                'width_m': width,
                'height_m': height}

    def project(self, ahead, left, up):
        """A point seen from the camera (ahead, left, up from the camera) to a pixel."""
        along = ahead * math.cos(self.yaw) + left * math.sin(self.yaw)
        across = -left * math.cos(self.yaw) + ahead * math.sin(self.yaw)
        z = along * math.cos(self.pitch) - up * math.sin(self.pitch)
        y = -along * math.sin(self.pitch) - up * math.cos(self.pitch)
        if z <= 1e-6:
            return None
        # Normalised picture coordinates: sideways and down, per metre ahead.
        x, y = across / z, y / z
        k1, k2, p1, p2, k3 = DISTORTION
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        return CX + xd * FX, CY + yd * FY + PAD_TOP
