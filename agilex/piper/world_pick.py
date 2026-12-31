"""Read the commissioned PiPER Dual-Arm profile without owning calibration."""
import json
from pathlib import Path

from agilex.piper.user_motion import Transform, apply
from common.realsense_alignment import align_depth, validate_calibration


def transform(matrix):
    import numpy as np

    value = np.asarray(matrix, dtype=float)
    if (value.shape != (4, 4) or not np.isfinite(value).all()
            or not np.allclose(value[3], [0, 0, 0, 1])
            or not np.allclose(value[:3, :3].T @ value[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(value[:3, :3]), 1.)):
        raise ValueError('Invalid rigid transform in dual_world.json.')
    return Transform(tuple(value[:3, 3]), tuple(map(tuple, value[:3, :3])))


class WorldProfile:
    def __init__(self, path):
        with Path(path).open(encoding='utf-8') as file:
            try:
                profile = json.load(file)
                self.sources = {key: profile['sources'][key] for key in ('front', 'left_joints', 'right_joints')}
                if (any(not isinstance(topic, str) or not topic.startswith('/') for topic in self.sources.values())
                        or len(set(self.sources.values())) != 3):
                    raise ValueError('Invalid calibrated camera or joints topics.')
                self.world_from_base = {side: transform(profile['world_from_base'][side])
                                        for side in ('left', 'right')}
                self.world_from_camera = transform(profile['world_from_front'])
                self.camera = profile['cameras']['front']
                self.size = self.camera['size']
            except (TypeError, KeyError, ValueError) as exc:
                raise ValueError(f'Invalid PiPER world calibration: {exc}') from exc

    def align_observation_depth(self, payload, calibration):
        """Validate the color geometry against the commissioned world profile."""
        import numpy as np

        try:
            validate_calibration(calibration)
            color = calibration['rgb_intrinsics']
            camera_matrix = [[color['fx'], 0, color['ppx']],
                             [0, color['fy'], color['ppy']], [0, 0, 1]]
            if ([color['width'], color['height']] != self.size
                    or not np.allclose(camera_matrix, self.camera['K'], atol=1e-5, rtol=0)
                    or not np.allclose(color['coeffs'], self.camera['D'], atol=1e-6, rtol=0)
                    or (any(color['coeffs']) and color['model'].rsplit('.', 1)[-1] != 'brown_conrady')):
                raise ValueError('RGB intrinsics must match the commissioned front camera.')
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'Invalid pick_and_drop.front_rgbd_calibration: {exc}') from exc
        depth = align_depth(payload, calibration)
        extrinsics = calibration['depth_to_color']
        # RealSense stores rotation in column-major order. The aligned depth
        # samples still measure Z along the original depth camera's optical axis.
        depth_axis_in_color = np.asarray(extrinsics['rotation']).reshape(3, 3, order='F')[:, 2]
        origin_offset_mm = float(depth_axis_in_color @ np.asarray(extrinsics['translation'])) * 1000

        def locate(pixel):
            x, y = (round(value) for value in pixel)
            if not (0 <= x < depth.shape[1] and 0 <= y < depth.shape[0]):
                raise ValueError('Target pixel is outside the aligned depth frame.')
            patch = depth[max(0, y - 2):y + 3, max(0, x - 2):x + 3]
            ray = self._ray(pixel)
            axis_projection = float(depth_axis_in_color @ ray)
            values = patch[patch > 0]
            if len(values) < 3 or axis_projection <= 1e-6:
                raise ValueError('No reliable aligned depth at the target. Inspect again.')
            scale = (float(np.median(values)) + origin_offset_mm) / axis_projection
            if scale <= 0:
                raise ValueError('Target depth is behind the calibrated front camera.')
            direction = apply(self.world_from_camera.rotation, ray)
            return tuple(origin + scale * offset
                         for origin, offset in zip(self.world_from_camera.position, direction))

        return locate

    def _ray(self, pixel):
        import cv2
        import numpy as np

        intrinsics = np.asarray(self.camera['K'], dtype=float)
        distortion = np.asarray(self.camera['D'], dtype=float)
        if (intrinsics.shape != (3, 3) or not np.isfinite(intrinsics).all()
                or min(intrinsics[0, 0], intrinsics[1, 1]) <= 0 or not np.isfinite(distortion).all()):
            raise ValueError('Invalid calibrated front camera intrinsics.')
        ray = cv2.undistortPoints(np.asarray([[pixel]], dtype=float), intrinsics, distortion)[0, 0]
        return (*ray, 1.)

    def project(self, pixel, world_z):
        direction = apply(self.world_from_camera.rotation, self._ray(pixel))
        origin = self.world_from_camera.position
        if abs(direction[2]) < 1e-9:
            raise ValueError('Camera ray is parallel to the calibrated block plane.')
        scale = (world_z - origin[2]) / direction[2]
        if not scale > 0:
            raise ValueError('Calibrated block plane is behind the front camera.')
        return tuple(origin[i] + scale * direction[i] for i in range(2))
