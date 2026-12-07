"""On-demand read-only RGB photo capture and ROI cropping for LimX TRON2 cameras.

Follows the fleet-wide ``vision_capture`` card naming and ``capture_photo`` action
convention while returning inline MCP image content directly (compatible with
TRON2's read-only container and zero-hop multimodal tool calls in Agent Core).
"""
import asyncio
import base64
from datetime import datetime
import io
import math
import time

CAMERA_MAP = {
    'head': 'camera',
    'left_wrist': 'camera_left',
    'right_wrist': 'camera_right',
}
CAMERA_ORDER = ('head', 'left_wrist', 'right_wrist')
CAMERA_LABELS = {
    'head': '头部 RGB 相机',
    'left_wrist': '左腕 RGB 相机',
    'right_wrist': '右腕 RGB 相机',
}
CAMERA_ALIASES = {
    'head': 'head',
    'camera': 'head',
    'top': 'head',
    'left_wrist': 'left_wrist',
    'camera_left': 'left_wrist',
    'left': 'left_wrist',
    'right_wrist': 'right_wrist',
    'camera_right': 'right_wrist',
    'right': 'right_wrist',
}
METADATA_FIELDS = {'action', 'instance_id', '_trace_id'}
ALLOWED_FIELDS = METADATA_FIELDS | {'camera', 'cameras', 'bbox'}
MIN_BBOX_SPAN = 0.02
CROP_JPEG_QUALITY = 90
CAPTURE_TIMEOUT_S = 5.0


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def normalize_camera(name):
    if not isinstance(name, str):
        raise ValueError('camera must be a string')
    key = CAMERA_ALIASES.get(name.strip().lower())
    if key is None:
        raise ValueError('camera must be one of head, left_wrist, right_wrist, or all')
    return key


def normalize_bbox(bbox):
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4 or not all(map(_finite, bbox)):
        raise ValueError('bbox must be [left, top, right, bottom] with 4 finite numbers in [0, 1]')
    left, top, right, bottom = (float(v) for v in bbox)
    if not (0.0 <= left < right <= 1.0 and 0.0 <= top < bottom <= 1.0):
        raise ValueError('bbox coordinates must satisfy 0 <= left < right <= 1 and 0 <= top < bottom <= 1')
    if right - left < MIN_BBOX_SPAN or bottom - top < MIN_BBOX_SPAN:
        raise ValueError(f'bbox width and height must each be at least {MIN_BBOX_SPAN}')
    return [left, top, right, bottom]


def resolve_requested_cameras(args):
    """Resolve `camera` / `cameras` arguments into an ordered deduplicated list."""
    has_single = args.get('camera') is not None
    has_multi = args.get('cameras') is not None
    if has_single and has_multi:
        raise ValueError('Specify either camera or cameras, not both')
    if has_multi:
        raw_list = args['cameras']
        if not isinstance(raw_list, list) or not raw_list:
            raise ValueError('cameras must be a non-empty list of camera names')
        resolved = []
        for item in raw_list:
            if isinstance(item, str) and item.strip().lower() == 'all':
                for cam in CAMERA_ORDER:
                    if cam not in resolved:
                        resolved.append(cam)
            else:
                cam = normalize_camera(item)
                if cam not in resolved:
                    resolved.append(cam)
        return resolved
    if has_single:
        raw = args['camera']
        if isinstance(raw, str) and raw.strip().lower() == 'all':
            return list(CAMERA_ORDER)
        return [normalize_camera(raw)]
    return list(CAMERA_ORDER)


def crop_jpeg(jpeg_bytes, bbox):
    """Crop a JPEG image to normalized [left, top, right, bottom] at native pixel resolution."""
    left, top, right, bottom = normalize_bbox(bbox)
    try:
        from PIL import Image
    except ImportError as exc:
        raise ValueError('ROI crop requires Pillow in the TRON2 driver image') from exc
    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        width, height = img.size
        x1 = max(0, min(width - 1, int(math.floor(left * width))))
        y1 = max(0, min(height - 1, int(math.floor(top * height))))
        x2 = max(x1 + 1, min(width, int(math.ceil(right * width))))
        y2 = max(y1 + 1, min(height, int(math.ceil(bottom * height))))
        cropped = img.crop((x1, y1, x2, y2))
        if cropped.mode not in ('RGB', 'L'):
            cropped = cropped.convert('RGB')
        out = io.BytesIO()
        cropped.save(out, format='JPEG', quality=CROP_JPEG_QUALITY)
        return out.getvalue(), cropped.size, [x1, y1, x2, y2]


def validate_arguments(args):
    """Pure synchronous validation for Adapter.call(); never performs network I/O."""
    if not isinstance(args, dict):
        raise ValueError('Parameters must be an object')
    if set(args) - ALLOWED_FIELDS:
        raise ValueError('Unsupported parameters for vision_capture')
    action = args.get('action', 'info')
    if action not in ('start', 'stop', 'info', 'list_cameras', 'capture_photo'):
        raise ValueError('Unsupported vision_capture action')
    if action != 'capture_photo':
        if set(args) - METADATA_FIELDS:
            raise ValueError(f'{action} does not accept capture parameters')
        return {'action': action, 'motion_sent': False, 'read_only': True}
    cameras = resolve_requested_cameras(args)
    bbox = args.get('bbox')
    if bbox is not None:
        normalize_bbox(bbox)
        if len(cameras) != 1:
            raise ValueError('bbox crop requires selecting exactly one camera (e.g. camera="head")')
    return {'action': 'capture_photo', 'cameras': cameras, 'status': 'validated',
            'motion_sent': False, 'read_only': True}


def tool(metadata=None):
    metadata = metadata or {}
    return {
        'name': 'vision_capture',
        'type': 'actuator',
        'multiInstance': False,
        'description': (
            '抓取 LimX TRON2 头部与双腕 RGB 相机的新鲜图像（绝不使用运动前缓存帧），直接返回给模型视觉理解。'
            '支持单视角或多视角同步抓取（head / left_wrist / right_wrist / all），以及单视角归一化 bbox 局部放大裁剪。'
        ),
        'inputSchema': {
            'type': 'object',
            'additionalProperties': False,
            'required': ['action'],
            'properties': {
                'action': {'type': 'string', 'enum': ['start', 'stop', 'info', 'list_cameras', 'capture_photo']},
                'camera': {
                    'type': 'string',
                    'enum': ['all', 'head', 'left_wrist', 'right_wrist'],
                    'description': '单个相机视角或 all（同时抓取头部+双腕全部视角）；省略时默认 all。与 cameras 二选一。',
                },
                'cameras': {
                    'type': 'array',
                    'items': {'type': 'string', 'enum': ['head', 'left_wrist', 'right_wrist']},
                    'minItems': 1,
                    'maxItems': 3,
                    'description': '要同时抓取的相机视角列表，例如 ["head", "right_wrist"]。与 camera 二选一。',
                },
                'bbox': {
                    'type': 'array',
                    'items': {'type': 'number', 'minimum': 0, 'maximum': 1},
                    'minItems': 4,
                    'maxItems': 4,
                    'description': '可选局部放大区域 [left, top, right, bottom]（归一化 0~1），仅在选择单个相机时可用，返回原生像素裁剪图。',
                },
                **metadata,
            },
            'x-action-params': {
                'capture_photo': {
                    'params': ['camera', 'cameras', 'bbox'],
                    'required': [],
                    'readOnly': True,
                    'description': '抓取指定 TRON2 相机（默认 all）的新鲜 RGB 照片并返回图像；提供 bbox 时对单视角局部放大。',
                },
                'list_cameras': {
                    'params': [],
                    'required': [],
                    'readOnly': True,
                    'description': '列出 TRON2 可用的相机视角（head、left_wrist、right_wrist）与当前流状态。',
                },
                'info': {
                    'params': [],
                    'required': [],
                    'readOnly': True,
                    'description': '查看视觉采集卡状态与各路相机信息。',
                },
            },
            # Declare the read-only camera resource so Agent Core never treats
            # vision_capture as an undeclared exclusive tool that blocks on mouth/arm ACP barriers.
            'x-resource': ['camera'],
        },
    }


class VisionCapture:
    """Read-only multi-view fresh frame capture and ROI cropping for TRON2."""

    def __init__(self, adapter):
        self.adapter = adapter
        self.last_capture = None

    def list_cameras(self):
        cameras = []
        for role in CAMERA_ORDER:
            source_name = CAMERA_MAP[role]
            stream = self.adapter.cameras[source_name]
            info = stream.info()
            cameras.append({
                'camera': role,
                'source': source_name,
                'label': CAMERA_LABELS[role],
                'stream_state': info['state'],
                'stream_active': info['active'],
                'available': info['available'],
                'width': info['width'],
                'height': info['height'],
            })
        return cameras

    def info(self):
        return {
            'state': 'ready',
            'read_only': True,
            'motion_sent': False,
            'cameras': self.list_cameras(),
            'last_capture': self.last_capture,
        }

    async def _capture_one(self, role, bbox):
        source_name = CAMERA_MAP[role]
        stream = self.adapter.cameras[source_name]
        jpeg_bytes, (orig_w, orig_h), captured_mono = await stream.capture_fresh(timeout=CAPTURE_TIMEOUT_S)
        meta = {
            'camera': role,
            'source': source_name,
            'label': CAMERA_LABELS[role],
            'original_width': orig_w,
            'original_height': orig_h,
            'width': orig_w,
            'height': orig_h,
            'bytes': len(jpeg_bytes),
            'bbox': None,
            'frame_age_s': round(max(0.0, time.monotonic() - captured_mono), 3),
        }
        if bbox is not None:
            norm_box = normalize_bbox(bbox)
            jpeg_bytes, (crop_w, crop_h), pixel_box = await asyncio.to_thread(crop_jpeg, jpeg_bytes, norm_box)
            meta.update({
                'width': crop_w,
                'height': crop_h,
                'bytes': len(jpeg_bytes),
                'bbox': norm_box,
                'crop_pixels': pixel_box,
            })
        b64 = base64.b64encode(jpeg_bytes).decode('ascii')
        return meta, {'mimeType': 'image/jpeg', 'data': b64}

    async def capture_photo(self, args):
        cameras = resolve_requested_cameras(args)
        bbox = args.get('bbox')
        if bbox is not None:
            normalize_bbox(bbox)
            if len(cameras) != 1:
                raise ValueError('bbox crop requires selecting exactly one camera (e.g. camera="head")')

        captured = await asyncio.gather(*(self._capture_one(role, bbox) for role in cameras))
        images_meta = []
        mcp_images = []
        for idx, (meta, img_payload) in enumerate(captured):
            images_meta.append({'index': idx, **meta})
            mcp_images.append(img_payload)

        order_desc = ', '.join(
            f'[{item["index"]}] {item["camera"]}'
            + (f' (crop {item["bbox"]})' if item['bbox'] else '')
            for item in images_meta
        )
        captured_at = datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.last_capture = {
            'captured_at': captured_at,
            'cameras': cameras,
            'cropped': bbox is not None,
        }
        return {
            'ok': True,
            'read_only': True,
            'motion_sent': False,
            'captured_at': captured_at,
            'images': images_meta,
            'image_order_note': f'Attached images follow this exact order: {order_desc}.',
            '_mcp_images': mcp_images,
        }

    async def call(self, args):
        validate_arguments(args)
        action = args.get('action', 'info')
        if action == 'info':
            return self.info()
        if action == 'list_cameras':
            return {
                'ok': True,
                'read_only': True,
                'motion_sent': False,
                'cameras': self.list_cameras(),
            }
        if action == 'start':
            return {
                'state': 'ready',
                'read_only': True,
                'motion_sent': False,
                'lifecycle_only': True,
                'cameras': self.list_cameras(),
            }
        if action == 'stop':
            return {
                'state': 'idle',
                'read_only': True,
                'motion_sent': False,
                'lifecycle_only': True,
            }
        return await self.capture_photo(args)
