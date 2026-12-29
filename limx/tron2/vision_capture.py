"""Read-only, on-demand TRON2 RGB photos as inline MCP images."""
import asyncio
import base64
from datetime import datetime
import io
import math
import time

from PIL import Image

CAMERA_MAP = {
    'head': 'camera',
    'left_wrist': 'camera_left',
    'right_wrist': 'camera_right',
}
CAMERA_ORDER = tuple(CAMERA_MAP)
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
CANVAS_FIELDS = {'input_topic', 'input_topics', 'camera_info'}
MIN_BBOX_SPAN = 0.02
CAPTURE_TIMEOUT_S = 5.0


def resolve_requested_cameras(args):
    """Keep request order, taking just one photo per source."""
    if 'camera' in args and 'cameras' in args:
        raise ValueError('Specify either camera or cameras, not both')
    names = args.get('cameras', [args.get('camera', 'all')])
    if not isinstance(names, list) or not 1 <= len(names) <= len(CAMERA_ORDER):
        raise ValueError('Expected one to three camera names')
    resolved = []
    for name in names:
        key = name.strip().lower() if isinstance(name, str) else ''
        if key == 'all':
            resolved.extend(CAMERA_ORDER)
        elif key in CAMERA_ALIASES:
            resolved.append(CAMERA_ALIASES[key])
        else:
            raise ValueError('Expected head, left_wrist, right_wrist or all')
    return list(dict.fromkeys(resolved))


def normalize_bbox(bbox):
    if (not isinstance(bbox, (list, tuple)) or len(bbox) != 4
            or not all(type(v) in (int, float) and 0 <= v <= 1 for v in bbox)):
        raise ValueError('bbox must contain four finite numbers in [0, 1]')
    left, top, right, bottom = bbox
    if right - left < MIN_BBOX_SPAN or bottom - top < MIN_BBOX_SPAN:
        raise ValueError('bbox must be [left, top, right, bottom] with width and height >= 0.02')
    return list(bbox)


def crop_jpeg(jpeg_bytes, bbox):
    """Cover the requested rectangle with whole source pixels, without resizing."""
    left, top, right, bottom = normalize_bbox(bbox)
    try:
        with Image.open(io.BytesIO(jpeg_bytes), formats=['JPEG']) as img:
            pixels = [math.floor(left * img.width), math.floor(top * img.height),
                      math.ceil(right * img.width), math.ceil(bottom * img.height)]
            cropped = img.crop(pixels)
            if cropped.mode not in ('RGB', 'L'):
                cropped = cropped.convert('RGB')
            out = io.BytesIO()
            cropped.save(out, format='JPEG', quality=90)
            return out.getvalue(), cropped.size, pixels
    except OSError as exc:
        raise ValueError('Cannot decode or crop camera JPEG') from exc


def validate_arguments(args):
    """Validate before starting any of the requested HTTP reads."""
    if not isinstance(args, dict):
        raise ValueError('Parameters must be an object')
    action = args.get('action', 'info')
    fields = set(args) - METADATA_FIELDS
    request = {'action': action, 'read_only': True, 'motion_sent': False}
    if action in ('start', 'info', 'stop'):
        # Canvas connection hints are never camera selectors or endpoints.
        fields -= CANVAS_FIELDS
    elif action == 'capture_photo':
        fields -= {'camera', 'cameras', 'bbox'}
    elif action != 'list_cameras':
        raise ValueError('Unsupported vision_capture action')
    if fields:
        raise ValueError('Unsupported parameters for vision_capture action')
    if action == 'capture_photo':
        cameras = resolve_requested_cameras(args)
        request.update(status='validated', cameras=cameras)
        if 'bbox' in args:
            if len(cameras) != 1:
                raise ValueError('bbox requires exactly one camera')
            request['bbox'] = normalize_bbox(args['bbox'])
    return request


def tool(metadata=None):
    metadata = metadata or {}
    return {
        'name': 'vision_capture',
        'type': 'actuator',
        'multiInstance': False,
        'description': (
            '抓取 LimX TRON2 头部与双腕 RGB 相机的新鲜图像（只返回请求后接收的帧），直接返回给模型视觉理解。'
            '支持单视角或多视角并行抓取（head / left_wrist / right_wrist / all），以及单视角归一化 bbox 局部放大裁剪。'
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
                    'description': '可选局部放大区域 [left, top, right, bottom]（归一化 0~1），宽高各至少 0.02；仅限单视角，按原生像素裁剪。',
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
    def __init__(self, cameras):
        self.cameras = cameras
        self.last_capture = None

    def list_cameras(self):
        cameras = []
        for role, source in CAMERA_MAP.items():
            info = self.cameras[source].info()
            cameras.append(dict(camera=role, source=source, label=CAMERA_LABELS[role],
                                stream_state=info['state'], stream_active=info['active'],
                                available=info['available'], width=info['width'], height=info['height']))
        return cameras

    def info(self):
        return dict(state='ready', read_only=True, motion_sent=False, cameras=self.list_cameras(),
                    last_capture=self.last_capture)

    async def _capture_one(self, index, role, bbox):
        source = CAMERA_MAP[role]
        jpeg, (width, height), received = await self.cameras[source].capture_fresh(timeout=CAPTURE_TIMEOUT_S)
        meta = dict(index=index, camera=role, source=source, label=CAMERA_LABELS[role],
                    original_width=width, original_height=height, width=width, height=height, bbox=bbox)
        if bbox is not None:
            jpeg, (width, height), pixels = await asyncio.to_thread(crop_jpeg, jpeg, bbox)
            meta.update(width=width, height=height, crop_pixels=pixels)
        meta.update(bytes=len(jpeg), frame_age_s=round(time.monotonic() - received, 3))
        return meta, {'mimeType': 'image/jpeg', 'data': base64.b64encode(jpeg).decode('ascii')}

    async def dispatch(self, request):
        action = request['action']
        if action == 'info':
            return self.info()
        if action == 'list_cameras':
            return dict(ok=True, read_only=True, motion_sent=False, cameras=self.list_cameras())
        if action == 'start':
            return dict(self.info(), lifecycle_only=True)
        if action == 'stop':
            return dict(state='idle', lifecycle_only=True, read_only=True, motion_sent=False)

        cameras, bbox = request['cameras'], request.get('bbox')
        tasks = [asyncio.create_task(self._capture_one(i, role, bbox)) for i, role in enumerate(cameras)]
        try:
            captured = await asyncio.gather(*tasks)
        except (Exception, asyncio.CancelledError):
            # A failed view must not leave sibling GETs or frame waiters running.
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            raise
        captured_at = datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.last_capture = dict(captured_at=captured_at, cameras=cameras, cropped=bbox is not None)
        order = ', '.join(f'[{i}] {role}' for i, role in enumerate(cameras))
        return dict(ok=True, read_only=True, motion_sent=False, captured_at=captured_at,
                    image_order_note=f'Attached images follow this exact order: {order}.',
                    images=[meta for meta, _ in captured], _mcp_images=[img for _, img in captured])
