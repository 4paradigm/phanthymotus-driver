"""Fixed native ROS operations, executed over authenticated SSH on the chassis.

Uses the factory-generated classes on THAT robot; no copied message ABI, daemon,
network listener, workspace modification or downloaded SDK is required.
"""
import json
import hashlib
from pathlib import Path
import math
import re
import os
import sys
import time
import base64
import fcntl
import shutil
import urllib.request
from contextlib import contextmanager
import stat

STOP_EPOCH_PATH = '/tmp/motus-kuavo-native-stop-epoch'


@contextmanager
def stop_epoch_file(exclusive=False):
    fd = os.open(STOP_EPOCH_PATH, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise RuntimeError('native_navigation_stop_epoch_insecure')
        fcntl.flock(fd, fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH)
        with os.fdopen(fd, 'r+', closefd=False) as stream:
            yield stream
    finally:
        os.close(fd)


def stop_epoch(advance=False):
    with stop_epoch_file(advance) as stream:
        value = int(stream.read() or '0')
        if advance:
            value += 1
            stream.seek(0)
            stream.write(str(value))
            stream.truncate()
            stream.flush()
        return value


def guarded_navigation_release(expected_epoch, release):
    # A stop increments under an exclusive lock before dispatching its hold.
    # It either prevents this release, or follows an already-started release.
    with stop_epoch_file() as stream:
        if int(stream.read() or '0') != expected_epoch:
            raise RuntimeError('native_navigation_superseded_by_stop')
        return release()


def map_archive_read(operation, args, root=Path('/home/jt/jmap_config/jmaps')):
    name = args.get('map_name')
    if (not isinstance(name, str) or not name.strip() or len(name) > 80 or name in ('.', '..')
            or any(c in name for c in '/\\') or any(ord(c) < 32 for c in name)):
        raise ValueError('invalid_map_name')
    if map_save_status(name, root).get('complete') is not True:
        raise RuntimeError('map_save_not_complete_for_archive')
    suffixes = ('.pgm', '.yaml', '.pbstream', '.path')
    def path(suffix):
        p = root / (name+suffix)
        if p.is_symlink() or not p.is_file() or not 0 < p.stat().st_size <= 512*1024*1024:
            raise RuntimeError('invalid_map_archive_source')
        return p
    if operation == 'map_archive_manifest':
        files = {}
        for suffix in suffixes:
            p = path(suffix)
            before = p.stat()
            digest = hashlib.sha256()
            with p.open('rb') as stream:
                for chunk in iter(lambda: stream.read(1024*1024), b''):
                    digest.update(chunk)
            after = p.stat()
            if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
                raise RuntimeError('map_changed_during_archive')
            files[suffix] = {'size': after.st_size, 'mtime_ns': after.st_mtime_ns, 'sha256': digest.hexdigest()}
        return {'map_name': name, 'files': files}
    suffix, offset, expected = args.get('suffix'), args.get('offset'), args.get('expected', {})
    if suffix not in suffixes or type(offset) is not int or offset < 0 or offset % (1024*1024):
        raise ValueError('invalid_map_archive_chunk')
    p = path(suffix)
    stat = p.stat()
    if (stat.st_size != expected.get('size') or stat.st_mtime_ns != expected.get('mtime_ns')
            or offset >= stat.st_size):
        raise RuntimeError('map_changed_during_archive')
    with p.open('rb') as stream:
        stream.seek(offset)
        data = stream.read(min(1024*1024, stat.st_size-offset))
    return {'data': base64.b64encode(data).decode('ascii')}


_MAP_FILES = ('.yaml', '.pbstream', '.path', '.pgm')
_MAP_CHUNK = 1024 * 1024


def _assert_inactive_map(name):
    request = 'http://127.0.0.1:8888/map/current?returnMapData=false'
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(request, timeout=5) as response:
        result = json.loads(response.read(65536))
    current = result.get('data')
    if result.get('success') is not True or not isinstance(current, dict) or not current.get('mapId'):
        raise RuntimeError('current_map_identity_unavailable')
    if current['mapId'] == name:
        raise ValueError('cannot_modify_active_map')


def map_archive_write(operation, args, root=Path('/home/jt/jmap_config/jmaps'),
                      assert_inactive=_assert_inactive_map):
    name, token = args.get('map_name'), args.get('token')
    if (not isinstance(name, str) or not name.strip() or len(name) > 80 or name in ('.', '..')
            or any(c in name for c in '/\\') or any(ord(c) < 32 for c in name)):
        raise ValueError('invalid_map_name')
    if not isinstance(token, str) or not re.fullmatch(r'[a-f0-9]{32}', token):
        raise ValueError('invalid_map_transfer_id')

    # Private staging/quarantine on the same filesystem as the factory maps.
    work = root / '.motus-map-transfers'
    work.mkdir(mode=0o700, exist_ok=True)
    if work.is_symlink() or work.stat().st_mode & 0o077:
        raise RuntimeError('invalid_map_transfer_directory')
    stage = work / (('deleted-' if operation == 'map_delete' else 'upload-') + token)
    live = {suffix: root / (name + suffix) for suffix in _MAP_FILES}
    with (work / 'lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if operation == 'map_upload_begin':
            assert_inactive(name)
            if any(os.path.lexists(path) for path in live.values()):
                raise ValueError('map_name_already_exists')
            stage.mkdir(mode=0o700)
        elif operation == 'map_upload_abort':
            if stage.is_dir():
                shutil.rmtree(stage)
        elif operation == 'map_upload_chunk':
            suffix, offset = args.get('suffix'), args.get('offset')
            if suffix not in live or type(offset) is not int or offset < 0 or offset % _MAP_CHUNK:
                raise ValueError('invalid_map_archive_chunk')
            data = base64.b64decode(args['data'], validate=True)
            if not 0 < len(data) <= _MAP_CHUNK or offset + len(data) > 512 * _MAP_CHUNK:
                raise ValueError('invalid_map_archive_chunk_size')
            path = stage / suffix
            with path.open('xb' if offset == 0 else 'r+b') as stream:
                if stream.seek(0, os.SEEK_END) != offset:
                    raise ValueError('unexpected_map_archive_offset')
                stream.write(data)
        elif operation == 'map_upload_commit':
            manifest = args['manifest']
            if manifest['map_name'] != name or set(manifest['files']) != set(live):
                raise ValueError('invalid_map_archive_manifest')
            for suffix, item in manifest['files'].items():
                path = stage / suffix
                digest = hashlib.sha256()
                with path.open('rb') as stream:
                    for chunk in iter(lambda: stream.read(_MAP_CHUNK), b''):
                        digest.update(chunk)
                    os.fsync(stream.fileno())
                if path.stat().st_size != item['size'] or digest.hexdigest() != item['sha256']:
                    raise ValueError('map_archive_digest_mismatch')
            # The backup verifier uses the road-map write as the completion fence.
            # Restore that ordering regardless of chunk transfer order.
            newest = max((stage / suffix).stat().st_mtime_ns for suffix in _MAP_FILES)
            os.utime(stage / '.path', ns=(newest, newest))
            assert_inactive(name)
            installed = []
            try:
                # The factory lists maps via PGM. Publish that file last.
                for suffix in _MAP_FILES:
                    os.link(stage / suffix, live[suffix])
                    installed.append(live[suffix])
            except Exception:
                for path in reversed(installed):
                    path.unlink()
                raise
            shutil.rmtree(stage)
        elif operation == 'map_delete':
            manifest = map_delete_manifest(name, root)
            if manifest != args['manifest']:
                raise ValueError('map_changed_since_backup')
            assert_inactive(name)
            stage.mkdir(mode=0o700)
            moved = []
            try:
                # Remove the entry from the factory list before its sidecars.
                for suffix in reversed(_MAP_FILES):
                    if suffix not in manifest['files']:
                        continue
                    live[suffix].rename(stage / live[suffix].name)
                    moved.append(suffix)
            except Exception:
                for suffix in reversed(moved):
                    (stage / live[suffix].name).rename(live[suffix])
                raise
            shutil.rmtree(stage)
        else:
            raise ValueError('unsupported_map_archive_write')
    return {'success': True}


def dispatch_service_class(service_class, server_md5):
    if service_class._md5sum == server_md5:
        return service_class
    # Some factory images ship stale Python bindings but current C++ headers.
    # Reconstruct ONLY the fixed, verified layout; never patch an MD5 blindly.
    expected = hashlib.md5(b'uint8 control_modebool success\nstring message').hexdigest()
    root = Path('/opt/jaten/include/leju_mobile_base_msgs')
    header = (root / 'SetDispatchMode.h').read_text()
    if server_md5 != expected or ('return "' + expected + '";') not in header:
        raise RuntimeError('dispatch_service_abi_mismatch')
    layouts = {'Request': ['uint8 control_mode'], 'Response': ['bool success', 'string message']}
    for suffix, layout in layouts.items():
        data = (root / ('SetDispatchMode' + suffix + '.h')).read_text()
        definition = data.split('struct Definition<', 1)[1].split(';', 1)[0]
        pieces = re.findall(r'"(?:[^"\\]|\\.)*"', definition)
        content = ''.join(json.loads(piece) for piece in pieces)
        fields = [line.split('#', 1)[0].strip() for line in content.splitlines()]
        if [line for line in fields if line] != layout:
            raise RuntimeError('dispatch_header_layout_mismatch')
    from genpy.dynamic import generate_dynamic
    request_type = 'leju_mobile_base_msgs/SetDispatchModeRequest'
    response_type = 'leju_mobile_base_msgs/SetDispatchModeResponse'
    request_class = generate_dynamic(request_type, 'uint8 control_mode\n')[request_type]
    response_class = generate_dynamic(response_type, 'bool success\nstring message\n')[response_type]
    return type('SetDispatchMode', (), {'_type': 'leju_mobile_base_msgs/SetDispatchMode',
                '_md5sum': expected, '_request_class': request_class, '_response_class': response_class})


def configure_motion_music(enabled, directory=Path.home() / 'jmap_config/music'):
    """Configure only the verified ID-1 movement track, reversibly."""
    return _configure_factory_track(enabled, directory, 'movement')


def configure_standby_voice(enabled, directory=Path.home() / 'jmap_config/music'):
    """Configure only the verified ID-7 standby voice, not TTS or alarms."""
    return _configure_factory_track(enabled, directory, 'standby')


def _configure_factory_track(enabled, directory, kind):
    # Fixed whitelist: remote requests cannot select arbitrary audio files.
    filename, backup_name, scope = {
        'movement': ('1_flower.mp3', '.motus-motion-music', 'factory_id1_movement_track_only'),
        'standby': ('7_standby.mp3', '.motus-standby-voice', 'factory_id7_standby_track_only'),
    }[kind]
    import shutil
    import subprocess
    import tempfile
    if type(enabled) is not bool:
        raise ValueError('factory_audio_enabled_must_be_boolean')
    track = directory / filename
    backup = directory / backup_name
    original, silent, record = [backup / n for n in ('original.mp3', 'silent.mp3', 'identity.json')]
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    if track.is_symlink() or not track.is_file() or not 0 < track.stat().st_size < 4_000_000:
        return {'state': 'unsupported', 'reason': kind + '_track_not_found'}
    if record.is_file():
        identity = json.loads(record.read_text())
        if (not original.is_file() or not silent.is_file() or
                digest(original) != identity['original'] or digest(silent) != identity['silent'] or
                digest(track) not in (identity['original'], identity['silent'])):
            return {'state': 'blocked', 'reason': kind + '_track_changed_by_operator'}
    elif enabled:
        return {'state': 'enabled', 'changed': False}
    else:
        ffmpeg = shutil.which('ffmpeg')
        if not ffmpeg:
            return {'state': 'unsupported', 'reason': 'existing_ffmpeg_required_no_package_installed'}
        backup.mkdir(mode=0o700, exist_ok=True)
        if original.exists() or silent.exists():
            return {'state': 'blocked', 'reason': 'incomplete_' + kind + '_backup'}
        shutil.copyfile(track, original)
        try:
            subprocess.run([ffmpeg, '-nostdin', '-v', 'error', '-f', 'lavfi', '-i',
                            'anullsrc=r=44100:cl=stereo', '-t', '1', '-codec:a', 'libmp3lame',
                            '-q:a', '9', str(silent)], check=True, timeout=8,
                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        except (OSError, subprocess.SubprocessError):
            original.unlink(missing_ok=True)
            silent.unlink(missing_ok=True)
            return {'state': 'unsupported', 'reason': 'existing_ffmpeg_cannot_encode_silent_mp3'}
        identity = {'original': digest(original), 'silent': digest(silent)}
        record.write_text(json.dumps(identity))
    chosen = original if enabled else silent
    changed = digest(track) != digest(chosen)
    if changed:
        mode = track.stat().st_mode & 0o777
        with tempfile.NamedTemporaryFile(dir=directory, prefix='.motus-music-', delete=False) as temporary:
            temporary.write(chosen.read_bytes())
            temporary_path = Path(temporary.name)
        try:
            temporary_path.chmod(mode)
            os.replace(temporary_path, track)
        finally:
            temporary_path.unlink(missing_ok=True)
    return {'state': 'enabled' if enabled else 'disabled', 'changed': changed,
            'scope': scope, 'other_audio_unchanged': True,
            'active_playback_may_finish': True}


def map_save_status(name, root=Path('/home/jt/jmap_config/jmaps')):
    """Read-only completion fence for the factory SaveCartoMap implementation.

    The installed MapManager writes the JSON .path AFTER its synchronous
    Cartographer SaveMap returns. A PGM alone can appear before saving ends.
    Require that final file to be valid and newer than every map output.
    Callers additionally compare two snapshots before restarting the map stack.
    """
    if (not isinstance(name, str) or not name or len(name) > 80
            or any(c in name for c in '/\\') or any(ord(c) < 32 for c in name)):
        raise ValueError('invalid_map_name')
    root = root.resolve()
    stats = {}
    try:
        for suffix in ('.pgm', '.yaml', '.pbstream', '.path'):
            path = root / (name + suffix)
            if path.is_symlink() or not path.is_file():
                return {'complete': False}
            stat = path.stat()
            if stat.st_size <= 0:
                return {'complete': False}
            stats[suffix] = [stat.st_size, stat.st_mtime_ns]
        path = root / (name + '.path')
        if stats['.path'][0] > 32_000_000:
            return {'complete': False}
        if not isinstance(json.loads(path.read_text()), dict):
            return {'complete': False}
        complete = all(stats['.path'][1] >= stat[1] for stat in stats.values())
        return {'complete': complete, 'files': stats}
    except (OSError, ValueError):
        return {'complete': False}


def map_runtime_status():
    """Read-only boot fence; a container restart is NOT a chassis restart."""
    from uuid import UUID
    return {'boot_id': str(UUID(Path('/proc/sys/kernel/random/boot_id').read_text().strip())),
            'uptime_s': float(Path('/proc/uptime').read_text().split()[0]),
            'observed_at': time.time()}


def map_delete_manifest(name, root=Path('/home/jt/jmap_config/jmaps')):
    """Deletion needs exact existing files, including empty/partial save outputs.

    Do not weaken the complete-map fence used by backup and upload.
    """
    if (not isinstance(name, str) or not name.strip() or len(name) > 80 or name in ('.', '..')
            or any(c in name for c in '/\\') or any(ord(c) < 32 for c in name)):
        raise ValueError('invalid_map_name')
    files = {}
    for suffix in _MAP_FILES:
        path = root / (name + suffix)
        if not os.path.lexists(path):
            continue
        if path.is_symlink() or not path.is_file() or path.stat().st_size > 512 * _MAP_CHUNK:
            raise RuntimeError('invalid_map_delete_source')
        before = path.stat()
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(_MAP_CHUNK), b''):
                digest.update(chunk)
        after = path.stat()
        if (before.st_ino, before.st_size, before.st_mtime_ns) != (after.st_ino, after.st_size, after.st_mtime_ns):
            raise RuntimeError('map_changed_during_delete_inspection')
        files[suffix] = {'size': after.st_size, 'mtime_ns': after.st_mtime_ns, 'sha256': digest.hexdigest()}
    if not files:
        raise ValueError('grid_map_not_found')
    return {'map_name': name, 'files': files}


def tracker_command(rospy, operation, request=None):
    """Control the actual LQR queue, not only the Java task wrapper."""
    import rosgraph
    import rosservice
    from jaten_msgs.srv import PathTrackRequestService
    from jaten_msgs.msg import PathTrackRequest, TrackEdge, MotionState
    from geometry_msgs.msg import Twist
    name = '/path_track_request_service'
    master = rosgraph.Master('/motus_navigation_rpc')
    owners = dict(master.getSystemState()[2]).get(name, [])
    headers = rosservice.get_service_headers(name, master.lookupService(name))
    if (owners != ['/lqr_path_track'] or headers.get('type') != PathTrackRequestService._type
            or headers.get('md5sum') != PathTrackRequestService._md5sum):
        raise RuntimeError('native_tracker_service_identity_mismatch')
    if operation in (3, 5):
        ensure_tracker_map_ready(rospy)
    message = PathTrackRequest()
    message.header.stamp = rospy.Time.now()
    message.request_id = int.from_bytes(os.urandom(2), 'big') or 1
    message.op.operation = operation  # PAUSE=3, RESUME=4, CANCEL=5
    if operation not in (3, 4, 5):
        raise ValueError('unsupported_tracker_control_operation')
    # This factory binary logs edge_to_add.front()/back() BEFORE checking op,
    # and segfaults on the valid empty PAUSE/RESUME payload. Supply an inert
    # preview object for that logger only. edge_num stays zero; OP_ADD is never
    # used and the control handlers ignore these geometry fields.
    message.edge_num = 0
    message.edge_to_add = [TrackEdge()]
    if request is not None:
        request['_command_unresolved'] = True
    try:
        response = rospy.ServiceProxy(name, PathTrackRequestService)(request=message, next_area=False)
    except Exception:
        if request is not None:
            request['_older_command_unresolved'] = True
        raise
    if request is not None:
        request['_command_unresolved'] = False
    if response.request_id != message.request_id:
        raise RuntimeError('native_tracker_request_unconfirmed')
    if operation == 5:
        # Unlike PAUSE, factory CANCEL accepts the direct-point task family.
        # Prove its queue is empty; a wrapper cancel alone can leave edge 0.
        from nav_msgs.msg import Odometry
        if response.success is False and getattr(response, 'response_code', None) == 100728850:
            raise RuntimeError('native_tracker_cancel_rejected_while_avoiding')
        if response.success is False and getattr(response, 'response_code', None) == 100728837:
            # Give an outstanding cancel its normal bounded settlement window
            # before recovering; never restart just because it is processing.
            try:
                confirm_tracker_cancel(rospy, Odometry, message.request_id)
                return
            except RuntimeError as exc:
                if str(exc) not in ('native_tracker_cancel_unconfirmed', 'native_tracker_cancel_queue_retained'):
                    raise
                raise RuntimeError('native_tracker_cancel_in_progress') from None
        confirm_tracker_cancel(rospy, Odometry, message.request_id)
        return
    # A repeated pause/resume can be rejected as already in that state. Do
    # not infer success from the service boolean: verify fresh runtime state.
    empty = response.num_edge_remain == 0
    end, quiet_since, count = time.monotonic() + 4., None, 0
    while time.monotonic() < end:
        motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=1.)
        # Factory MotionState.header.stamp is the last EVENT time, not the
        # publication time (verified while it publishes continuously). A new
        # nonlatched connection provides receipt freshness, not that stamp.
        if not tracker_live_message(motion):
            continue
        if operation == 4:
            if motion.motion_type in range(1, 8):
                return
            continue
        if empty and motion.motion_type == 2:  # factory FINISH_STOP
            # An empty, finished factory tracker does not publish idle Twist
            # frames. Prove the held chassis is stationary instead of waiting
            # for a zero frame that the idle publisher never sends.
            from nav_msgs.msg import Odometry
            confirm_software_stop(rospy, True)
            confirm_stationary(rospy, Odometry)
            return
        if not empty and motion.motion_type != 8:  # factory CAR_PAUSED
            continue
        velocity = rospy.wait_for_message('/twist_mux_new/in/nav/mpc_path_track', Twist, timeout=1.)
        if not tracker_live_message(velocity):
            continue
        values = (velocity.linear.x, velocity.linear.y, velocity.linear.z,
                  velocity.angular.x, velocity.angular.y, velocity.angular.z)
        now = time.monotonic()
        quiet = all(math.isfinite(v) and abs(v) <= 1e-6 for v in values)
        quiet_since = now if quiet and quiet_since is None else quiet_since if quiet else None
        count = count + 1 if quiet else 0
        if quiet_since is not None and now - quiet_since >= .3 and count >= 3:
            return
    raise RuntimeError('native_tracker_pause_unconfirmed' if operation == 3
                       else 'native_tracker_resume_unconfirmed')


def tracker_live_message(message):
    header = getattr(message, '_connection_header', {}) or {}
    return header.get('callerid') == '/lqr_path_track' and header.get('latching') == '0'



def tracker_map_snapshot(rospy):
    from nav_msgs.msg import OccupancyGrid
    raw = rospy.wait_for_message('/map', OccupancyGrid, timeout=2.)
    grid = rospy.wait_for_message('/lqr_path_track/map_for_costmap', OccupancyGrid, timeout=2.)
    header = getattr(grid, '_connection_header', {}) or {}
    raw_header = getattr(raw, '_connection_header', {}) or {}
    if (header.get('callerid') != '/lqr_path_track' or header.get('latching') != '1'
            or raw_header.get('callerid') != '/jmap_server_node'
            or grid.header.frame_id.strip('/') != 'map' or raw.header.frame_id.strip('/') != 'map'
            or grid.header.stamp != raw.header.stamp or grid.header.stamp.to_sec() <= 0
            or grid.info.resolution != raw.info.resolution
            or not math.isfinite(grid.info.resolution) or grid.info.resolution <= 0
            or grid.info.width <= 0 or grid.info.height <= 0
            or grid.info.width * grid.info.height != len(grid.data)
            or len(grid.data) > 32_000_000
            or not all(math.isfinite(v) for v in (grid.info.origin.position.x, grid.info.origin.position.y))
            or (grid.info.origin.orientation.x, grid.info.origin.orientation.y,
                grid.info.origin.orientation.z, grid.info.origin.orientation.w) != (0, 0, 0, 1)):
        raise RuntimeError('native_tracker_map_source_unconfirmed')
    # For the common axis-aligned map, also prove exact geometry/content.
    q = raw.info.origin.orientation
    if q.x == 0 and q.y == 0 and q.z == 0 and q.w == 1:
        if (raw.info.width != grid.info.width or raw.info.height != grid.info.height
                or raw.info.origin != grid.info.origin or raw.data != grid.data):
            raise RuntimeError('native_tracker_map_source_unconfirmed')
    return grid


@contextmanager
def tracker_map_delivery(rospy):
    """Cover lazy local-costmap initialization during point-goal acceptance."""
    import threading
    from nav_msgs.msg import OccupancyGrid, Odometry
    confirm_software_stop(rospy, True)
    confirm_stationary(rospy, Odometry)
    grid = tracker_map_snapshot(rospy)
    process = tracker_process_identity()
    stopped = threading.Event()
    errors = []
    publisher = rospy.Publisher('/lqr_path_track/map_for_costmap', OccupancyGrid, queue_size=1, latch=False)
    def changed(message):
        if ((getattr(message, '_connection_header', {}) or {}).get('callerid') != '/jmap_server_node'
                or message.header.stamp != grid.header.stamp):
            errors.append('native_tracker_map_changed');stopped.set()
    subscriber = None
    def deliver():
        end = time.monotonic() + 30.
        try:
            while not stopped.wait(.5):
                if time.monotonic() >= end:
                    raise RuntimeError('native_tracker_map_delivery_expired')
                if tracker_process_identity() != process:
                    raise RuntimeError('native_navigation_tracker_restarted')
                publisher.publish(grid)
        except Exception:
            errors.append('native_tracker_map_delivery_failed');stopped.set()
    def check():
        if errors:
            raise RuntimeError(errors[0])
    thread = threading.Thread(target=deliver, name='tracker-map-delivery', daemon=True)
    try:
        subscriber = rospy.Subscriber('/map', OccupancyGrid, changed, queue_size=1)
        thread.start()
        yield check
    finally:
        stopped.set()
        if thread.ident is not None:
            thread.join(timeout=2.)
        if subscriber is not None:
            subscriber.unregister()
        publisher.unregister()

def ensure_tracker_map_ready(rospy):
    """Recover StaticLayer startup waiting on an already published internal map.

    The vendor can deliver its latched intraprocess map to the global layer but
    leave the later local layer waiting indefinitely. Re-deliver that exact map
    over TCPROS while held; never generate a map, goal or velocity command.
    """
    from jaten_msgs.msg import MotionState, PathTrackState
    from nav_msgs.msg import OccupancyGrid, Odometry

    def ready(timeout):
        try:
            motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=timeout)
            return tracker_live_message(motion)
        except rospy.ROSException:
            return False

    if ready(1.):
        return
    process = tracker_process_identity()
    confirm_software_stop(rospy, True)
    confirm_stationary(rospy, Odometry)
    grid = tracker_map_snapshot(rospy)
    publisher = rospy.Publisher('/lqr_path_track/map_for_costmap', OccupancyGrid, queue_size=1, latch=False)
    try:
        time.sleep(.3)
        for _ in range(3):
            confirm_software_stop(rospy, True)
            confirm_stationary(rospy, Odometry)
            if tracker_process_identity() != process:
                raise RuntimeError('native_navigation_tracker_restarted')
            publisher.publish(grid)
            time.sleep(.15)
    finally:
        publisher.unregister()
    if not ready(3.):
        raise RuntimeError('native_tracker_map_initialization_unconfirmed')
    path = rospy.wait_for_message('/mpc_path_track/path_track_state', PathTrackState, timeout=2.)
    if not tracker_live_message(path) or tracker_process_identity() != process:
        raise RuntimeError('native_tracker_map_initialization_unconfirmed')
    confirm_software_stop(rospy, True)
    confirm_stationary(rospy, Odometry)


def confirm_empty_held_tracker(rospy, Odometry):
    """A rejected cancel is idempotent only with an empty, finished tracker."""
    from jaten_msgs.msg import PathTrackState, MotionState
    confirm_software_stop(rospy, True)
    def empty():
        path = rospy.wait_for_message('/mpc_path_track/path_track_state', PathTrackState, timeout=2.)
        motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=2.)
        if (not tracker_live_message(path) or not tracker_live_message(motion)
                or path.num_edge_remain != 0 or list(path.edges_remain)
                or motion.motion_type != 2):
            raise RuntimeError('native_tracker_cancel_rejected_and_not_empty')
    empty()
    confirm_stationary(rospy, Odometry)
    empty()
    confirm_software_stop(rospy, True)


def confirm_tracker_cancel(rospy, Odometry, request_id):
    """Confirm this CANCEL emptied the queue, independent of stale motion enum."""
    from jaten_msgs.msg import PathTrackState
    confirm_software_stop(rospy, True)
    end = time.monotonic() + 4.
    count = 0
    retained = 0
    while time.monotonic() < end:
        try:
            path = rospy.wait_for_message('/mpc_path_track/path_track_state', PathTrackState, timeout=1.)
        except rospy.ROSException:
            count = retained = 0
            continue
        if (tracker_live_message(path) and path.last_request_id == request_id
                and path.last_request_op.operation == 5 and path.num_edge_remain == 0
                and not list(path.edges_remain)):
            count += 1
            if count >= 2:
                confirm_stationary(rospy, Odometry)
                confirm_software_stop(rospy, True)
                return
        else:
            count = 0
            if (tracker_live_message(path) and path.last_request_id == request_id
                    and path.last_request_op.operation == 5
                    and path.num_edge_remain > 0 and list(path.edges_remain)):
                retained += 1
            else:
                retained = 0
    if retained >= 2:
        raise RuntimeError('native_tracker_cancel_queue_retained')
    raise RuntimeError('native_tracker_cancel_unconfirmed')


def cancel_tracker_held(rospy, request, producer_cancelled):
    """Recover a vendor queue that refuses CANCEL during avoidance, held only."""
    try:
        tracker_command(rospy, 5, request)
        confirm_tracker_cancel_runtime(rospy)
        return
    except RuntimeError as exc:
        if str(exc) not in ('native_tracker_cancel_rejected_while_avoiding',
                            'native_tracker_cancel_queue_retained',
                            'native_tracker_cancel_in_progress',
                            'native_tracker_cancel_fsm_stale') or not producer_cancelled:
            raise
    restart_tracker_held(rospy, request)


def restart_tracker_held(rospy, request):
    """Restart only the verified tracker after its producer has been cancelled."""
    from nav_msgs.msg import Odometry
    import xmlrpc.client
    import rosgraph
    confirm_software_stop(rospy, True)
    confirm_stationary(rospy, Odometry)
    old = tracker_process_identity()
    # Restart only the known respawned factory tracker, never controller/motor
    # processes or the task producer. The latter must already confirm cancel.
    executable = os.path.realpath('/proc/%d/exe' % old[1])
    if executable != '/opt/jaten/lib/lqr_path_track/lqr_path_track_node':
        raise RuntimeError('native_tracker_recovery_process_unconfirmed')
    class Transport(xmlrpc.client.Transport):
        def make_connection(self, host):
            connection = super().make_connection(host)
            connection.timeout = 1.
            return connection
    with xmlrpc.client.ServerProxy(old[0], transport=Transport()) as proxy:
        code, _, _ = proxy.shutdown('/motus_navigation_rpc', 'Clear rejected avoidance task while chassis held')
    if code != 1:
        raise RuntimeError('native_tracker_recovery_restart_rejected')
    end = time.monotonic() + 15.
    while time.monotonic() < end:
        try:
            if tracker_process_identity() != old:
                master = rosgraph.Master('/motus_navigation_rpc')
                if dict(master.getSystemState()[2]).get('/path_track_request_service') == ['/lqr_path_track']:
                    break
        except RuntimeError:
            pass
        time.sleep(.2)
    else:
        raise RuntimeError('native_tracker_recovery_restart_unconfirmed')
    ensure_tracker_map_ready(rospy)
    tracker_command(rospy, 5, request)
    confirm_tracker_cancel_runtime(rospy)
    confirm_software_stop(rospy, True)
    confirm_stationary(rospy, Odometry)


def confirm_tracker_cancel_runtime(rospy):
    """An empty cancelled queue must not retain an executing empty trajectory."""
    from jaten_msgs.msg import MotionState
    from nav_msgs.msg import Path as RosPath
    end, finished_since, finished_count, stale_count = time.monotonic() + 3., None, 0, 0
    while time.monotonic() < end:
        motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=1.)
        if not tracker_live_message(motion):
            raise RuntimeError('native_tracker_cancel_unconfirmed')
        if motion.motion_type == 2:
            now = time.monotonic()
            finished_since = now if finished_since is None else finished_since
            finished_count += 1
            stale_count = 0
            if finished_count >= 3 and now - finished_since >= .3:
                return
            continue
        finished_since, finished_count = None, 0
        if motion.motion_type != 1:
            raise RuntimeError('native_tracker_cancel_unconfirmed')
        path = rospy.wait_for_message('/lqr_path_track/tracking_path', RosPath, timeout=1.)
        if not tracker_live_message(path) or path.poses:
            raise RuntimeError('native_tracker_cancel_unconfirmed')
        stale_count += 1
        if stale_count >= 2:
            raise RuntimeError('native_tracker_cancel_fsm_stale')
    raise RuntimeError('native_tracker_cancel_unconfirmed')


def confirm_software_stop(rospy, expected, require_healthy=False):
    from jaten_msgs.msg import RobotChassisState
    end = time.monotonic() + 3.
    while time.monotonic() < end:
        state = rospy.wait_for_message('/jaten_behavior_manager/robot_state', RobotChassisState, timeout=1.)
        if require_healthy and (state.estop or state.bumper or state.driver_error):
            raise RuntimeError('chassis_hardware_stop_or_fault_active')
        if state.soft_estop == expected:
            return
    raise RuntimeError('chassis_software_stop_feedback_unconfirmed')


def ensure_native_planner(rospy, source=None, directory=None):
    """Apply the supported Navfn fallback per factory stack boot, while held."""
    import rosgraph
    import xmlrpc.client
    from nav_msgs.msg import Odometry
    master=rosgraph.Master('/motus_navigation_rpc')
    key='/lqr_path_track/global_planner_plugin'
    current=master.getParam(key)
    if current == 'navfn/NavfnROS':
        return
    if current != 'mcrp_global_planner/MCRPlanner':
        raise RuntimeError('native_navigation_unknown_planner')
    source=source or Path('/opt/jaten/share/lqr_path_track/params/global_params/lqr_global_planner_params.yaml')
    directory=directory or Path.home()/'.motus/driver-navigation'
    text=source.read_text()
    updated,count=re.subn(r'(?m)^global_planner_plugin\s*:[^\n]*',
                         'global_planner_plugin: "navfn/NavfnROS"',text)
    if count != 1:
        raise RuntimeError('native_navigation_planner_config_unrecognized')
    confirm_software_stop(rospy,True,require_healthy=True)
    confirm_stationary(rospy,Odometry)
    directory.mkdir(parents=True,exist_ok=True,mode=0o700)
    target=directory/'global_planner.yaml'
    temporary=directory/'global_planner.yaml.new'
    temporary.write_text(updated);temporary.chmod(0o600);temporary.replace(target)
    startup='/lqr_path_track/startup_global_planner_yaml'
    rollback={'previous_plugin':current,'previous_startup_yaml':master.getParam(startup),
              'source':str(source),'source_sha256':hashlib.sha256(text.encode()).hexdigest()}
    record=directory/'rollback.json';record.write_text(json.dumps(rollback));record.chmod(0o600)
    old=tracker_process_identity()
    class Transport(xmlrpc.client.Transport):
        def make_connection(self,host):
            connection=super().make_connection(host);connection.timeout=1.;return connection
    master.setParam(startup,str(target));master.setParam(key,'navfn/NavfnROS')
    with xmlrpc.client.ServerProxy(old[0],transport=Transport()) as proxy:
        code,_,_=proxy.shutdown('/motus_navigation_rpc','Select supported Navfn fallback while chassis held')
    if code != 1:
        raise RuntimeError('native_navigation_planner_restart_rejected')
    deadline=time.monotonic()+22.
    while time.monotonic()<deadline:
        try:
            if (tracker_process_identity()!=old and master.getParam(key)=='navfn/NavfnROS'
                    and master.getParam(startup)==str(target)
                    and dict(master.getSystemState()[2]).get('/move_base/make_plan')==['/lqr_path_track']):
                confirm_software_stop(rospy,True,require_healthy=True)
                confirm_stationary(rospy,Odometry)
                ensure_tracker_map_ready(rospy)
                return
        except (OSError,RuntimeError):
            pass
        time.sleep(.2)
    try:
        master.setParam(startup, rollback['previous_startup_yaml'])
        master.setParam(key, current)
    except Exception:
        pass
    raise RuntimeError('native_navigation_planner_restart_unconfirmed')


def ensure_navfn_footprint_inflation(rospy, clearance):
    """Navfn needs inflated obstacle costs covering the configured footprint."""
    import ast
    import rosgraph
    from nav_msgs.msg import Odometry
    from dynamic_reconfigure.srv import Reconfigure
    from dynamic_reconfigure.msg import Config, DoubleParameter
    master = rosgraph.Master('/motus_navigation_rpc')
    prefix = '/lqr_path_track/global_costmap/'
    footprint = master.getParam(prefix + 'footprint')
    if isinstance(footprint, str):
        footprint = ast.literal_eval(footprint)
    expected_footprint = ((.34, .34), (.34, -.34), (-.34, -.34), (-.34, .34))
    if (not isinstance(footprint, (list, tuple)) or len(footprint) != len(expected_footprint)
            or any(not isinstance(point, (list, tuple)) or len(point) != 2
                   or any(type(coord) not in (int, float) or not math.isfinite(coord) for coord in point)
                   or abs(point[0] - ref[0]) > 1e-4 or abs(point[1] - ref[1]) > 1e-4
                   for point, ref in zip(footprint, expected_footprint))):
        raise RuntimeError('native_navigation_footprint_unrecognized')
    padding = master.getParam(prefix + 'footprint_padding')
    current = master.getParam(prefix + 'inflation_layer/inflation_radius')
    if (type(padding) not in (int, float) or not 0 <= padding <= .05
            or type(current) not in (int, float) or not math.isfinite(current) or current < 0):
        raise RuntimeError('native_navigation_inflation_config_unrecognized')
    # Never reduce an existing margin. The circumscribed footprint plus the
    # requested surface clearance gives Navfn costs for a traversable corridor.
    required = math.ceil((math.sqrt(2) * (.34 + padding) + clearance) * 100) / 100
    if current >= required:
        return
    confirm_software_stop(rospy, True, require_healthy=True)
    confirm_stationary(rospy, Odometry)
    service = prefix + 'inflation_layer/set_parameters'
    if dict(master.getSystemState()[2]).get(service) != ['/lqr_path_track']:
        raise RuntimeError('native_navigation_inflation_owner_unconfirmed')
    process = tracker_process_identity()
    config = Config()
    config.doubles = [DoubleParameter(name='inflation_radius', value=required)]
    response = rospy.ServiceProxy(service, Reconfigure)(config)
    values = {v.name: v.value for v in response.config.doubles}
    if (values.get('inflation_radius') != required
            or master.getParam(prefix + 'inflation_layer/inflation_radius') != required
            or tracker_process_identity() != process):
        raise RuntimeError('native_navigation_inflation_unconfirmed')
    confirm_software_stop(rospy, True, require_healthy=True)


def ensure_tracker_clearance(rospy, clearance, request=None):
    """Use the actual TEB namespace for the factory's duplicate baseline lookup.

    This build runs TEB at ~/TebLocalPlannerROS, but its point-goal validator
    reads ~/local_avoidance/planner/TebLocalPlannerROS instead. Lazy initialization
    leaves a 0.5 m default in the latter, rejecting subsequent 0.2 m requests.
    Mirror only the effective minimum clearance; do not alter the live planner.
    """
    import rosgraph
    from nav_msgs.msg import Odometry
    master = rosgraph.Master('/motus_navigation_rpc')
    if master.getParam('/lqr_path_track/planner/teb_plugin_name') != 'teb_local_planner/TebLocalPlannerROS':
        raise RuntimeError('native_navigation_unknown_local_planner')
    source = '/lqr_path_track/TebLocalPlannerROS/min_obstacle_dist'
    target = '/lqr_path_track/local_avoidance/planner/TebLocalPlannerROS/min_obstacle_dist'
    effective = master.getParam(source)
    if (type(effective) not in (int, float) or not math.isfinite(effective)
            or not 0 < effective <= clearance):
        raise RuntimeError('native_navigation_clearance_below_planner_baseline')
    previous = master.getParam(target) if master.hasParam(target) else None
    if previous is not None and previous not in (effective, .5):
        raise RuntimeError('native_navigation_clearance_baseline_unrecognized')
    marker = '/motus_kuavo/teb_clearance_binding'
    process = tracker_process_identity()
    expected = {'process': list(process), 'clearance': effective}
    if previous == effective and master.hasParam(marker) and master.getParam(marker) == expected:
        return
    confirm_software_stop(rospy, True, require_healthy=True)
    confirm_stationary(rospy, Odometry)
    if previous != effective:
        master.setParam(target, effective)
    # A warm tracker caches this baseline once. A param write cannot invalidate
    # that C++ cache; reset only once for this process/configuration binding.
    service = '/lqr_path_track/TebLocalPlannerROS/set_parameters'
    owners = dict(master.getSystemState()[2]).get(service)
    if owners is not None:
        if owners != ['/lqr_path_track']:
            raise RuntimeError('native_navigation_local_planner_owner_unconfirmed')
        restart_tracker_held(rospy, request if request is not None else {})
        process = tracker_process_identity()
    if master.getParam(target) != effective or master.getParam(source) != effective:
        raise RuntimeError('native_navigation_clearance_baseline_unconfirmed')
    master.setParam(marker, {'process': list(process), 'clearance': effective})


def ensure_point_navigation(rospy, names, service_types):
    """Select the factory direct-point adapter without bypassing task/cancel APIs.

    The leju wrapper constructs its downstream client once. A parameter write
    alone does not change that client; restart only this respawned wrapper while
    held, after cancelling its old task. Motor, mapping and planner owners stay up.
    Nothing here runs during boot/remote/base_drive preparation.
    """
    import rosgraph
    import rosservice
    import xmlrpc.client
    import xml.etree.ElementTree as ET
    from jaten_msgs.srv import leju_MoveToTarget
    from nav_msgs.msg import Odometry
    caller = '/motus_navigation_rpc'
    master = rosgraph.Master(caller)
    direct = '/path_sequence_executor/dispatch_direct_move_target'
    key = '/leju_node/service_move_to_target_driver'
    marker = '/motus_kuavo/direct_navigation_binding'

    class Transport(xmlrpc.client.Transport):
        def make_connection(self, host):
            connection = super().make_connection(host)
            connection.timeout = 1.
            return connection

    def node():
        uri = master.lookupNode('/leju_node')
        with xmlrpc.client.ServerProxy(uri, transport=Transport()) as proxy:
            code, _, pid = proxy.getPid(caller)
        if code != 1 or type(pid) is not int or pid <= 0:
            raise RuntimeError('native_navigation_wrapper_unavailable')
        return {'uri': uri, 'pid': pid, 'run_id': master.getParam('/run_id')}

    def services():
        owners = dict(master.getSystemState()[2])
        for action, name in names.items():
            headers = rosservice.get_service_headers(name, master.lookupService(name))
            if (owners.get(name) != ['/leju_node']
                    or headers.get('type') != service_types[action]._type
                    or headers.get('md5sum') != service_types[action]._md5sum):
                raise RuntimeError('native_navigation_wrapper_contract_mismatch')
        headers = rosservice.get_service_headers(direct, master.lookupService(direct))
        if (owners.get(direct) != ['/path_sequence_executor']
                or headers.get('type') != leju_MoveToTarget._type
                or headers.get('md5sum') != leju_MoveToTarget._md5sum):
            raise RuntimeError('native_navigation_direct_contract_mismatch')

    services()
    previous = master.getParam(key)
    if previous not in ('/path_sequence_executor/dispatch_move_target', direct):
        raise RuntimeError('native_navigation_unrecognized_point_binding')
    original = node()
    if previous == direct and master.hasParam(marker) and master.getParam(marker) == original:
        return
    # Refuse to stop an unmanaged/non-respawning wrapper on other vendor builds.
    launch = ET.parse('/opt/jaten/share/leju_mobile_base_msgs/launch/leju_node.launch')
    if not any(n.get('name') == 'leju_node' and n.get('pkg') == 'leju_mobile_base_msgs'
               and n.get('type') == 'leju_node' and n.get('respawn') == 'true'
               for n in launch.iter('node')):
        raise RuntimeError('native_navigation_wrapper_respawn_required')
    confirm_software_stop(rospy, True, require_healthy=True)
    confirm_stationary(rospy, Odometry)
    master.setParam(key, direct)
    with xmlrpc.client.ServerProxy(original['uri'], transport=Transport()) as proxy:
        code, _, _ = proxy.shutdown(caller, 'Select direct point navigation while held')
    if code != 1:
        master.setParam(key, previous)
        raise RuntimeError('native_navigation_wrapper_restart_rejected')
    end = time.monotonic() + 8.
    while time.monotonic() < end:
        try:
            current = node()
            if current != original and master.getParam(key) == direct:
                services()
                confirm_software_stop(rospy, True, require_healthy=True)
                master.setParam(marker, current)
                return
        except Exception:
            pass  # ROS services disappear briefly while roslaunch respawns it.
        time.sleep(.1)
    try:
        master.setParam(key, previous)
    except Exception:
        pass
    raise RuntimeError('native_navigation_wrapper_restart_unconfirmed')


def tracker_process_identity():
    """A respawned LQR process cannot confirm the previous goal's path."""
    import rosgraph
    import xmlrpc.client
    class BoundedTransport(xmlrpc.client.Transport):
        def make_connection(self, host):
            connection = super().make_connection(host)
            connection.timeout = 1.
            return connection
    try:
        uri = rosgraph.Master('/motus_navigation_rpc').lookupNode('/lqr_path_track')
        with xmlrpc.client.ServerProxy(uri, transport=BoundedTransport()) as proxy:
            code, _, pid = proxy.getPid('/motus_navigation_rpc')
        if code != 1 or type(pid) is not int or pid <= 0:
            raise ValueError('invalid_pid')
        return uri, pid
    except Exception:
        raise RuntimeError('native_navigation_tracker_unavailable') from None


def native_goal_error_guard(rospy):
    """Surface new, known factory point-goal rejections while still held."""
    import threading
    from jaten_msgs.msg import ErrorState
    issued = time.time()
    errors = []
    initial = threading.Event()
    armed = [False]
    def feedback(message):
        header = getattr(message, '_connection_header', {}) or {}
        stamp = message.header.stamp.to_sec()
        if header.get('callerid') != '/path_sequence_executor':
            return
        if not initial.is_set():
            initial.set()
            if header.get('latching') == '1':
                return  # Factory sends an unstamped latched previous result.
        if not armed[0] or message.status != 1 or (stamp > 0 and stamp < issued):
            return
        for code, detail in zip(message.fault_code, message.fault_message):
            if code.lower() == '0x03010103' and 'avoid_distance too small vs local planner baseline' in detail:
                errors.append('native_navigation_clearance_rejected')
            elif code.lower() == '0x03010102' and 'global planning failed' in detail:
                errors.append('native_navigation_global_plan_failed')
    subscriber = rospy.Subscriber('/system_error_state', ErrorState, feedback, queue_size=10)
    initial.wait(timeout=1.)
    armed[0] = True
    def check():
        if errors:
            raise RuntimeError(errors[0])
    return check, subscriber.unregister


def confirm_tracker_target(rospy, target, expected_process=None, guard=None):
    """Do not release a paused old path merely because a goal was queued."""
    from nav_msgs.msg import Path as RosPath
    end, since, count = time.monotonic() + 6., None, 0
    while time.monotonic() < end:
        if guard is not None:
            guard()
        if expected_process is not None and tracker_process_identity() != expected_process:
            raise RuntimeError('native_navigation_tracker_restarted')
        try:
            path = rospy.wait_for_message('/lqr_path_track/tracking_path', RosPath,
                                          timeout=min(1., max(.01, end - time.monotonic())))
        except rospy.ROSException:
            # Planning may not publish during the first one-second sample.
            # Keep the stop asserted for the complete bounded confirmation window.
            since, count = None, 0
            continue
        if expected_process is not None and tracker_process_identity() != expected_process:
            raise RuntimeError('native_navigation_tracker_restarted')
        if not tracker_live_message(path) or path.header.frame_id.strip('/') != 'map' or not path.poses:
            continue
        point = path.poses[-1].pose.position
        matches = math.hypot(point.x - target['x'], point.y - target['y']) <= .1
        now = time.monotonic()
        since = now if matches and since is None else since if matches else None
        count = count + 1 if matches else 0
        if since is not None and now - since >= .2 and count >= 3:
            if guard is not None:
                guard()
            return
    raise RuntimeError('native_tracker_target_unconfirmed')


def select_navigation_source(rospy, expected='nav_mpc_path_track'):
    """One finite switch request with a new mux acknowledgement, never a latch."""
    import threading
    from std_msgs.msg import String
    if expected not in ('nav_mpc_path_track', 'nav_mpc_move_base'):
        raise ValueError('unsupported_navigation_source')
    condition = threading.Condition()
    seen = {'initial': False, 'sent': False, 'source': None}
    def feedback(message):
        with condition:
            seen['initial'] = True
            if seen['sent']:
                seen['source'] = message.data
            condition.notify_all()
    subscriber = rospy.Subscriber('/twist_mux_new/out/nav_source_used', String, feedback, queue_size=10)
    publisher = None
    try:
        publisher = rospy.Publisher('/twist_mux_new/in/switch/nav_source', String, queue_size=1, latch=False)
        end = time.monotonic() + 3.
        with condition:
            while not seen['initial'] or not publisher.get_num_connections():
                remaining = end - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('native_navigation_mux_unavailable')
                condition.wait(min(.05, remaining))
            # Drain the initial retained value before issuing the switch.
            seen['sent'] = True
            publisher.publish(String(data=expected))
            while seen['source'] != expected:
                remaining = end - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('native_navigation_mux_handoff_unconfirmed')
                condition.wait(remaining)
    finally:
        subscriber.unregister()
        if publisher is not None:
            publisher.unregister()


def remote_joy_neutral(message, owner):
    header = getattr(message, '_connection_header', {}) or {}
    axes, buttons = getattr(message, 'axes', ()), getattr(message, 'buttons', ())
    return (isinstance(owner, str) and owner.startswith('/')
            and header.get('callerid') == owner and header.get('latching') == '0'
            and len(axes) == 8 and len(buttons) == 11
            and all(type(v) in (int, float) and math.isfinite(v) and abs(v) <= 1.05 for v in axes)
            and all(abs(axes[i]) <= .03 for i in (0, 1, 3, 4, 6, 7))
            and all(type(v) is int and v == 0 for v in buttons))


class UpperTopicObservation:
    """Read a verified upper publisher without registering it on the chassis.

    Uses the installed ROS TCPROS transport and message deserializer. Only
    master/publisher queries and subscriber connections are made; no topic is
    advertised or relayed into the chassis control graph.
    """
    def __init__(self, master, topic, message_type, owner, callback):
        import threading
        import xmlrpc.client
        from rospy.impl.tcpros_base import TCPROSTransport
        from rospy.impl.tcpros_pubsub import TCPROSSub
        class BoundedTransport(xmlrpc.client.Transport):
            def make_connection(self, host):
                connection = super().make_connection(host)
                connection.timeout = 1.
                return connection
        caller = '/kuavo5w_upper_idle_observer'
        self.closed, self.failed = threading.Event(), threading.Event()
        self.connection, self.thread = None, None
        try:
            with xmlrpc.client.ServerProxy(master, transport=BoundedTransport()) as proxy:
                code, _, state = proxy.getSystemState(caller)
                if code != 1 or dict(state[0]).get(topic) != [owner]:
                    raise RuntimeError('boot_remote_upper_publisher_unconfirmed')
                code, _, uri = proxy.lookupNode(caller, owner)
                if code != 1:
                    raise RuntimeError('boot_remote_upper_publisher_unavailable')
            with xmlrpc.client.ServerProxy(uri, transport=BoundedTransport()) as proxy:
                code, _, protocol = proxy.requestTopic(caller, topic, [['TCPROS']])
            if (code != 1 or not isinstance(protocol, (list, tuple)) or len(protocol) != 3
                    or protocol[0] != 'TCPROS' or not isinstance(protocol[1], str)
                    or type(protocol[2]) is not int or not 1 <= protocol[2] <= 65535):
                raise RuntimeError('boot_remote_upper_transport_unconfirmed')
            # Process all received frames: a short nonzero sample must reset
            # the quiet window even if zeros follow in the same socket read.
            self.connection = TCPROSTransport(TCPROSSub(topic, message_type,
                queue_size=None, tcp_nodelay=True), topic)
            self.connection.connect(protocol[1], protocol[2], uri, timeout=1.)
            header = self.connection.header
            if (header.get('callerid') != owner or header.get('type') != message_type._type
                    or header.get('md5sum') != message_type._md5sum):
                raise RuntimeError('boot_remote_upper_transport_identity_mismatch')
            def receive():
                try:
                    while not self.closed.is_set():
                        for message in self.connection.receive_once():
                            if not self.closed.is_set():
                                callback(message)
                except Exception:
                    if not self.closed.is_set():
                        self.failed.set()
                finally:
                    self.connection.close()
            self.thread = threading.Thread(target=receive, daemon=True, name='upper-idle-observer')
            self.thread.start()
        except Exception:
            self.unregister()
            raise

    def unregister(self):
        self.closed.set()
        if self.connection is not None:
            self.connection.close()
        if self.thread is not None:
            self.thread.join(timeout=.2)


def try_idle_handoff(rospy, request):
    """Reuse a healthy idle AUTO route without cycling the software stop.

    Active tasks and an existing software stop still use the held recovery
    path. Missing/stale feedback is an error, never evidence of an idle route.
    """
    from jaten_msgs.msg import RobotChassisState
    from nav_msgs.msg import Odometry

    def idle():
        state = rospy.wait_for_message('/jaten_behavior_manager/robot_state', RobotChassisState, timeout=2.)
        if state.estop or state.bumper or state.driver_error:
            raise RuntimeError('chassis_hardware_stop_or_fault_active')
        if state.soft_estop or state.manual_mode or state.mapping or not state.driver_enable:
            return False
        from jaten_msgs.msg import MotionState, PathTrackState
        motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=2.)
        path = rospy.wait_for_message('/mpc_path_track/path_track_state', PathTrackState, timeout=2.)
        if not tracker_live_message(motion) or not tracker_live_message(path):
            raise RuntimeError('chassis_idle_handoff_feedback_stale')
        return motion.motion_type == 2 and path.num_edge_remain == 0 and not list(path.edges_remain)

    if not idle():
        return None
    epoch = stop_epoch()
    process = tracker_process_identity()
    operation = request['operation']
    guard, close = remote_idle_guard(rospy, request.get('args', {}).get('g12_owner'),
        request.get('upper_master'), require_joy=operation == 'remote_ready', allow_disabled_output=True)
    try:
        def check():
            guard()
            if not idle() or tracker_process_identity() != process:
                raise RuntimeError('chassis_idle_handoff_state_changed')
            guard()
        confirm_stationary(rospy, Odometry, guard=check)
        check()
        def select():
            # Do not hold the stop-generation lock across blocking ROS reads.
            guard()
            if operation in ('remote_ready', 'upper_handoff'):
                select_navigation_source(rospy, 'nav_mpc_move_base')
            guard()
        guarded_navigation_release(epoch, select)
        check()
        result = {'success': True, 'stationary': True, 'software_estop': False,
                  'old_task_cancelled': True, 'released': False,
                  'completion_basis': 'fresh_idle_tracker_zero_sources_and_stationary_odometry'}
        if operation == 'upper_handoff':
            result['velocity_source'] = 'nav_mpc_move_base'
        return result
    finally:
        close()


def remote_idle_guard(rospy, owner, upper_master=None, require_joy=True, allow_disabled_output=False):
    """Live guard retained through mux selection and software-stop release.

    Ignore initial latched upper velocity alone: require >=3 callbacks spanning
    0.3s plus fresh nonlatched G12. No ROS input is fabricated by this probe.
    """
    import threading
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Bool
    lock, sample = threading.Lock(), {}
    def joy(message):
        with lock:
            sample.update(joy_at=time.monotonic(), neutral=remote_joy_neutral(message, owner))
    def velocity(message):
        values = (message.linear.x, message.linear.y, message.linear.z,
                  message.angular.x, message.angular.y, message.angular.z)
        header = getattr(message, '_connection_header', {}) or {}
        quiet = (header.get('callerid') == '/nodelet_manager'
                 and all(math.isfinite(v) and abs(v) <= 1e-6 for v in values))
        now = time.monotonic()
        with lock:
            if not quiet:
                sample.pop('since', None)
                sample['count'] = 0
            elif sample.get('quiet') is not True or now-sample.get('velocity_at', now) > .3:
                # Measure only from the first fresh zero after motion or a
                # stream gap, never from the last nonzero callback.
                sample.update(since=now, count=1)
            else:
                sample['count'] = sample.get('count', 0)+1
            sample.update(velocity_at=now, quiet=quiet)
    def enabled(message):
        header = getattr(message, '_connection_header', {}) or {}
        with lock:
            sample['disabled'] = (header.get('callerid') == '/nodelet_manager'
                                  and getattr(message, 'data', None) is False)
            if not sample['disabled']:
                sample.pop('disabled_since', None)
            elif 'disabled_since' not in sample:
                sample['disabled_since'] = time.monotonic()
    subscriptions = []
    def check():
        now = time.monotonic()
        with lock:
            # Disabled MPC publishes its final latched zero only once. Require
            # a verified live disable-state connection and a quiet observation
            # window; any nonzero output or enable callback revokes this path.
            disabled_idle = (allow_disabled_output
                and sample.get('disabled') is True and sample.get('quiet') is True
                and now-max(sample.get('since', now), sample.get('disabled_since', now)) >= .3)
            if ((require_joy and (sample.get('neutral') is not True or now-sample.get('joy_at', 0) > .3))
                    or (not disabled_idle and (sample.get('quiet') is not True
                        or now-sample.get('velocity_at', 0) > .3
                        or sample.get('count', 0) < 3 or now-sample.get('since', now) < .3))
                    or any(getattr(s, 'failed', None) is not None and s.failed.is_set()
                           for s in subscriptions)):
                raise RuntimeError('boot_remote_fresh_neutral_or_zero_output_unconfirmed')
    def close():
        for subscription in subscriptions:
            subscription.unregister()
    try:
        for topic, kind, callback, publisher in (('/joy', Joy, joy, owner),
                ('/move_base/base_cmd_vel', Twist, velocity, '/nodelet_manager'),
                ('/enable_vel_control_state', Bool, enabled, '/nodelet_manager')):
            if topic == '/joy' and not require_joy:
                continue
            if topic == '/enable_vel_control_state' and not allow_disabled_output:
                continue
            subscriptions.append(UpperTopicObservation(upper_master, topic, kind, publisher, callback)
                if upper_master else rospy.Subscriber(topic, kind, callback, queue_size=1, tcp_nodelay=True))
        end = time.monotonic()+3.
        while True:
            try:
                check()
                return check, close
            except RuntimeError:
                if time.monotonic() >= end:
                    raise
                time.sleep(.02)
    except Exception:
        close()
        raise


def main(request):
    if request['operation'] == 'camera_enable':
        card=request.get('args',{}).get('card')
        if card not in ('camera_left','camera_right'):
            raise ValueError('invalid_chassis_camera')
        os.environ['ROS_MASTER_URI']=request['master'];os.environ['ROS_IP']=request['ros_ip']
        os.environ.pop('ROS_HOSTNAME',None)
        sys.path[:0]=['/opt/ros/noetic/lib/python3/dist-packages','/opt/jaten/lib/python3/dist-packages']
        import rospy
        from std_srvs.srv import SetBool
        rospy.init_node('motus_camera_enable',anonymous=True,disable_signals=True,disable_rosout=True)
        name='/'+card+'/set_camera_enabled'
        rospy.wait_for_service(name,timeout=3.)
        return {'success':rospy.ServiceProxy(name,SetBool)(data=True).success is True}
    if request['operation'] == 'map_runtime_status':
        return map_runtime_status()
    if request['operation'] == 'map_delete_manifest':
        return map_delete_manifest(request.get('args', {}).get('map_name'))
    if request['operation'] in ('map_upload_begin', 'map_upload_abort', 'map_upload_chunk',
                                'map_upload_commit', 'map_delete'):
        return map_archive_write(request['operation'], request.get('args', {}))
    if request['operation'] in ('map_archive_manifest', 'map_archive_chunk'):
        return map_archive_read(request['operation'], request.get('args', {}))
    if request['operation'] == 'map_save_status':
        return map_save_status(request.get('args', {}).get('map_name'))
    if request['operation'] == 'standby_voice':
        return configure_standby_voice(request.get('args', {}).get('enabled', False))
    if request['operation'] == 'motion_music':
        return configure_motion_music(request.get('args', {}).get('enabled', False))
    if request['operation'] == 'map_identity':
        name = request.get('args', {}).get('map_name')
        if (not isinstance(name, str) or not name or len(name) > 80
                or any(c in name for c in '/\\') or any(ord(c) < 32 for c in name)):
            raise ValueError('invalid_map_name')
        digest = hashlib.sha256()
        root = Path('/home/jt/jmap_config/jmaps').resolve()
        for suffix in ('.pgm', '.yaml'):
            path = (root / (name + suffix)).resolve()
            if path.parent != root or not 0 < path.stat().st_size <= 32_000_000:
                raise RuntimeError('invalid_grid_map_file')
            with path.open('rb') as stream:
                digest.update(suffix.encode())
                while True:
                    chunk = stream.read(65536)
                    if not chunk:
                        break
                    digest.update(chunk)
        result = {'sha256': digest.hexdigest()}
        if request.get('args', {}).get('include_road_md5') is True:
            road = (root / (name + '.path')).resolve()
            if road.parent != root or not 0 < road.stat().st_size <= 32_000_000:
                raise RuntimeError('invalid_road_map_file')
            try:
                road_digest = hashlib.md5(usedforsecurity=False)
            except TypeError:
                # Factory Ubuntu 20.04 Python 3.8 predates this keyword.
                # MD5 is a vendor map identity, never authentication/security.
                road_digest = hashlib.md5()
            with road.open('rb') as stream:
                for chunk in iter(lambda: stream.read(65536), b''):
                    road_digest.update(chunk)
            result['road_md5'] = road_digest.hexdigest()
        return result
    os.environ['ROS_MASTER_URI'] = request['master']
    os.environ['ROS_IP'] = request['ros_ip']
    os.environ.pop('ROS_HOSTNAME', None)
    for path in ('/opt/ros/noetic/lib/python3/dist-packages', '/opt/jaten/lib/python3/dist-packages'):
        sys.path.insert(0, path)
    import rospy
    import rosgraph
    import rosservice
    from leju_mobile_base_msgs.srv import MoveToTarget, CheckArrived, SetDispatchMode
    from leju_mobile_base_msgs.msg import MoveToTargetOptions
    from nav_msgs.msg import Odometry
    rospy.init_node('motus_navigation_rpc', anonymous=True, disable_signals=True,
                    disable_rosout=True, log_level=rospy.ERROR)
    if request['operation'] == 'remote_preflight':
        from jaten_msgs.msg import RobotChassisState
        def read():
            value = rospy.wait_for_message('/jaten_behavior_manager/robot_state', RobotChassisState, timeout=2.)
            if (value.estop or value.bumper or value.driver_error or not value.driver_enable
                    or value.manual_mode or value.mapping or value.is_moving):
                raise RuntimeError('boot_remote_requires_healthy_idle_auto_chassis')
            return value
        read()
        confirm_stationary(rospy, Odometry)
        value = read()
        return {'agvState': {'isMapping': value.mapping, 'runningMode': 'AUTO',
                            'driverError': value.driver_error, 'estopButtonEvent': value.estop,
                            'bumperEvent': value.bumper, 'isEnable': value.driver_enable},
                'state': {'driving': value.is_moving},
                'completion_basis': 'chassis_local_ros_health_and_fresh_stationary_odometry'}
    if request['operation'] == 'held_stationary':
        # Read-only settlement of a completed preparation, never a substitute
        # for cancelling a known/uncertain navigation submission.
        from jaten_msgs.msg import MotionState
        confirm_software_stop(rospy, True)
        motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=2.)
        if not tracker_live_message(motion) or motion.motion_type != 2:
            raise RuntimeError('native_tracker_not_finished')
        confirm_stationary(rospy, Odometry)
        confirm_software_stop(rospy, True)
        return {'success': True, 'stationary': True, 'software_estop': True,
                'completion_basis': 'held_finished_tracker_and_fresh_stationary_odometry'}
    if request['operation'] == 'stationary':
        confirm_stationary(rospy, Odometry)
        return {'success': True, 'stationary': True, 'completion_basis': 'fresh_distinct_odometry'}
    if request['operation'] == 'manual_idle_stationary':
        from jaten_msgs.msg import RobotChassisState, MotionState
        def idle():
            state = rospy.wait_for_message('/jaten_behavior_manager/robot_state', RobotChassisState, timeout=2.)
            if (state.manual_mode is not True or state.mapping or state.estop
                    or state.bumper or state.driver_error or not state.driver_enable):
                raise RuntimeError('chassis_manual_idle_state_invalid')
            motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=2.)
            if not tracker_live_message(motion) or motion.motion_type != 2:
                raise RuntimeError('native_tracker_not_finished')
        idle()
        confirm_stationary(rospy, Odometry)
        idle()
        return {'success': True, 'stationary': True, 'manual_mode': True, 'native_tracker_idle': True}
    if request['operation'] == 'manual_auto_guard':
        from jaten_msgs.msg import RobotChassisState, MotionState
        state = rospy.wait_for_message('/jaten_behavior_manager/robot_state', RobotChassisState, timeout=2.)
        if (state.manual_mode is not True or state.mapping or state.estop
                or state.bumper or state.driver_error or not state.driver_enable):
            raise RuntimeError('chassis_manual_auto_guard_state_invalid')
        motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=2.)
        if not tracker_live_message(motion) or motion.motion_type != 2:
            raise RuntimeError('native_tracker_must_finish_before_auto')
        guard, close = remote_idle_guard(rospy, None, request.get('upper_master'), require_joy=False,
                                         allow_disabled_output=True)
        try:
            guard()
            confirm_stationary(rospy, Odometry, guard=guard)
            motion = rospy.wait_for_message('/mpc_path_track/motion_state', MotionState, timeout=2.)
            if not tracker_live_message(motion) or motion.motion_type != 2:
                raise RuntimeError('native_tracker_must_finish_before_auto')
            guard()
            return {'success': True, 'stationary': True, 'native_tracker_idle': True, 'upper_zero': True}
        finally:
            close()
    names = {'navigate': '/move_base/move_to_target', 'check': '/move_base/check_arrived',
             'cancel': '/move_base/set_dispatch_mode'}
    types = {'navigate': MoveToTarget, 'check': CheckArrived, 'cancel': SetDispatchMode}
    operation = request['operation']
    args = request.get('args', {})
    if operation in ('soft_stop', 'manual_hold', 'cancel'):
        stop_epoch(advance=True)
    # Verify the native cancellation and submission really have one owner.
    services = dict(rosgraph.Master('/motus_navigation_rpc').getSystemState()[2])
    owners = [services.get(name, []) for name in names.values()]
    if any(len(owner) != 1 for owner in owners) or len({owner[0] for owner in owners}) != 1:
        raise RuntimeError('native_navigation_services_need_one_common_owner')
    for action, name in names.items():
        headers = rosservice.get_service_headers(name, rosgraph.Master('/motus_navigation_rpc').lookupService(name))
        if headers.get('type') != types[action]._type:
            raise RuntimeError('native_navigation_service_type_mismatch')
        if action == 'cancel':
            types[action] = dispatch_service_class(types[action], headers.get('md5sum'))
        elif headers.get('md5sum') != types[action]._md5sum:
            raise RuntimeError('native_navigation_service_abi_mismatch')
    if operation == 'probe':
        return {'owner': owners[0][0], 'services': names}
    if operation in ('prepare', 'remote_ready', 'upper_handoff', 'soft_stop', 'manual_hold'):
        preparation_epoch = stop_epoch()
        from jaten_msgs.msg import RobotChassisState
        proxy = rospy.ServiceProxy(names['cancel'], types['cancel'])
        def state():
            return rospy.wait_for_message('/jaten_behavior_manager/robot_state', RobotChassisState, timeout=2.)
        def command(mode, allow_empty_cancel=False):
            request['_command_unresolved'] = True
            try:
                response = proxy(control_mode=mode)
            except Exception:
                request['_older_command_unresolved'] = True
                raise
            request['_command_unresolved'] = False
            if not response.success:
                if mode == 2 and allow_empty_cancel:
                    confirm_empty_held_tracker(rospy, Odometry)
                    return False
                raise RuntimeError('chassis_preparation_command_rejected')
            return True
        def healthy(value):
            if value.estop or value.bumper or value.driver_error:
                raise RuntimeError('chassis_hardware_stop_or_fault_active')
        if operation in ('soft_stop', 'manual_hold'):
            command(0)
            confirm_software_stop(rospy, True)
            if operation == 'soft_stop':
                if command(2, allow_empty_cancel=True):
                    cancel_tracker_held(rospy, request, True)
            confirm_stationary(rospy, Odometry)
            if not state().soft_estop:
                raise RuntimeError('chassis_soft_stop_unconfirmed')
            return {'success': True, 'stationary': True, 'software_estop': True,
                    'older_release_fenced': operation == 'soft_stop'}
        request['_preparation_stage'] = 'read_fault_state'
        healthy(state())
        request['_preparation_stage'] = 'idle_handoff'
        try:
            idle_result = try_idle_handoff(rospy, request)
        except Exception:
            # A failed hot handoff may already have changed the mux. Fence its
            # output exactly as on failure of the held handoff below.
            try:
                command(0)
            except Exception:
                pass
            raise
        if idle_result is not None:
            return idle_result
        request['_preparation_stage'] = 'hold_software_stop'
        command(0)
        confirm_software_stop(rospy, True)
        request['_preparation_stage'] = 'cancel_old_task'
        cancelled = command(2, allow_empty_cancel=True)
        request['_preparation_stage'] = 'pause_old_tracker'
        if cancelled:
            cancel_tracker_held(rospy, request, True)
        request['_preparation_stage'] = 'confirm_cancel_stationary'
        confirm_stationary(rospy, Odometry)
        current = state()
        healthy(current)
        released = bool(current.soft_estop)
        guard, close_guard = None, None
        try:
            if operation in ('remote_ready', 'upper_handoff'):
                if (current.manual_mode or current.mapping or not current.driver_enable):
                    raise RuntimeError('boot_remote_requires_healthy_auto_nonmapping')
                guard, close_guard = remote_idle_guard(rospy, args.get('g12_owner'), request.get('upper_master'),
                                                       require_joy=operation == 'remote_ready',
                                                       allow_disabled_output=True)
                select_navigation_source(rospy, 'nav_mpc_move_base')
                guard()
                current = state()
                healthy(current)
                if current.manual_mode or current.mapping or not current.driver_enable or not current.soft_estop:
                    raise RuntimeError('boot_remote_chassis_state_changed')
                guard()  # state() can block; do not release on an older neutral check.
            if released:
                request['_preparation_stage'] = 'release_software_stop'
                guarded_navigation_release(preparation_epoch, lambda: command(1))
            request['_preparation_stage'] = 'confirm_release_state'
            end = time.monotonic() + 3.
            while time.monotonic() < end:
                if guard is not None:
                    guard()
                current = state()
                if guard is not None:
                    guard()
                healthy(current)
                if not current.soft_estop:
                    request['_preparation_stage'] = 'confirm_release_stationary'
                    confirm_stationary(rospy, Odometry, guard=guard)
                    result = {'success': True, 'stationary': True, 'software_estop': False,
                              'old_task_cancelled': True, 'released': released}
                    if operation == 'upper_handoff':
                        result['velocity_source'] = 'nav_mpc_move_base'
                    return result
            raise RuntimeError('chassis_release_feedback_unconfirmed')
        except Exception:
            try:
                command(0)
            except Exception:
                pass
            raise
        finally:
            if close_guard is not None:
                close_guard()
    if operation not in names:
        raise ValueError('unsupported_navigation_operation')
    proxy = rospy.ServiceProxy(names[operation], types[operation])
    if operation == 'navigate':
        navigation_epoch = stop_epoch()
        # The upper controller's velocity switch and the chassis dispatcher
        # have independent ownership state. STATUS_IDLE gives the dispatcher
        # control without changing the chassis AUTO mode or its safety limits.
        # Keep the handoff in the same ordered RPC as goal submission.
        dispatch = rospy.ServiceProxy(names['cancel'], types['cancel'])
        options = MoveToTargetOptions()
        options.avoid_enabled = True  # Never expose an obstacle-disable switch.
        options.allow_rotation = True
        # Surface clearance, in addition to the configured robot footprint.
        # The vendor TEB baseline is 0.10 m; retain 0.20 m without imposing
        # the previous 0.50 m clearance on every direct-point task.
        options.avoid_distance = .2
        options.linear_velocity = args['speed']
        options.angular_velocity = .3
        options.position_threshold = .1
        options.angle_threshold = .1
        # Full-body control may already be enabled. Keep the chassis stopped
        # until the old tracker is held, the mux has acknowledged ownership,
        # and the replacement goal has actually been accepted.
        def mutate(callback):
            request['_command_unresolved'] = True
            result = callback()
            request['_command_unresolved'] = False
            return result
        map_delivery = None
        close_goal_guard = None
        try:
            request['_navigation_stage'] = 'hold_and_cancel'
            for mode in (0, 2):
                if not mutate(lambda: dispatch(control_mode=mode)).success:
                    raise RuntimeError('native_navigation_stop_or_cancel_rejected')
                if mode == 0:
                    confirm_software_stop(rospy, True)
            request['_navigation_stage'] = 'pause_old_tracker'
            cancel_tracker_held(rospy, request, True)
            confirm_stationary(rospy, Odometry)
            request['_navigation_stage'] = 'configure_point_navigation'
            ensure_native_planner(rospy)
            ensure_tracker_clearance(rospy, options.avoid_distance, request)
            ensure_navfn_footprint_inflation(rospy, options.avoid_distance)
            ensure_point_navigation(rospy, names, types)
            # The wrapper may have respawned with a new service URI.
            dispatch = rospy.ServiceProxy(names['cancel'], types['cancel'])
            proxy = rospy.ServiceProxy(names['navigate'], types['navigate'])
            request['_navigation_stage'] = 'dispatch_handoff'
            if not mutate(lambda: dispatch(control_mode=4)).success:  # STATUS_IDLE is not a mux switch.
                return {'success': False, 'stage': 'dispatch_handoff'}
            request['_navigation_stage'] = 'mux_handoff'
            select_navigation_source(rospy)
            request['_navigation_stage'] = 'goal_submit'
            planner_process = tracker_process_identity()
            delivery_context = tracker_map_delivery(rospy)
            check_map_delivery = delivery_context.__enter__()
            map_delivery = delivery_context
            check_goal_error, close_goal_guard = native_goal_error_guard(rospy)
            request['_goal_submitted'] = True
            response = mutate(lambda: proxy(x=args['x'], y=args['y'], theta=args['yaw'], options=options))
            if not response.success:
                return {name: getattr(response, name) for name in response.__slots__}
            if not getattr(response, 'task_id', ''):
                raise RuntimeError('native_navigation_task_id_missing')
            request['_navigation_stage'] = 'confirm_new_path'
            try:
                confirm_tracker_target(rospy, args, planner_process, guard=check_goal_error)
            except RuntimeError as exc:
                check_map_delivery()
                if str(exc) != 'native_tracker_target_unconfirmed':
                    raise
                # At an already-reached point the factory completes without
                # publishing a replacement path. Never resume the previous path.
                arrived = rospy.ServiceProxy(names['check'], types['check'])(
                    task_id=response.task_id, blocking=False, timeout=0.)
                if not (arrived.success is True and arrived.arrived is True and arrived.status == 2):
                    raise
                confirm_software_stop(rospy, True, require_healthy=True)
                confirm_stationary(rospy, Odometry)
                result = {name: getattr(response, name) for name in response.__slots__}
                result['arrived_while_held'] = True
                return result  # Driver must still verify map pose and this task's arrival.
            # Direct-point submission starts its own FSM. PATH_TRACK RESUME
            # is a different task family and is rejected by this vendor image.
            # The dispatcher hold stays asserted until path/mux verification.
            # Goal submission can itself change ownership on factory images.
            request['_navigation_stage'] = 'confirm_mux_handoff'
            check_map_delivery()
            check_goal_error()
            select_navigation_source(rospy)
            request['_navigation_stage'] = 'release_software_stop'
            confirm_software_stop(rospy, True, require_healthy=True)
            check_map_delivery()
            check_goal_error()
            if not guarded_navigation_release(navigation_epoch,
                    lambda: mutate(lambda: dispatch(control_mode=1))).success:
                raise RuntimeError('native_navigation_release_rejected')
            confirm_software_stop(rospy, False, require_healthy=True)
        except Exception:
            try:
                if not dispatch(control_mode=0).success:
                    request['_older_command_unresolved'] = True
                else:
                    confirm_software_stop(rospy, True)
            except Exception:
                request['_older_command_unresolved'] = True
            raise
        finally:
            try:
                if close_goal_guard is not None:
                    close_goal_guard()
            finally:
                if map_delivery is not None:
                    map_delivery.__exit__(None, None, None)
    elif operation == 'check':
        response = proxy(task_id=args['task_id'], blocking=False, timeout=0.)
    else:
        dispatch = rospy.ServiceProxy(names['cancel'], types['cancel'])
        if not dispatch(control_mode=0).success:
            raise RuntimeError('native_navigation_soft_stop_rejected')
        confirm_software_stop(rospy, True)
        # Cancel the task producer, but judge STOP by held output and measured
        # rest, not the factory tracker's sometimes-stale PAUSED state.
        cancelled, tracker_paused = False, False
        try:
            cancelled = proxy(control_mode=2).success is True
        except Exception:
            pass
        try:
            cancel_tracker_held(rospy, request, cancelled)
            tracker_paused = True
        except Exception:
            pass
        # Retain the physical hold even if the factory still reports TRACKING.
        # stop_epoch above prevents an older driver submit releasing it later.
        if not dispatch(control_mode=0).success:
            raise RuntimeError('native_navigation_soft_stop_rejected')
        confirm_software_stop(rospy, True)
        confirm_stationary(rospy, Odometry)
        confirm_software_stop(rospy, True)
        return {'success': True, 'stationary': True, 'software_estop': True,
                'older_release_fenced': True, 'cancel_accepted': cancelled,
                'tracker_pause_confirmed': tracker_paused,
                'completion_basis': 'held_output_stop_generation_and_fresh_stationary_odometry'}
    return {name: getattr(response, name) for name in response.__slots__}


def confirm_stationary(rospy, Odometry, guard=None):
    # A successful cancel response alone is not evidence of stopping.
    # Require new, distinctly stamped, stationary odometry spanning .3s.
    issued = time.time()
    end, since, previous = time.monotonic() + 5., None, None
    while time.monotonic() < end:
        if guard is not None:
            guard()
        try:
            msg = rospy.wait_for_message('/odom', Odometry, timeout=.1 if guard is not None else 1.)
        except rospy.ROSException:
            if guard is None:
                raise
            guard()
            continue
        if guard is not None:
            guard()
        stamp = msg.header.stamp.to_sec()
        if stamp <= issued or not 0 <= time.time() - stamp <= .5 or (previous is not None and stamp <= previous):
            continue
        previous = stamp
        twist = msg.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.linear.z,
                  twist.angular.x, twist.angular.y, twist.angular.z)
        stationary = all(math.isfinite(v) and abs(v) <= .01 for v in values)
        since = stamp if stationary and since is None else since if stationary else None
        if since is not None and stamp - since >= .3:
            return
    raise RuntimeError('native_navigation_stop_not_confirmed')


def rpc_error_code(exc):
    value = str(exc)
    if (isinstance(exc, RuntimeError) and re.fullmatch(r'[a-z][a-z0-9_]{0,159}', value)
            and value.startswith(('native_', 'chassis_', 'boot_remote_'))):
        return value
    return 'native_navigation_rpc_failed'


if __name__ == '__main__':
    request = None
    try:
        request = json.load(sys.stdin)
        print(json.dumps({'ok': True, 'result': main(request)}), flush=True)
    except Exception as exc:
        # A completed rejection/feedback failure can be stopped and retried.
        # A ROS transport failure may leave the controller service executing.
        if isinstance(request, dict) and request.get('operation') in ('prepare', 'remote_ready', 'upper_handoff', 'navigate'):
            stage_key = '_navigation_stage' if request['operation'] == 'navigate' else '_preparation_stage'
            result = {'success': False, 'stage': request.get(stage_key, 'validate_runtime'),
                      'error_code': rpc_error_code(exc),
                      'delivery_uncertain': bool(
                request.get('_command_unresolved') or request.get('_older_command_unresolved'))}
            if request['operation'] == 'navigate':
                result['goal_submitted'] = bool(request.get('_goal_submitted'))
            print(json.dumps({'ok': True, 'result': result}), flush=True)
        else:
            print(json.dumps({'ok': False, 'error': rpc_error_code(exc)}), flush=True)
