"""Process-wide keeper for candleLight USB-CAN adapters.

Bench findings this encodes (2026-12-16, Jetson + 2x candleLight + 4x PiPER):
- A PiPER streams feedback only while its CAN controller sees an ACK
  receiver. With none, its transmissions fail and the arm can wedge itself
  silent until it is powered off and on again.
- On these adapters every close/reopen cycle repeats MODE_RESET/MODE_START;
  the firmware's can_enable() can spin forever in the USB interrupt context
  when transitions race, and the device then stops responding even to
  enumeration until it loses power. python-can's shutdown() additionally
  runs stop->start->stop on every close.
- A transmission on a bus whose arm is silent queues an un-ACKable frame in
  the adapter and is the one observed trigger of that hang.

So the keeper opens every visible adapter once per enumeration, holds the
handle forever, never transmits, and hands the held handle to drivers in
this process (mac_can.USBPort). One adapter, one receiver, zero handover
gaps: arms are kept alive from driver startup, which is what makes the
motion planner card work out of the box for end users.
"""
import struct
import threading
import time

from agilex.piper.mac_can import linux_adapters

USB_VID, USB_PID = 0x1d50, 0x606f
GS_USB_BREQ_MODE = 2
GS_CAN_MODE_START = 1
GS_CAN_MODE_HW_TIMESTAMP = 0x10
GS_USB_BREQ_DEVICE_CONFIG = 5
GS_USB_BREQ_GET_STATE = 14
ADAPTER_STATES = ('error-active', 'error-warning', 'error-passive', 'bus-off', 'stopped', 'sleeping')


def open_receiver(serial, bus, address):
    import can
    from can.interfaces.gs_usb import GsUsbBus
    from gs_usb.constants import GS_CAN_MODE_HW_TIMESTAMP as _HW_TIMESTAMP
    assert _HW_TIMESTAMP == GS_CAN_MODE_HW_TIMESTAMP
    from gs_usb.gs_usb import GsUsb
    import usb.util

    class Receiver(GsUsbBus):
        def __init__(self):
            self._index = None
            self.gs_usb = GsUsb.find(bus=bus, address=address)
            if self.gs_usb is None or self.gs_usb.gs_usb.serial_number != serial:
                raise RuntimeError('PiPER USB-CAN serial changed during open')
            self.channel_info = serial
            self._can_protocol = can.CanProtocol.CAN_20
            self._bitrate = 1_000_000
            self.first_rx = None
            device = self.gs_usb.gs_usb
            try:
                if device.is_kernel_driver_active(0):
                    device.detach_kernel_driver(0)
                usb.util.claim_interface(device, 0)
                capability = self.gs_usb.device_capability
                self.gs_usb.device_flags = capability.feature & GS_CAN_MODE_HW_TIMESTAMP
                can.BusABC.__init__(self, channel=serial)
                # On process restart, leave an already streaming controller alone.
                self.first_rx = self._probe()
                if self.first_rx is None and self.gs_usb.device_flags:
                    # An adapter already started by an earlier process keeps the
                    # frame layout it was started with. Reading a timestamped
                    # layout off a stream that has none raises "unpack requires
                    # a buffer of 24 bytes" on every frame, so retry once
                    # without HW timestamps before calling the bus silent.
                    self.gs_usb.device_flags = 0
                    self.first_rx = self._probe()
                    if self.first_rx is None:
                        self.gs_usb.device_flags = capability.feature & GS_CAN_MODE_HW_TIMESTAMP
                if self.first_rx is None:
                    timing = can.BitTiming.from_sample_point(f_clock=capability.fclk_can,
                                                             bitrate=self._bitrate, sample_point=87.5)
                    self.gs_usb.set_timing(1, timing.tseg1 - 1, timing.tseg2, timing.sjw, timing.brp)
                    # GsUsb.start() USB-resets first, which interrupts the only
                    # CAN ACK path. Issue MODE_START directly on cold open.
                    device.ctrl_transfer(0x41, GS_USB_BREQ_MODE, 0, 0,
                                         struct.pack('<II', GS_CAN_MODE_START, self.gs_usb.device_flags),
                                         timeout=500)
            except BaseException:
                usb.util.dispose_resources(device)
                raise

        def _probe(self):
            """One read that reports a layout mismatch as silence, not an error.

            python-can unpacks the frame with the flags this handle was opened
            with. When they disagree with the running adapter, every read
            raises struct.error, which would otherwise abort the open.
            """
            try:
                return self.recv(timeout=.25)
            except Exception:
                return None

        def shutdown(self):
            # Release process ownership without disabling the CAN transceiver.
            can.BusABC.shutdown(self)
            if getattr(self, 'gs_usb', None) is not None:
                usb.util.dispose_resources(self.gs_usb.gs_usb)

    return Receiver()


def adapter_diagnostics(serial):
    """(sw_version, state, rxerr, txerr) via non-claiming control transfers, or None.

    Safe next to any open receiver: EP0 vendor requests with wIndex=0 never
    touch the claimed bulk interface. Firmware without GET_STATE stalls the
    request; that only makes this return None."""
    entry = linux_adapters().get(serial)
    if entry is None:
        return None
    import usb.core

    _, bus, address = entry
    try:
        device = usb.core.find(idVendor=USB_VID, idProduct=USB_PID, bus=bus, address=address)
        if device is None:
            return None
        config = bytes(device.ctrl_transfer(0xC0, GS_USB_BREQ_DEVICE_CONFIG, 0, 0, 12))
        sw_version = struct.unpack_from('<I', config, 4)[0]
        raw = bytes(device.ctrl_transfer(0xC0, GS_USB_BREQ_GET_STATE, 0, 0, 12))
        state, rxerr, txerr = struct.unpack('<III', raw)
        state_name = ADAPTER_STATES[state] if state < len(ADAPTER_STATES) else f'state{state}'
        return {'sw_version': sw_version, 'adapter_state': state_name,
                'rxerr': rxerr, 'txerr': txerr}
    except Exception:
        return None


class _Held:
    __slots__ = ('serial', 'entry', 'handle', 'acquired', 'paused', 'rx_total', 'rx_window',
                 'last_rx', 'opened_at', 'read_lock')

    def __init__(self, serial, entry, handle):
        self.serial = serial
        self.entry = entry
        self.handle = handle
        self.acquired = False
        self.paused = threading.Event()
        self.read_lock = threading.Lock()
        self.rx_total = self.rx_window = int(getattr(handle, 'first_rx', None) is not None)
        self.last_rx = time.monotonic() if self.rx_total else None
        self.opened_at = time.monotonic()


class UsbKeeper:
    SCAN_SECONDS = 2.0
    OPEN_RETRY_SECONDS = 30.0
    HEARTBEAT_SECONDS = 60.0

    def __init__(self):
        self._lock = threading.RLock()
        self._held = {}
        self._failures = {}
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        with self._lock:
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name='piper-usb-keeper', daemon=True)
                self._thread.start()

    def stop(self):
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(5)
        with self._lock:
            for serial in list(self._held):
                self._drop(serial, 'keeper stopped')

    def _run(self):
        next_scan = 0.0
        next_heartbeat = time.monotonic() + self.HEARTBEAT_SECONDS
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_scan:
                self._scan(now)
                next_scan = now + self.SCAN_SECONDS
            if now >= next_heartbeat:
                self._heartbeat()
                next_heartbeat = now + self.HEARTBEAT_SECONDS
            self._stop.wait(0.5)

    def _scan(self, now):
        visible = linux_adapters()
        with self._lock:
            for serial in list(self._held):
                entry = visible.get(serial)
                if entry is None:
                    self._drop(serial, '适配器已从总线消失')
                elif self._held[serial].entry != entry:
                    self._drop(serial, f'USB 重新枚举 ({self._held[serial].entry[0]} -> {entry[0]})')
            for serial, entry in visible.items():
                if entry is None or serial in self._held:
                    continue
                if now - self._failures.get(serial, 0.) < self.OPEN_RETRY_SECONDS:
                    continue
                try:
                    self._open(serial, entry)
                except Exception as exc:
                    self._failures[serial] = now
                    print(f'[usb-keeper] {serial[:6]} open failed ({exc.__class__.__name__}: '
                          f'{str(exc)[:100]})', flush=True)

    def _open(self, serial, entry):
        port, bus, address = entry
        handle = open_receiver(serial, bus, address)
        held = _Held(serial, entry, handle)
        self._held[serial] = held
        self._failures.pop(serial, None)
        print(f'[usb-keeper] {serial[:6]} held at {port} ({bus}:{address}); '
              'receiver stays on the bus from now on', flush=True)
        threading.Thread(target=self._read_loop, args=(held,),
                         name=f'piper-usb-keeper-{serial[:6]}', daemon=True).start()

    def _read_loop(self, held):
        while not self._stop.is_set():
            with self._lock:
                if self._held.get(held.serial) is not held:
                    return
                paused = held.paused.is_set()
            if paused:
                time.sleep(0.2)
                continue
            try:
                with held.read_lock:
                    if held.paused.is_set():
                        continue
                    message = held.handle.recv(timeout=.1)
            except Exception as exc:
                # A struct.error here means the adapter's frame layout differs
                # from the one this handle unpacks with. Flip the flag instead
                # of dropping the only receiver on the bus.
                if isinstance(exc, struct.error):
                    with held.read_lock:
                        gs = getattr(held.handle, 'gs_usb', None)
                        if gs is not None:
                            gs.device_flags = 0 if gs.device_flags else GS_CAN_MODE_HW_TIMESTAMP
                    continue
                with self._lock:
                    if self._held.get(held.serial) is held:
                        self._failures[held.serial] = time.monotonic()
                        self._drop(held.serial, f'接收失败 ({exc.__class__.__name__}: {str(exc)[:80]})')
                return
            if message is None:
                continue
            held.rx_total += 1
            held.rx_window += 1
            held.last_rx = time.monotonic()

    def _drop(self, serial, reason):
        with self._lock:
            held = self._held.pop(serial, None)
        if held is not None:
            held.paused.set()
            try:
                with held.read_lock:
                    held.handle.shutdown()
            except Exception:
                pass
            print(f'[usb-keeper] {serial[:6]} receiver dropped: {reason}', flush=True)

    def _heartbeat(self):
        now = time.monotonic()
        with self._lock:
            snapshot = [(held, held.rx_window) for held in self._held.values()]
            for held in self._held.values():
                held.rx_window = 0
        for held, window in snapshot:
            quiet = 'n/a' if held.acquired else (
                f'{now - held.last_rx:.1f}s ago' if held.last_rx else 'no frames yet')
            print(f'[usb-keeper] {held.serial[:6]} rx_total={held.rx_total} '
                  f'last_window={window} in_use={held.acquired} last_rx={quiet}', flush=True)

    def acquire(self, serial):
        with self._lock:
            held = self._held.get(serial)
            if held is None:
                entry = linux_adapters().get(serial)
                if entry is None:
                    raise RuntimeError('PiPER USB-CAN 适配器当前不可见，无法建立接收器')
                self._open(serial, entry)
                held = self._held[serial]
            if held.acquired:
                raise RuntimeError('PiPER USB-CAN 接收器已被本进程其他卡片占用；'
                                   '每只适配器同一时刻只能有一个接收方')
            held.acquired = True
            held.paused.set()
            # Drain a keeper receive that was already in flight before leasing.
            with held.read_lock:
                pass
            return held.handle

    def release(self, serial):
        with self._lock:
            held = self._held.get(serial)
            if held is not None:
                held.acquired = False
                held.paused.clear()

    def health(self):
        now = time.monotonic()
        with self._lock:
            held_list = list(self._held.values())
        report = {}
        for held in held_list:
            item = {'port': held.entry[0], 'in_use': held.acquired,
                    'rx_frames': held.rx_total,
                    'seconds_since_last_rx': round(now - held.last_rx, 1) if held.last_rx else None}
            if not held.acquired:
                diagnostics = adapter_diagnostics(held.serial)
                if diagnostics:
                    item.update(diagnostics)
            report[held.serial] = item
        return report


_KEEPER = None
_KEEPER_LOCK = threading.Lock()


def active():
    return _KEEPER


def start():
    global _KEEPER
    with _KEEPER_LOCK:
        if _KEEPER is None:
            keeper = UsbKeeper()
            keeper.start()
            _KEEPER = keeper
    return _KEEPER
