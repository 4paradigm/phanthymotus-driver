"""Userspace candleLight transport for the pinned PiPER SDK."""
import os
from pathlib import Path
import platform
import threading
import time

from agilex.piper.completion import UnconfirmedMotion


class CanWriteUnconfirmed(UnconfirmedMotion):
    """A failed USB write cannot establish which target frames reached PiPER."""

    failure_code = 'can_write_unconfirmed'


_configured = False


def linux_adapters(sysfs=Path('/sys/bus/usb/devices')):
    # Exclude ambiguous serials even if only one node is mapped into Docker.
    adapters = {}
    if not sysfs.is_dir():
        return {}
    for path in sorted(sysfs.iterdir()):
        try:
            vid = (path / 'idVendor').read_text().strip()
            pid = (path / 'idProduct').read_text().strip()
            if (vid, pid) != ('1d50', '606f'):
                continue
            serial = (path / 'serial').read_text().strip()
            bus = int((path / 'busnum').read_text())
            address = int((path / 'devnum').read_text())
        except (OSError, ValueError):
            continue
        adapters[serial] = None if serial in adapters else (path.name, bus, address)
    return {key: value for key, value in adapters.items() if key and value}


def linux_address(serial, sysfs=Path('/sys/bus/usb/devices')):
    adapter = linux_adapters(sysfs).get(serial)
    if adapter is None:
        raise RuntimeError('找不到唯一匹配序列号的 PiPER candleLight USB-CAN 适配器')
    return adapter[1:]


def port(callback, index=0, *, serial=None):
    import can
    import usb.backend.libusb1
    import usb.core
    from piper_sdk.hardware_port import C_STD_CAN
    global _configured
    mac = platform.system() == 'Darwin'
    if not mac and (platform.system() != 'Linux' or not isinstance(serial, str) or not serial.strip()):
        raise RuntimeError('Linux candleLight transport requires a configured adapter serial')
    if not mac:
        import usb.util
    if mac and not _configured:
        import libusb_package

        backend = usb.backend.libusb1.get_backend
        usb.backend.libusb1.get_backend = lambda *args, **kwargs: backend(find_library=libusb_package.find_library)
        # candleLight on this Mac needs no kernel detach; libusb cannot detach
        # the reported Darwin kernel driver. This is scoped to the Mac runtime.
        usb.core.Device.is_kernel_driver_active = lambda self, interface: False
        _configured = True

    class USBPort(C_STD_CAN):
        def __init__(self):
            super().__init__(channel_name=index,bustype="gs_usb",expected_bitrate=1_000_000,
                             judge_flag=False,auto_init=False,callback_function=callback)
            self.tx_frames = []
            self.tx_lock = threading.Lock()
            self._keeper_serial = None

        def Init(self):
            if self.recv_bus is not None:
                return self.CAN_STATUS.INIT_CAN_BUS_IS_EXIST
            if mac:
                bus = can.Bus(interface="gs_usb", channel=index, bitrate=1_000_000)
            else:
                from agilex.piper import usb_keeper
                keeper = usb_keeper.active()
                if keeper is not None:
                    # The keeper opened this adapter once per enumeration and
                    # holds its receiver; adopt that handle so handover never
                    # closes it (a close would cut the bus's only ACK receiver
                    # and can hang the adapter firmware).
                    handle = keeper.acquire(serial)
                    self._keeper_serial = serial
                    self.recv_bus = self.send_bus = handle
                    return self.CAN_STATUS.INIT_CAN_BUS_OPENED_SUCCESS
                number, address = linux_address(serial)
                device = usb.core.find(idVendor=0x1d50, idProduct=0x606f, bus=number, address=address)
                if device is None:
                    raise RuntimeError('PiPER USB-CAN 已断开，请检查容器设备映射')
                try:
                    if device.serial_number != serial:
                        raise RuntimeError('PiPER USB-CAN 序列号已变化，请检查接线和设备映射')
                    if device.is_kernel_driver_active(0):
                        raise RuntimeError('PiPER USB-CAN 已由宿主机驱动占用，请使用对应的 SocketCAN 接口')
                finally:
                    usb.util.dispose_resources(device)
                bus = can.Bus(interface='gs_usb', channel=serial, bitrate=1_000_000,
                              bus=number, address=address)
                try:
                    if bus.gs_usb.gs_usb.serial_number != serial:
                        raise RuntimeError('PiPER USB-CAN 在连接时已变更，请重新核对接线')
                except BaseException:
                    bus.shutdown()
                    usb.util.dispose_resources(bus.gs_usb.gs_usb)
                    raise
            self.recv_bus = self.send_bus = bus
            return self.CAN_STATUS.INIT_CAN_BUS_OPENED_SUCCESS

        def ReadCanMessage(self):
            message = self.recv_bus.recv(timeout=.1)
            if message is None or (not mac and (not message.is_rx or message.is_error_frame or message.is_remote_frame)):
                return self.CAN_STATUS.READ_CAN_MSG_TIMEOUT
            # gs_usb timestamps count from adapter boot; the pinned SDK expects
            # Unix seconds. Use host receive time for its freshness checks.
            message.timestamp = time.time()
            self.callback_function(message)
            return self.CAN_STATUS.READ_CAN_MSG_OK

        def SendCanMessage(self, arbitration_id, data, dlc=8, is_extended_id=False):
            # A second, transport-level read-only gate for userspace USB.
            if arbitration_id != 0x4AF and os.environ.get("PIPER_MOTION_ENABLED","0") != "1":
                raise RuntimeError("USB-CAN 只读门禁拒绝控制帧")
            with self.tx_lock:
                try:
                    result = super().SendCanMessage(arbitration_id,data,dlc,is_extended_id)
                except Exception as exc:
                    raise CanWriteUnconfirmed(
                        f'PiPER USB-CAN {serial or index}: write 0x{arbitration_id:03X} '
                        f'unconfirmed: {exc}') from exc
                if result != self.CAN_STATUS.SEND_MESSAGE_SUCCESS:
                    raise CanWriteUnconfirmed(
                        f'PiPER CAN write 0x{arbitration_id:03X} unconfirmed: {result}')
                if mac:
                    self.tx_frames.append({"id":hex(arbitration_id),"data":bytes(data).hex()})
                return result

        def Close(self):
            if self.recv_bus is not None:
                bus = self.recv_bus
                self.recv_bus = self.send_bus = None
                keeper_serial, self._keeper_serial = self._keeper_serial, None
                try:
                    if keeper_serial is not None:
                        # Return the handle to the keeper; its receiver keeps
                        # ACKing on the bus so the arms never lose their
                        # listener across driver close/reconnect cycles.
                        from agilex.piper import usb_keeper
                        keeper = usb_keeper.active()
                        if keeper is not None:
                            keeper.release(keeper_serial)
                    else:
                        bus.shutdown()
                finally:
                    if not mac and keeper_serial is None:
                        usb.util.dispose_resources(bus.gs_usb.gs_usb)
            return self.CAN_STATUS.CLOSE_CAN_BUS_CONNECT_SHUT_DOWN

    return USBPort()
