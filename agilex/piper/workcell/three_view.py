"""Serve the PiPER three-view sensor independently on the workstation."""

from http.server import ThreadingHTTPServer

from agilex.piper.three_view_card import ThreeViewLive
from common.vendor_runtime import DriverBundle, DualDomainROS2, make_handler, start_registration


PORT = 15802
DRIVER_ID = "piper-three-view-live"


def main():
    ros2 = DualDomainROS2(42, 42)
    bundle = DriverBundle([ThreeViewLive("piper_workstation_test", ros2)])
    handler = make_handler(lambda: bundle, DRIVER_ID, DRIVER_ID)
    with ThreadingHTTPServer(("127.0.0.1", PORT), handler) as server:
        ros2.start_spin()
        bundle.start_all()
        try:
            start_registration(PORT, {"name": "PiPER Three-View Live"}, DRIVER_ID)
            server.serve_forever()
        finally:
            bundle.stop_all()
            ros2.shutdown()


if __name__ == "__main__":
    main()
