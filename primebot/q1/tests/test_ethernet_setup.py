"""Q1 Ethernet setup tests with simulated ip, ss, and arping responses."""
import json
import subprocess
import sys
import unittest
from contextlib import ExitStack
from ipaddress import IPv4Network
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ethernet_setup as setup


PEER = "10.1.1.100"
WIRED = "eno1"
WIFI = "wlan0"
SOURCE = "10.1.1.99"


def link(name, address=None):
    addresses = [] if address is None else [{"family": "inet", "local": address, "prefixlen": 24}]
    return {"ifname": name, "flags": ["UP", "BROADCAST", "MULTICAST"], "addr_info": addresses}


def address_command(action, source=SOURCE):
    cmd = ["ip", "-4", "address", action, source + "/24", "dev", WIRED]
    return cmd + ["noprefixroute"] if action == "add" else cmd


def route_command(action, source=SOURCE):
    return ["ip", "-4", "route", action, PEER + "/32", "dev", WIRED, "scope", "link", "src", source]


class EthernetSetupTest(unittest.TestCase):
    def setUp(self):
        self.links = [link(WIRED, "169.254.8.2"), link(WIFI, "192.168.4.2")]
        self.routes = [{"dst": "default", "dev": WIFI, "gateway": "192.168.4.1"}]
        self.sockets = ""
        self.responders = {(WIRED, PEER)}
        self.probes = []
        self.writes = []
        self.fail_command = None
        stubs = ExitStack()
        self.addCleanup(stubs.close)
        self.endpoint = stubs.enter_context(patch.object(
            setup, "wired_endpoint", side_effect=[RuntimeError("no direct route"), (WIRED, SOURCE)]))
        stubs.enter_context(patch.object(setup, "is_wired_port", side_effect=lambda name: name in {WIRED, "eno2"}))
        self.read = stubs.enter_context(patch.object(setup.subprocess, "check_output", side_effect=self.read_network))
        stubs.enter_context(patch.object(setup.subprocess, "run", side_effect=self.run_command))

    def read_network(self, cmd, **kwargs):
        if cmd == ["ip", "-j", "address", "show"]:
            return json.dumps(self.links)
        if cmd == ["ip", "-j", "-4", "route", "show", "table", "all"]:
            return json.dumps(self.routes)
        if cmd == ["ss", "-Hnt", "state", "established"]:
            return self.sockets
        self.fail(f"Unexpected network query: {cmd}")

    def run_command(self, cmd, **kwargs):
        if cmd[0] == "arping":
            interface, target = cmd[3], cmd[-1]
            self.assertEqual(cmd, ["arping", "-D", "-I", interface, "-c", "2", "-w", "3", target])
            self.assertEqual(kwargs["env"]["LC_ALL"], "C")
            self.probes.append((interface, target))
            received = int((interface, target) in self.responders)
            return subprocess.CompletedProcess(cmd, received, f"Sent 2 probes (2 broadcast(s))\n"
                                              f"Received {received} response(s)\n", "")
        self.assertEqual(cmd[:2], ["ip", "-4"])
        self.assertEqual(kwargs["check"], cmd[3] == "add")
        self.writes.append(cmd)
        if cmd == self.fail_command:
            raise subprocess.CalledProcessError(2, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    def test_reuse_existing_direct_route_only_after_peer_answers(self):
        self.endpoint.side_effect = [(WIRED, SOURCE), (WIRED, SOURCE)]
        setup.configure_ethernet(PEER)
        self.responders.clear()
        with self.assertRaisesRegex(RuntimeError, "no ARP response"):
            setup.configure_ethernet(PEER)
        self.assertEqual(self.probes, [(WIRED, PEER)] * 2)
        self.read.assert_not_called()
        self.assertEqual(self.writes, [])

    def test_onboard_local_route_needs_no_probe_or_changes(self):
        self.endpoint.side_effect = [None]
        setup.configure_ethernet(PEER)
        self.assertEqual(self.probes, [])
        self.read.assert_not_called()
        self.assertEqual(self.writes, [])

    def test_discovery_requires_exactly_one_wired_port_answering_for_peer(self):
        self.links.append(link("eno2"))
        self.endpoint.side_effect = RuntimeError("no direct route")
        for responders in [set(), {(WIRED, PEER), ("eno2", PEER)}]:
            with self.subTest(responders=responders):
                self.responders = responders
                self.probes.clear()
                with self.assertRaisesRegex(RuntimeError, "Expected one Ethernet port"):
                    setup.configure_ethernet(PEER)
                self.assertEqual(self.probes, [(WIRED, PEER), ("eno2", PEER)])
                self.assertEqual(self.writes, [])

    def test_protected_networks_include_other_interfaces_routes_gateways_and_ssh_peers(self):
        self.routes += [{"dst": "172.16.0.0/16", "dev": WIFI}, {"dst": "10.1.1.0/24", "dev": WIRED}]
        self.sockets = ("0 0 192.168.4.2:22 203.0.113.8:50000\n"
                        "0 0 [::ffff:192.168.4.2]:22 [::ffff:203.0.113.9]:50001\n"
                        "0 0 [2001:db8::1]:22 [2001:db8::2]:50002\n")
        self.assertCountEqual(setup.protected_networks(self.links, WIRED), list(map(IPv4Network, [
            "192.168.4.0/24", "192.168.4.1/32", "172.16.0.0/16", "203.0.113.8/32", "203.0.113.9/32",
        ])))

    def test_conflicting_wifi_subnet_or_established_peer_prevents_writes(self):
        self.endpoint.side_effect = RuntimeError("no direct route")
        for wifi, sockets in [("10.1.1.7", ""), ("192.168.4.2", f"0 0 192.168.4.2:22 {PEER}:45678\n")]:
            with self.subTest(wifi=wifi, sockets=sockets):
                self.links = [link(WIRED), link(WIFI, wifi)]
                self.sockets = sockets
                with self.assertRaisesRegex(RuntimeError, "overlaps another interface, route or connection"):
                    setup.configure_ethernet(PEER)
                self.assertEqual(self.writes, [])

    def test_setup_skips_protected_and_occupied_addresses_and_adds_only_peer_route(self):
        self.sockets = f"0 0 192.168.4.2:22 {SOURCE}:45000\n"
        self.responders.add((WIRED, "10.1.1.98"))
        source = "10.1.1.97"
        self.endpoint.side_effect = [RuntimeError("no direct route"), (WIRED, source)]
        setup.configure_ethernet(PEER)
        self.assertEqual(self.probes, [(WIRED, PEER), (WIRED, "10.1.1.98"), (WIRED, source)])
        self.assertEqual(self.writes, [address_command("add", source), route_command("add", source)])

    def test_no_free_source_address_leaves_network_untouched(self):
        self.responders.update((WIRED, f"10.1.1.{octet}") for octet in range(92, 100))
        with self.assertRaisesRegex(RuntimeError, "No free Q1 client address"):
            setup.configure_ethernet(PEER)
        self.assertEqual(self.writes, [])

    def test_arp_probe_failure_does_not_authorize_an_address(self):
        def fail_source_probe(cmd, **kwargs):
            if cmd[0] == "arping" and cmd[-1] == SOURCE:
                return subprocess.CompletedProcess(cmd, 2, "", "interface is down")
            return self.run_command(cmd, **kwargs)

        with patch.object(setup.subprocess, "run", side_effect=fail_source_probe):
            with self.assertRaisesRegex(RuntimeError, "ARP probe on eno1 was inconclusive"):
                setup.configure_ethernet(PEER)
        self.assertEqual(self.writes, [])

    def test_new_ssh_connection_during_address_selection_blocks_pending_changes(self):
        socket_snapshots = iter(["", f"0 0 192.168.4.2:22 {SOURCE}:45678\n"])

        def read_snapshot(cmd, **kwargs):
            return next(socket_snapshots) if cmd[0] == "ss" else self.read_network(cmd, **kwargs)

        self.read.side_effect = read_snapshot
        with self.assertRaisesRegex(RuntimeError, "Host network changed"):
            setup.configure_ethernet(PEER)
        self.assertEqual(self.probes, [(WIRED, PEER), (WIRED, SOURCE)])
        self.assertEqual(self.writes, [])

    def test_route_add_failure_rolls_back_only_the_new_address(self):
        self.fail_command = route_command("add")
        with self.assertRaises(subprocess.CalledProcessError):
            setup.configure_ethernet(PEER)
        self.assertEqual(self.writes, [address_command("add"), route_command("add"), address_command("del")])

    def test_route_verification_failure_rolls_back_in_reverse_order(self):
        self.endpoint.side_effect = [RuntimeError("no direct route"), (WIFI, "192.168.4.2")]
        with self.assertRaisesRegex(RuntimeError, "Routing policy did not select"):
            setup.configure_ethernet(PEER)
        self.assertEqual(self.writes, [address_command("add"), route_command("add"),
                                      route_command("del"), address_command("del")])

    def test_rollback_preserves_preexisting_wired_address(self):
        self.links[0] = link(WIRED, SOURCE)
        self.endpoint.side_effect = [RuntimeError("no direct route"), RuntimeError("route lost")]
        with self.assertRaisesRegex(RuntimeError, "route lost"):
            setup.configure_ethernet(PEER)
        self.assertEqual(self.writes, [route_command("add"), route_command("del")])


if __name__ == "__main__":
    unittest.main()
