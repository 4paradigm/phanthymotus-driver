"""Prepare a direct Q1 Ethernet link before starting the unprivileged Driver."""
import json
import os
import re
import signal
import subprocess
import sys
from ipaddress import IPv4Address, IPv4Network, ip_interface

from sdk_network import is_wired_port, wired_endpoint


def ip_json(*args):
    return json.loads(subprocess.check_output(["ip", "-j", *args], text=True, timeout=5))


def arp_responds(interface, address):
    # DAD uses 0.0.0.0 as sender, including on an interface that has no IPv4 yet.
    result = subprocess.run(
        ["arping", "-D", "-I", interface, "-c", "2", "-w", "3", str(address)],
        capture_output=True, text=True, timeout=5, env={**os.environ, "LC_ALL": "C"},
    )
    # Distinguish an actual DAD outcome from a permission error or a link that
    # disappeared before sending a probe. Neither proves an address is free.
    report = re.search(r"^Sent ([1-9]\d*) probes .*\nReceived (\d+) response", result.stdout, re.M)
    if report:
        received = int(report[2]) > 0
        if result.returncode == int(received):
            return received
    raise RuntimeError(f"ARP probe on {interface} was inconclusive: {result.stderr.strip()}")


def ipv4_addresses(link):
    return [ip_interface(f"{item['local']}/{item['prefixlen']}") for item in link["addr_info"]
            if item["family"] == "inet"]


def candidate_port(link, network):
    flags = set(link.get("flags", []))
    if not {"UP", "BROADCAST", "MULTICAST"} <= flags or "NOARP" in flags:
        return False
    if not is_wired_port(link["ifname"]):
        return False
    # Preserve IPv4 link-local fallback and a manually assigned address on the
    # Q1 subnet. A port already serving another IP network is not a spare port.
    return all(addr.ip.is_link_local or addr.ip in network for addr in ipv4_addresses(link))


def protected_networks(links, interface):
    # Include local addresses even when NetworkManager used noprefixroute.
    networks = [addr.network for link in links if link["ifname"] != interface
                for addr in ipv4_addresses(link)]
    for route in ip_json("-4", "route", "show", "table", "all"):
        if route.get("gateway"):
            networks.append(IPv4Network(route["gateway"]))
        dst = route.get("dst", "default")
        if dst != "default" and route.get("dev") != interface:
            networks.append(IPv4Network(dst, strict=False))
    # A connected SSH client can live beyond the Wi-Fi gateway. Adding a more
    # specific route or a local address must not redirect its existing socket.
    sockets = subprocess.check_output(["ss", "-Hnt", "state", "established"], text=True, timeout=5)
    for line in sockets.splitlines():
        host = line.split()[-1].rsplit(":", 1)[0].strip("[]").removeprefix("::ffff:")
        if ":" not in host:
            networks.append(IPv4Network(host))
    return networks


def change(obj, action, *spec, check=True):
    return subprocess.run(["ip", "-4", obj, action, *spec], check=check, timeout=5)


def subnet_conflicts(network, peer, protected):
    return any(peer in item or (item.prefixlen < 32 and network.overlaps(item))
               for item in protected)


def configure_ethernet(peer):
    peer = IPv4Address(peer)
    network = IPv4Network(f"{peer}/24", strict=False)
    if (peer in (network.network_address, network.broadcast_address) or peer.is_multicast
            or peer.is_loopback or peer.is_reserved or peer.is_link_local
            or peer in IPv4Network("0.0.0.0/8")):
        raise ValueError(f"Expected a unicast Q1 Ethernet address, got {peer}")
    try:
        # Reuse a direct configured route, including local execution on the Q1.
        endpoint = wired_endpoint(str(peer))
    except (subprocess.CalledProcessError, RuntimeError):
        pass
    else:
        if endpoint is None or arp_responds(endpoint[0], peer):
            return
        raise RuntimeError(f"Existing wired route via {endpoint[0]} has no ARP response from Q1 {peer}")

    links = ip_json("address", "show")
    ports = [link["ifname"] for link in links
             if candidate_port(link, network) and arp_responds(link["ifname"], peer)]
    if len(ports) != 1:
        raise RuntimeError(f"Expected one Ethernet port answering for Q1 {peer}, found {ports}")
    interface = ports[0]

    # Use fresh interface/route information after the ARP discovery window.
    links = ip_json("address", "show")
    link = next((link for link in links if link["ifname"] == interface), None)
    if not link or not candidate_port(link, network):
        raise RuntimeError(f"Ethernet configuration changed on {interface}")
    protected = protected_networks(links, interface)
    if subnet_conflicts(network, peer, protected):
        raise RuntimeError(f"Q1 {peer} overlaps another interface, route or connection")
    source = next((addr.ip for addr in ipv4_addresses(link) if addr.ip in network), None)
    add_address = source is None
    if add_address:
        # Prefer the manufacturer's .99, with a bounded choice of alternatives.
        for last_octet in range(99, 91, -1):
            address = network.network_address + last_octet
            if address != peer and not any(address in item for item in protected):
                if not arp_responds(interface, address):
                    source = address
                    break
        if source is None:
            raise RuntimeError(f"No free Q1 client address on {interface}")

    # DHCP, an SSH connection or another setup process may have changed the
    # host while probing the candidate address. Leave concurrent work intact.
    current_links = ip_json("address", "show")
    current = next((item for item in current_links if item["ifname"] == interface), None)
    current_protected = protected_networks(current_links, interface)
    if (not current or not candidate_port(current, network)
            or ipv4_addresses(current) != ipv4_addresses(link)
            or subnet_conflicts(network, peer, current_protected)
            or any(source in item for item in current_protected)):
        raise RuntimeError("Host network changed during Q1 address selection")

    address_spec = [f"{source}/24", "dev", interface]
    route_spec = [f"{peer}/32", "dev", interface, "scope", "link", "src", str(source)]
    address_added = route_added = False
    try:
        if add_address:
            change("address", "add", *address_spec, "noprefixroute")
            address_added = True
        change("route", "add", *route_spec)
        route_added = True
        if wired_endpoint(str(peer)) != (interface, str(source)):
            raise RuntimeError(f"Routing policy did not select {source} for Q1 {peer}")
    except BaseException:
        if route_added:
            change("route", "del", *route_spec, check=False)
        if address_added:
            change("address", "del", *address_spec, check=False)
        raise


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    peer = os.environ.get("Q1_ROBOT_IP")
    if peer and not os.environ.get("Q1_FASTDDS_PROFILE"):
        try:
            configure_ethernet(peer)
        except (ValueError, FileNotFoundError) as exc:
            sys.exit(f"[q1] Ethernet configuration error: {exc}")
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            print(f"[q1] waiting for Q1 Ethernet: {exc}", flush=True)
            sys.exit(75)
