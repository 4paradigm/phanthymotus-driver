"""Reserve DDS domains for one simulated Q1 and its Core until test cleanup."""
import errno
import socket


def reserve_dds_domains(test_case):
    # TCP reservations are shared by processes using the same network namespace,
    # including host-network containers. DDS itself uses UDP on different ports.
    domains = []
    for domain in range(100, 200):
        reservation = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            reservation.bind(("127.0.0.1", 45000 + domain))
        except OSError as exc:
            reservation.close()
            if exc.errno == errno.EADDRINUSE:
                continue
            raise
        test_case.addCleanup(reservation.close)
        domains.append(domain)
        if len(domains) == 2:
            return tuple(domains)
    raise RuntimeError("No pair of DDS test domains is available")
