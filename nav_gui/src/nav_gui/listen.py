"""Listening address of the GUI's web server (no Flask, no ROS: app.serve uses it, the unit tests import it)."""
import socket

ANY_V4 = "0.0.0.0"


def say(msg):
    print(msg, flush=True)       # stdout is a pipe under roslaunch / systemd: unflushed lines show up late or never


def listen_host(host, log=say):
    """The address to bind: `host`, or ANY_V4 when it is "::" (dual stack) and this host has no IPv6 (the kernel booted
    with ipv6.disable=1, as the Husky's: binding "::" fails with errno 97, EAFNOSUPPORT). One warning line via `log`."""
    if host != "::":
        return host
    try:
        socket.socket(socket.AF_INET6, socket.SOCK_STREAM).close()
    except OSError as e:
        log("[nav_gui] WARNING: no IPv6 on this host (%s): listening on %s (IPv4 only) instead of ::" % (e, ANY_V4))
        return ANY_V4
    return host
