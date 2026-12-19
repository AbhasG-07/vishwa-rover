#!/usr/bin/env python3
"""Render the Fast DDS profile for the rover or base station from network.yaml."""

from __future__ import annotations

import argparse
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


def render(role: str, network: dict, template: str, local_ip: str = "", server_ip: str = "", server_port: int = 0) -> str:
    if role not in ("rover", "base"):
        raise ValueError("role must be 'rover' or 'base'")
    net = network["network"]
    discovery = net["discovery"]
    if not local_ip:
        local_ip = str(net[role]["computer_ip"])
    if not server_ip:
        server_ip = str(discovery["server_ip"])
    if not server_port:
        server_port = int(discovery["server_port"])
    replacements = {
        "@ROLE@": role,
        "@LOCAL_IP@": local_ip,
        "@SERVER_IP@": server_ip,
        "@SERVER_PORT@": str(server_port),
        "@GUID_PREFIX@": str(discovery["server_guid_prefix"]),
        "@DOMAIN_ID@": str(net.get("ros_domain_id", 25)),
    }
    rendered = template
    for key, value in replacements.items():
        rendered = rendered.replace(key, value)
    leftover = sorted(set(re.findall(r"@[A-Z_]+@", rendered)))
    if leftover:
        raise ValueError(f"unreplaced template tokens: {leftover}")
    ET.fromstring(rendered)  # well-formed XML check
    return rendered


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--role", required=True, choices=["rover", "base"])
    parser.add_argument("--network", required=True, help="Path to network.yaml")
    parser.add_argument("--template", required=True, help="Path to fastdds_profile.xml.in")
    parser.add_argument("--output", default="", help="Output XML path (default ~/.config/vishwa/fastdds_<role>.xml)")
    parser.add_argument("--local-ip", default="", help="Override the local IP used in the transport white list (e.g. 127.0.0.1 for local tests)")
    parser.add_argument("--server-ip", default="", help="Override discovery server IP (e.g. 127.0.0.1 for local tests)")
    parser.add_argument("--server-port", type=int, default=0, help="Override discovery server port")
    args = parser.parse_args(argv)
    try:
        with open(args.network, "r", encoding="utf-8") as handle:
            network = yaml.safe_load(handle)
        template = Path(args.template).read_text(encoding="utf-8")
        rendered = render(args.role, network, template, args.local_ip, args.server_ip, args.server_port)
    except Exception as exc:
        print(f"render_fastdds_profile: {exc}", file=sys.stderr)
        return 1
    output = Path(args.output) if args.output else Path.home() / ".config" / "vishwa" / f"fastdds_{args.role}.xml"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(rendered, encoding="utf-8")
    print(str(output))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
