# Network and Fast DDS Configuration

## 1. IP plan and topology

```mermaid
flowchart LR
  subgraph BASE["Base station LAN"]
    BC["Ubuntu 22.04 laptop<br/>192.168.10.10/24<br/>ROS_DOMAIN_ID=25"]
    BR["Rocket 5AC Lite + sector<br/>192.168.10.2"]
    BC --- BR
  end
  subgraph AIR["Transparent Layer-2 wireless bridge &lt; 100 m"]
    BR === RR
  end
  subgraph ROVER["Rover LAN"]
    RR["Rocket 5AC + omni<br/>192.168.10.3"]
    PI["Raspberry Pi 4<br/>192.168.10.20/24<br/>Discovery Server :11811"]
    C1["IP camera front<br/>192.168.10.101"]
    C2["IP camera rear<br/>192.168.10.102"]
    RR --- PI
    RR --- C1
    RR --- C2
  end
```

| Device | IP | Mask | Notes |
|---|---|---|---|
| Base computer | 192.168.10.10 | 255.255.255.0 | Dedicated Ethernet adapter to base Rocket; `network.base.interface` (placeholder `eth0`) |
| Base Rocket 5AC Lite | 192.168.10.2 | 255.255.255.0 | Management IP; configured out-of-band in Ubiquiti UI |
| Rover Rocket 5AC | 192.168.10.3 | 255.255.255.0 | Management IP |
| Raspberry Pi 4 | 192.168.10.20 | 255.255.255.0 | `eth0` (placeholder); runs Discovery Server UDP 11811 |
| Camera 1 (front) | 192.168.10.101 | 255.255.255.0 | Static; RTSP TCP 554 |
| Camera 2 (rear) | 192.168.10.102 | 255.255.255.0 | Static; RTSP TCP 554 |

- The radios are a transparent Layer-2 bridge; both wired LANs are one broadcast domain. No routing is required between 192.168.10.0/24 hosts.
- **Gateway:** `network.base.gateway` / `network.rover.gateway` are intentionally empty placeholders. Do not add a default route on the rover unless a router is explicitly placed on 192.168.10.0/24. If the base laptop needs internet while its Ethernet is dedicated to VISHWA, keep its Wi-Fi default route and add only the `192.168.10.0/24` route on the Ethernet interface (NetworkManager does this automatically for directly connected subnets). If a gateway is needed (e.g. a router at 192.168.10.1), set it on the rover only after verifying it does not steal DSCP/QoS treatment.
- **MTU:** keep 1500 end-to-end. Fast DDS RTPS messages are small; camera RTP packets are MTU-sized.
- Both computers must have **time synchronization not required for safety** (monotonic clocks are used for watchdogs); enabling `chrony`/NTP is still recommended for log correlation.

## 2. Environment variables

`setup_env.sh` in each bringup package reads `config/network.yaml`, renders the Fast DDS XML, and exports:

```bash
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ROS_DOMAIN_ID=25
ROS_LOCALHOST_ONLY=0
RMW_FASTRTPS_USE_QOS_FROM_XML=0
FASTRTPS_DEFAULT_PROFILES_FILE=~/.config/vishwa/fastdds_rover.xml   # or fastdds_base.xml
FASTDDS_DEFAULT_PROFILES_FILE=...                                  # future Fast DDS alias
```

`RMW_FASTRTPS_USE_QOS_FROM_XML=0` keeps ROS 2 node QoS (from `vishwa_common/config/qos_profiles.yaml`) authoritative. The XML supplies participant/transport/discovery settings and named QoS reference profiles. Both machines must use the same `ROS_DOMAIN_ID=25` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

Render manually:

```bash
source ~/vishwa_rover_ws/install/setup.bash
python3 ~/vishwa_rover_ws/install/vishwa_rover_bringup/lib/vishwa_rover_bringup/render_fastdds_profile.py \
  --role rover --network .../share/vishwa_rover_bringup/config/network.yaml \
  --template .../share/vishwa_rover_bringup/dds/fastdds_profile.xml.in \
  --output ~/.config/vishwa/fastdds_rover.xml
# base: --role base ...
```

Overrides honoured by `setup_env.sh`: `VISHWA_LOCAL_IP`, `VISHWA_DISCOVERY_SERVER_IP`, `VISHWA_DISCOVERY_SERVER_PORT`, `VISHWA_NETWORK_FILE`, `VISHWA_FASTDDS_PROFILE`.

## 3. Fast DDS profile (2.6.x / Humble)

Template: `src/vishwa_rover_bringup/dds/fastdds_profile.xml.in` (identical copy in base). Rendered examples: `dds/fastdds_rover.xml`, `dds/fastdds_base.xml`.

Key settings:
- Custom `UDPv4` transport only (`useBuiltinTransports=false`, `userTransports=vishwa_udp_transport`). No SHM, no TCP, no builtin multicast transport.
- `interfaceWhiteList` contains the **local IP address** (`192.168.10.20` rover, `192.168.10.10` base). This forces all DDS traffic onto the dedicated VISHWA interface and ignores Wi-Fi/loopback for remote traffic. (In XML the schema element is `<address>` inside `<interfaceWhiteList>` in Fast DDS 2.6.)
- Socket buffers 64 KiB, `maxMessageSize` 16384, `non_blocking_send=true`.
- Discovery protocol `CLIENT`, `discoveryServersList` with one `RemoteServer`:
  `prefix=44.53.00.5f.45.50.52.4f.53.49.4d.41`, locator `192.168.10.20:11811` (rover) / remote server for base.
- Named reference datawriter/reader profiles demonstrate history depth/resource limits/heartbeat tuning (reliable depth 5, best effort depth 1, heartbeat 100 ms, NACK response 5 ms). ROS 2 uses the identical policy values from `qos_profiles.yaml`.

Validate the XML syntax/load at any time:

```bash
source /opt/ros/humble/setup.bash
timeout 2 fastdds discovery -i 0 -l 127.0.0.1 -p 11811 \
  -x ~/.config/vishwa/fastdds_rover.xml   # must load with no XMLPARSER errors
```

> Note: `/opt/ros/humble/bin/fastdds` is a shell wrapper without a shebang; invoke it from bash (normal shell use) or via `bash $(which fastdds) ...`.

### Discovery Server vs static discovery — evaluation and decision

| Aspect | Discovery Server (chosen) | Static initial peers / multicast |
|---|---|---|
| Bridge multicast behaviour | None required for discovery; unicast only | Ubiquiti bridges often rate-limit/drop multicast; fragile |
| Fixed ports | One known server port 11811 + negotiated unicast data ports | Metatraffic unicast ports depend on participant ID (13660 + 2·id); a single fixed initial-peer port misses participants after restarts |
| Restart behaviour | Any client reconnects to the same server; server relays discovery | Need all participants to include current peers or rely on multicast |
| Discovery traffic | Low; clients register with one server | PDP announcements to all peers/multicast |
| Operational cost | One small daemon on rover, started by `rover_start.sh`; if it dies, discovery stops until restarted | No daemon |

**Chosen: single Discovery Server on the rover**, started before nodes. Servers/clients must share the same GUID prefix (printed at server startup; default server id 0 matches the profile).

```bash
# rover
fastdds discovery -i 0 -l 192.168.10.20 -p 11811
```

`rover_start.sh` runs this in the background and records `~/.ros/vishwa_discovery.pid` / `.log`. It refuses to start nodes if the server cannot bind.

**Introspection caveat:** with `CLIENT` participants, `ros2 topic list` and similar no-subscription introspection may show only partial graph information. `ros2 node list`, `ros2 topic echo <topic> <type>` (matching subscription), and all application nodes work. For full CLI introspection load a `SUPER_CLIENT` profile temporarily (same XML, change `<discoveryProtocol>SUPER_CLIENT</discoveryProtocol>` and set `FASTRTPS_DEFAULT_PROFILES_FILE` for that CLI command). Do not make application nodes SUPER_CLIENT; it increases discovery traffic.

## 4. Ports, protocols, firewall

| Traffic | Protocol | Ports (domain 25) | Direction | Notes |
|---|---|---|---|---|
| Discovery Server client↔server | UDP | 11811 | clients ↔ rover | Must be open on rover inbound; base outbound |
| DDS user traffic | UDP unicast | Dynamically negotiated in domain port range; well-known unicast metatraffic starts 13660, multicast 13650 (RTPS formula 7400 + 250·domain + offsets) | both | With Discovery Server, user traffic uses negotiated unicast ports; permit the rover/base host pairs on UDP 13650–13850 for simplicity, or track `ss -lunp` |
| RTSP control | TCP | 554 | base → cameras; rover status probe → camera:554 | Camera status only probes TCP connect |
| RTP media | UDP (if `rtsp_transport: udp`) | camera-configurable even ports (example 5000–5010) | camera → base | If RTSP over TCP (`rtsp_transport: tcp`, default), media is interleaved inside TCP 554; no RTP port range needed |
| ICMP echo | ICMP | – | base → rover/radios/cameras | Diagnostics pings |
| SSH (optional admin) | TCP | 22 | base → rover | Not required by the application |

Firewall examples (adapt interface names; install `ufw` if desired):

```bash
# Rover (allow only the VISHWA wired subnet; allow 11811 + DDS range; videos are outbound only)
sudo ufw allow in on eth0 from 192.168.10.0/24 to any port 11811 proto udp
sudo ufw allow in on eth0 from 192.168.10.0/24 to any port 13650:13850 proto udp
sudo ufw allow in on eth0 from 192.168.10.0/24 to any port 22 proto tcp
sudo ufw deny in on eth0
# Base
sudo ufw allow out on eth0 to 192.168.10.0/24
sudo ufw allow in on eth0 from 192.168.10.0/24 to any port 13650:13850 proto udp
sudo ufw deny in on eth0
```

Do not enable Docker/libvirt bridges on the VISHWA subnet; Fast DDS XML whitelists one IP so stray interfaces are ignored. If a firewall drops RTSP UDP RTP ports, switch the camera transport to `tcp` (RTSP interleaved) or open the configured even UDP range.

## 5. Traffic prioritisation (practical, beyond DDS QoS)

DDS reliable/best-effort QoS controls retransmission and history, **not** airtime priority through the Ubiquiti radios or Linux qdisc. Recommended layered measures:

1. **Keep total video below airtime capacity.** Two × 2 Mbps = 4 Mbps target. AirMAX AC links at <100 m normally have tens of Mbps, but always leave headroom; reduce camera bitrate (e.g. 1200–1500 kbps) when `network_check.sh` shows loss or latency growth.
2. **Separate video from control logically.** DDS control uses UDP ports 11811/13660+; video uses TCP 554 (or separate RTP UDP ports). Do not relay video into ROS topics or DDS. No high-rate sensor streams go over the wireless link in the default system.
3. **DSCP marking at the endpoints** (works only if radios honour WMM/DSCP; verify on the actual Ubiquiti firmware):
   - Mark control/safety DDS traffic EF (DSCP 46) on the dedicated interface; mark video CS1/AF11; mark SSH/background default.
   - Copy-paste helper (root, nftables; adjust `eth0`):
     ```bash
     sudo nft add table inet vishwa
     sudo nft 'add chain inet vishwa out { type route hook output priority mangle; policy accept; }'
     sudo nft 'add rule inet vishwa out oifname "eth0" udp dport { 11811, 13650-13850 } ip dscp set ef'
     sudo nft 'add rule inet vishwa out oifname "eth0" tcp dport 554 ip dscp set cs1'
     sudo nft 'add rule inet vishwa out oifname "eth0" udp dport 5000-5010 ip dscp set cs1'
     ```
     This marks all DDS traffic EF because DDS multiplexes topics on shared UDP ports. Since control bandwidth is tiny (Kbit/s), starving video slightly is acceptable; keep-video shaping below.
4. **Shape video egress** if cameras or a relay can saturate the link: e.g. on the rover, attach an HTB/TBF egress qdisc on `eth0` limiting camera-source traffic to ~4.5–5 Mbps; cameras themselves should already be configured to target bitrate.
5. **Ubiquiti settings:** bridge mode/transparent, fixed channel with clean spectrum, channel width giving comfortable margin, enable WMM/QoS if supported by the Rocket 5AC firmware, disable unnecessary management/airMAX features that add overhead, update firmware, align sector/omni antennas, verify signal (CCQ) in the radio UI. Do not assume AirMAX QoS maps Linux DSCP unless verified.
6. **QoS retransmission caution:** safety state and commands use reliable DDS with depth 1–10. On a degrading link, if retransmissions pile up, newest commands can be delayed; the watchdogs therefore stop the rover rather than applying stale commands. Heartbeats are best effort so liveness reflects the newest packet, not retransmitted old ones.

## 6. Bandwidth / latency / loss testing

```bash
# Rover
iperf3 -s

# Base – TCP throughput
iperf3 -c 192.168.10.20 -t 10 -i 1
# UDP test at 6 Mbit/s (control + two cameras headroom)
iperf3 -c 192.168.10.20 -u -b 6M -t 20 -i 1

# Ping/jitter/loss to all VISHWA nodes + cameras
~/vishwa_base_ws/scripts/network_check.sh base

# DDS-specific check: rover status echo latency/rate
source ~/vishwa_base_ws/env.sh
ros2 topic hz /rover/status          # expected ~5 Hz (CLI may need SUPER_CLIENT profile for hz/list; use echo --once otherwise)
ros2 topic echo --once /rover/status vishwa_interfaces/msg/RoverStatus

# Config/profile checks
ip -brief addr; ip route; ss -lunp | grep -E '11811|136[5-9][0-9]'
xmllint --noout ~/.config/vishwa/fastdds_base.xml
```

Wireless disconnection test: power off the rover radio or `sudo ip link set eth0 down` on the rover for >1 s while `/cmd_vel` is non-zero. Expected: rover `state=ESTOP_LATCHED`, source `base_link_loss`, motor and pump outputs off; no command from the base is required. Restoring the link and restarting heartbeats still requires the confirmed reset service. See `TESTING_GUIDE.md` Stage 5.

## 7. Firewall / radio checklist

- [ ] Base Ethernet is 192.168.10.10/24 on `network.base.interface`; Wi-Fi is not on 192.168.10.0/24.
- [ ] Rover Ethernet is 192.168.10.20/24 on `network.rover.interface`.
- [ ] Radio management IPs .2/.3 reachable; bridge association stable; CCQ good.
- [ ] UDP 11811 and DDS port range open; camera TCP 554 or RTP UDP range as configured.
- [ ] Both sides `ROS_DOMAIN_ID=25`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, matching `FASTRTPS_DEFAULT_PROFILES_FILE`.
- [ ] `rover_start.sh` running discovery server (log `~/.ros/vishwa_discovery.log`).
- [ ] Camera bitrate budget + DSCP/radio QoS applied and verified with iperf3/camera benchmark.
