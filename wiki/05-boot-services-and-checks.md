# 05 Boot services and checks

[← wiki home](README.md)

Files: `ros2_ws/src/uav_mission/systemd/`. The human installs and restarts services (`sudo`); agents print the commands.

## Services

| Service | Runs | Notes |
|---|---|---|
| `uav-camera` | `start_camera.sh`: realsense2_camera with `~/vio_config/d435i_vio.yaml` | USB/duplicate checks |
| `uav-cuvslam` | `start_cuvslam.sh`: cuVSLAM Docker | restarts with the camera |
| `uav-mission` | `start_mission.sh`: MAVROS + bridge + fc_status + mission + ch6 trigger + recorder; Cube-replug watchdog; `Restart=always` | **installed at boot** since 2026-11-18 |
| `uav-fclink` | `start_fclink.sh`: the same link **read-only** (no mission, can't arm) | conflicts with `uav-mission` |

```bash
sudo bash .../systemd/install_services.sh mission   # mission at every boot (disables fclink)
sudo bash .../systemd/install_services.sh fclink    # manual flying only (disables mission)
sudo systemctl start uav-fclink                     # read-only for this power-on only (stops uav-mission)
sudo systemctl restart uav-mission                  # reload code / mission file (disarmed only!)
systemctl status uav-mission;  journalctl -u uav-mission -f
```

Environment for all scripts: `uav_env.sh` (ROS domain, workspace, `UAV_MISSION_PARAMS` from `~/.uav_mission`).

## Health checks (read-only, safe any time)

| Script | PASS means |
|---|---|
| `check_camera.sh` | camera streaming at ~30 fps |
| `check_cuvslam.sh` | cuVSLAM ≥ 20 Hz |
| `check_fclink.sh` | MAVROS connected, Cube attitude/position ≥ 5 Hz, RC seen, bridge TRACKING, VIO to Cube ≥ 20 Hz; prints mode, EKF set, switch positions |
| `check_mission.sh` | mission node IDLE (or finished and disarmed: the next SD flip restarts it), preflight would accept a start now, SD (ch6) LOW; prints the mission file |
| `check_all.sh` | all four → `ALL READY` |

## Logs and recordings (`~/flight_logs/`)

- `boot####_<date>_<id>/`: per-boot service logs (`camera.log`, `cuvslam.log`, `mission.log`).
- `run####_<date>_mission/` (or `_fclink`): rosbag (mcap) of MAVROS, VIO, mission state, RC, battery for that power-on.
  **Run `sudo poweroff` before pulling the battery**, or the bag is left unindexed (fix: `ros2 bag reindex`).
- Analysed flights: `2026-11-18_outdoor_vio_flight/`, `first_autonomous_square_run0004/` (with `analyze_square.py`).
- Dates read `1969...` when the Orin had no network time; go by the run/boot number.

## Reaching the Orin

Live die-camera video (sweep missions): open `http://<orin address>:8081/` in a browser, e.g.
`http://192.168.55.1:8081/` over USB-C; see [04](04-missions.md#die-detector-die_detector-mvp-2).

| Link | Command | Needs | Use it for |
|---|---|---|---|
| **Tailscale** | `ssh uav-nd-orin@uav-nd-orin` (or the Orin's `100.x.y.z` from `tailscale ip -4`) | internet on the Orin **and** the laptop; Tailscale app on the laptop, logged in to the tailnet the Orin is on (or the device shared with you) | everyday and remote access; fixed name wherever the Orin's Wi-Fi is |
| **USB-C cable** | `ssh uav-nd-orin@192.168.55.1` | a **data** USB-C cable into the Orin's USB-C (flashing) port; laptop adapter set to **192.168.55.2/24** | the backup that always works, e.g. at the field with no network |
| **Bluetooth** | `ssh uav-nd-orin@169.254.77.1` | pairing once (`orin_setup/bluetooth_ssh/README.md`) | no network and no cable; ~10 m, slow, ground only (2.4 GHz like the RC link) |
| Wi-Fi direct | `ssh uav-nd-orin@<address>` | same network; address from `hostname -I`, changes | — prefer Tailscale |

Tailscale (installed 2026-12-10): `tailscaled` starts at boot. On the Orin: `tailscale status`, `tailscale ip -4`.
The health warning "enabling connmark rules … missing kernel module" is harmless: the Jetson kernel lacks a
firewall module that only exit-node / subnet-routing features use. To give a teammate access, share the
machine from the Tailscale admin console (Machines → uav-nd-orin → Share).

USB-C troubleshooting (Windows):
- **No new adapter appears in `Get-NetAdapter` when you plug in** → the cable is charge-only (2026-12-10: swapping
  the cable fixed it). On the Orin, `cat /sys/class/udc/*/state` shows `configured` when a laptop has connected.
- **Adapter appears but SSH times out** → set the fixed address (the L4T DHCP lease is 15 s and Windows doesn't
  renew it): `New-NetIPAddress -InterfaceAlias "<adapter>" -IPAddress 192.168.55.2 -PrefixLength 24` (admin PowerShell).
- **A VPN (e.g. Cisco AnyConnect) is connected** → it can block local networks; disconnect it for the USB-C link.

Bluetooth status: the access point (`uav-bt-nap`, bridge `pan0` at 169.254.77.1) is installed and running;
no laptop paired yet.
- Cube USB: use port 1-2.4 (1-2.3 failed to enumerate). ModemManager is disabled (it grabbed the Cube's port).
  Don't send `reboot` to the Cube over MAVLink (USB lockup once); replug instead. The mission service
  notices a replug and restarts the link within ~10 s.
