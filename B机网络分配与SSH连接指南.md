# B 机网络分配与 SSH 连接指南

> 更新：2026-12-09。依据当前实机 B 机的网络、身份、服务与 Wi-Fi SSH 实测记录更新。
> Wi-Fi 地址为 DHCP 分配结果，不是永久固定地址；下次使用若地址变化请先按 MAC 确认当前地址。

## 1. 设备身份

| 项目 | 已核对信息 |
| --- | --- |
| 机载电脑 | Jetson，主机名 `nvidia-desktop` |
| 登录用户 | `nvidia` |
| Jetson 序列号 | `1612425620180` |
| Wi-Fi 网卡 `wlP1p1s0` MAC | `dc:4a:9e:38:0a:e9` |
| 自带网口 `eno1` MAC | `3c:6d:66:d9:47:90` |
| USB 网卡 `enx00e04c6807a3` MAC | `00:e0:4c:68:07:a3` |
| 电脑 SSH 私钥 | `C:\Users\caoli\.ssh\id_ed25519`（对应公钥已写入 B 机 `~/.ssh/authorized_keys`） |

## 2. 当前网络分配

| 设备/接口 | 地址 | 获取方式/用途 |
| --- | --- | --- |
| 电脑 Wi-Fi | `192.168.1.2/22` | DHCP；SSID `Aero-LAB_5G` |
| B 机 Wi-Fi：`wlP1p1s0` | `192.168.1.5/22` | DHCP；SSID `Aero-LAB_5G`，日常 SSH（原 `.3`/`.4`，2026-12-09 实测为 `192.168.1.5`） |
| 电脑有线网卡 | `192.168.1.123/24` | 既有静态设置 |
| B 机自带网口：`eno1`（`fc-link`） | `10.41.10.100/24`、`10.41.10.254/24` | 固定；平时连接飞控（当前未接网线 `DOWN`） |
| B 机 USB 网卡：`enx00e04c6807a3`（`lq-mesh`） | `192.168.1.103/24` | 固定；连接 Mesh 数传电台（当前亦可经 WLAN 绑定源地址 SSH 连通） |
| B 机 `docker0` | `172.17.0.1/16` | 当前 `DOWN`；不作为日常连接入口 |

`/22` 对应子网掩码 `255.255.252.0`；`/24` 对应 `255.255.255.0`。

## 3. 日常通过 Wi-Fi 连接（推荐）

1. B 机上电，等待 Jetson 启动完成并自动连入 `Aero-LAB_5G`。
2. 电脑连接 `Aero-LAB_5G`（当前电脑 WLAN IP 为 `192.168.1.2/22`）。
3. 确认 B 机当前 Wi-Fi IP 为 `192.168.1.5` 后，在电脑 PowerShell 中执行（必要时加 `-b <电脑WLAN_IP>` 显式绑定源地址，避免本机代理或有线口路由抢占）：

```powershell
ssh -i C:\Users\caoli\.ssh\id_ed25519 nvidia@192.168.1.5
```

实测通过固定地址 `192.168.1.103` 也可直接连接：

```powershell
ssh -b 192.168.1.2 -i C:\Users\caoli\.ssh\id_ed25519 nvidia@192.168.1.103
```

> **提示**：若本地 `C:\Users\caoli\.ssh\known_hosts` 中存在旧设备的 `192.168.1.103` 主机指纹导致报 `REMOTE HOST IDENTIFICATION HAS CHANGED`，核对序列号无误后可用 `ssh-keygen -R 192.168.1.103` 清理旧条目再连接。

### 为什么现在可以用 Wi-Fi

与 A 机相同，B 机的 Wi-Fi（`/22`）与 USB Mesh（`192.168.1.103/24`）网段重叠，直接回复电脑 Wi-Fi IP 时流量默认会走更精确的 `/24` Mesh 网口。现已在 B 机部署：

- 服务：`/etc/systemd/system/payload-catch-wifi-peer.service`（`active`）。
- 程序：`/opt/payload_catch/wifi_ssh/wifi_peer_route.py`。
- 识别对象：本电脑 Wi-Fi MAC **`98:5f:41:64:80:ed`**。
- 工作方式：轮询 `wlP1p1s0` 邻接表，识别该 MAC 的当前 IPv4 地址，并维护一条经 `wlP1p1s0` 回程的 `/32` 路由；B 机自动动态绑定当前 `wlP1p1s0` 地址（当前为 `192.168.1.5`）。

> **注意**：`192.168.1.5` 为 DHCP 地址，B 机重启后可能会变化；若更换电脑、更换网卡或启用随机 MAC，需同步更新服务中的目标 MAC。

## 4. 地址变化时如何找 B

优先在 B 机终端查看 `wlP1p1s0` 的 IPv4 地址：

```bash
ip -br -4 address
```

也可以在电脑 PowerShell 按 B 机 Wi-Fi MAC 查看邻居表：

```powershell
Get-NetNeighbor -AddressFamily IPv4 | Where-Object LinkLayerAddress -eq 'DC-4A-9E-38-0A-E9'
```

## 5. 经 Jetson 自带网口 `eno1` 救援

Jetson 自带网口 `eno1` 平时接飞控（`fc-link` 配置为 `10.41.10.100/24`、`10.41.10.254/24`）。只有地面未解锁、无任务运行时，才可临时改接电脑；拔原飞控网线会暂时中断 Jetson 与飞控之间的网络通信。

### 方式 A：通过 `10.41.10.100/24` 直连

1. 在**管理员 PowerShell** 中为电脑有线口临时增加 `10.41.10.50/24`（不设网关和 DNS，保留 Wi-Fi 上网）：

```powershell
New-NetIPAddress -InterfaceAlias "以太网" -IPAddress 10.41.10.50 -PrefixLength 24
```

2. 通过有线口 SSH 连接 B 机：

```powershell
ssh -b 10.41.10.50 -i C:\Users\caoli\.ssh\id_ed25519 nvidia@10.41.10.100
```

3. 完成后删除电脑临时 `10.41.10.50` 地址，并将原飞控网线接回 B 机 `eno1`：

```powershell
Remove-NetIPAddress -InterfaceAlias "以太网" -IPAddress 10.41.10.50 -Confirm:$false
```

### 方式 B：通过 IPv6 链路本地地址直连（免配置 IPv4）

若电脑有线口已启用 IPv6（`ms_tcpip6`），可通过 `eno1` MAC（`3c:6d:66:d9:47:90`）对应的链路本地地址连接（将 `%5` 替换为本机 `以太网` 的 `ifIndex`）：

```powershell
ssh -i C:\Users\caoli\.ssh\id_ed25519 "nvidia@fe80::3e6d:66ff:fed9:4790%5"
```

## 6. 辅助服务检查与工程状态

在 B 机查看辅助服务与路由状态：

```bash
systemctl status payload-catch-wifi-peer.service payload-catch-mocap-b.service payload-catch-mav-relay.service --no-pager
ip route get 192.168.1.2
```

当前 B 机实测状态（2026-12-09）：
- 统一 `ROS_DOMAIN_ID=0`（`rmw_fastrtps_cpp`），最新代码已部署编译至 `~/payload_catch_paper_ws`（与 `~/payload_catch_deploy` 并存）。
- `payload-catch-dds-isolate.service`：`active`（屏蔽 `wlP1p1s0`/`enx+` UDP `7400:7600`，零跨机 DDS 泄露）。
- `payload-catch-wifi-peer.service`：`active`。
- `payload-catch-mocap-b.service`：`active`（动态读取 `wlP1p1s0` IP 运行 `run_b_mocap_flight.sh` + `mocap_b.solo_flight.yaml`，动捕刚体 `planeB`，话题 `/payload/mocap/b/raw_sample`）。
- `payload-catch-mav-relay.service`：`active`（`/dev/ttyUSB0` 转发至 `udpout:127.0.0.1:14550`）。
- `microxrce-agent.service`：`active`（`MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600`，发布 `/px4_1/fmu/out/*`）。

## 7. 历史硬件记录备查（2026-11-20）

此前记录的另一块 Jetson（如需换回时对照）：
- Jetson 序列号：`1612425620178`
- `wlP1p1s0` MAC：`dc:4a:9e:34:75:a0`（当时 DHCP IP `192.168.1.4/22`）
- `eno1` MAC：`3c:6d:66:d9:48:b1`（`fc-link` `192.168.77.100/24`，IPv6 `fe80::3e6d:66ff:fed9:48b1`）
- USB 网卡 `enx00e04c68014a` MAC：`00:e0:4c:68:01:4a`（`lq-mesh` `192.168.1.102/24`）
