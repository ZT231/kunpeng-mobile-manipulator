# 鲲鹏板连接与 IP 排查（可长期照用）

> 实测时间：2026-11-28 14:5x（手机热点 **REDMI K90 Ultra-Z**，2.4GHz）
> 固件已烧录成功（Code=31820，0 Error / 0 Warning，Verify OK）。

---

## 一、结论：现在用这个地址

```
ssh root@10.182.218.100
```

口令：`openEuler`

实测确认（不是猜的）：

- 本机（PC）地址 `10.182.218.51/24`，默认网关 `10.182.218.195`
- 板子 `wlan0` 地址 `10.182.218.100/24`，已连上 `REDMI K90 Ultra-Z` 这个热点
- 板子 `sshd` 状态 `active`，监听 `0.0.0.0:22`
- 板子能 ping 通 PC（3 发 3 收，0% 丢包）→ **没有 AP 隔离**
- 板上 `PermitRootLogin yes`，密码登录可用
- 主机名 `openEuler`，系统 `openEuler 22.03 LTS-SP4`，内核 `5.10.0+`，架构 `aarch64`

---

## 二、为什么你会连不上：两个地址不是一回事

板子有两套网络模式，**地址完全不同**，混用就会连不上。

**模式 A：板子当客户端连手机热点（现在就是这种）**

- 地址由手机热点的 DHCP 分配，**每次开热点都可能变**
- 本次是 `10.182.218.100`
- 这种模式下 `192.168.4.100` **不存在**，连它必然失败

**模式 B：板子自己开热点（SoftAP）**

- 板子发一个 WiFi，电脑连它
- 这时板子地址**固定** `192.168.4.100`
- 只有这种模式才用 `192.168.4.100`

**判据**：电脑连的是手机热点还是板子的热点。连手机热点 → 用 `10.x.x.x`；连板子热点 → 用 `192.168.4.100`。

---

## 三、地址变了怎么查（按可靠性排序）

### 方法 1：一键脚本（最省事，已实测可用）

脚本位置：

```
D:\简历\STM32项目\4.ESP32-S3项目\RoboticArm_Kunpeng\工具\find_kunpeng.ps1
```

执行：

```powershell
powershell -ExecutionPolicy Bypass -File "D:\简历\STM32项目\4.ESP32-S3项目\RoboticArm_Kunpeng\工具\find_kunpeng.ps1"
```

它会自动：取本机热点网段 → 并发 ping 全段两轮 → 对存活设备测 22 端口 → 抓 SSH banner 认板子 → 直接打印出 `ssh root@x.x.x.x`。

本次实测输出：

```
本机地址 : 10.182.218.51
默认网关 : 10.182.218.195
扫描网段 : 10.182.218.0/24
第 1 轮 ping 完成，存活 3 台
开放 22 端口的设备：
  10.182.218.100   SSH-2.0-OpenSSH_8.8  <== 很可能是鲲鹏板
下一步：  ssh root@10.182.218.100
登录口令：openEuler
```

### 方法 2：手机上直接看（最快，不依赖电脑）

红米 K90 热点管理里看「已连接设备」列表，找设备名 `openEuler`，它旁边就是当前 IP。

### 方法 3：手动两条命令

先看自己所在网段：

```powershell
Get-NetIPConfiguration | Where-Object { $_.NetAdapter.Status -eq 'Up' } |
  Select-Object InterfaceAlias, @{n='IPv4';e={$_.IPv4Address.IPAddress}}, @{n='GW';e={$_.IPv4DefaultGateway.NextHop}}
```

输出里 `GW` 非空的那一行就是热点网卡，把 `IPv4` 的前三段拿来拼 `.100` 先试（板子历史上常落在 `.100`）：

```powershell
ssh root@10.182.218.100
```

不通再扫全段（把网段换成你自己的）：

```powershell
1..254 | ForEach-Object {
  $ip = "10.182.218.$_"
  if (Test-Connection -TargetName $ip -Count 1 -TimeoutSeconds 1 -Quiet) { $ip }
}
```

### 方法 4：让 AI 帮你查

直接说「帮我查一下鲲鹏板现在的 IP」，会用 SSH 库自动扫网段、抓 banner、登录确认。

---

## 四、连不上时的报错对照

**`ssh: connect to host 192.168.4.100 port 22: Connection timed out`**

→ 用错地址了，那是 SoftAP 模式的固定地址。按第三节查当前地址。

**`Permission denied (publickey,gssapi-keyex,gssapi-with-mic,password)`**

→ 网络和 SSH 协议都通，只是没通过密码这一关。检查：用户名必须是 `root`，口令 `openEuler`（大小写敏感，全小写，注意 `O` 大写、`E` 大写）。

**`WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED!`**

→ 板子系统重装/换板导致主机密钥变了。执行：

```powershell
ssh-keygen -R 10.182.218.100
```

然后再连。本次实测 `known_hosts` 里只有一条正确的 `ssh-ed25519` 记录，没有冲突。

**`Unable to negotiate ... no matching host key type found`**

→ 客户端算法与板子 sshd 不匹配（本机 OpenSSH 9.5 与板子 OpenSSH 8.8 实测正常，一般不出现）。临时加参数：

```powershell
ssh -o HostKeyAlgorithms=+ssh-rsa -o PubkeyAcceptedAlgorithms=+ssh-rsa root@10.182.218.100
```

**`Connection refused`**

→ 地址对、但 22 端口没开。板上执行 `systemctl status sshd` 检查。

**能 ping 通但 SSH 不通**

→ 可能 sshd 挂了，或防火墙 `firewalld` 挡了。板上执行 `systemctl status sshd`、`firewall-cmd --list-all`。

---

## 五、登录后传文件（scp，按你习惯：先 cd 工程根、用相对路径）

```powershell
cd D:\简历\STM32项目\4.ESP32-S3项目\RoboticArm_Kunpeng
scp kunpeng\web\web_control.py root@10.182.218.100:/root/kunpeng_vision/web_control.py
scp kunpeng\gamepad\gp_teleop.py root@10.182.218.100:/root/kunpeng_vision/gp_teleop.py
scp kunpeng\robot\voice_gateway.py root@10.182.218.100:/root/kunpeng_vision/robot/voice_gateway.py
scp kunpeng\robot\action_primitives.py root@10.182.218.100:/root/kunpeng_vision/robot/action_primitives.py
```

> 注意：板上现有 `web_control.py` 是 **11-27 16:35 的旧版（114032 字节）**，
> 本地已是 **11-28 14:28 的新版（142451 字节）**，必须上传后才生效。

重启网页服务：

```powershell
ssh root@10.182.218.100 "pkill -f web_control.py"
ssh root@10.182.218.100 "cd /root/kunpeng_vision && nohup python3 web_control.py > /tmp/web.log 2>&1 &"
```

---

## 六、几个容易踩的坑

- **手机热点不要开「AP 隔离」/「客户端隔离」**：开了之后电脑和板子都在热点上却互相 ping 不通。本次实测双向 0% 丢包，说明当前是关的。
- **热点频段**：板子 WiFi 只稳定支持 2.4GHz。手机热点若只发 5GHz，板子根本连不上（症状是热点设备列表里永远看不到 `openEuler`）。本次热点是 2.4GHz、信道 6。
- **热点密码/名称变了**：板子会一直连旧 SSID 失败。需要在板上用 `nmcli` 改配置（本地登录 HDMI 或串口）。
- **热点开了「设备白名单 / MAC 过滤」**：板子会被拒绝，同样表现为设备列表里看不到它。
- **地址每次变**：想固定下来，可以在手机上给板子的 MAC 绑定固定 IP（DHCP 静态分配），或在板上把 `wlan0` 设成静态 IP（`nmcli` 改 `ipv4.method manual`）。不建议随便设静态，容易和热点 DHCP 池撞。
- **板子串口/USB 直连也能进去**：手机热点纯属方便，网络真出问题就走 HDMI 显示器 + USB 键盘，或 USB-TTL 接板子的调试串口。

---

## 七、常用自检三连（登录后粘）

```bash
hostname                      # 应回 openEuler
ip -4 addr show wlan0         # 确认当前 IP
systemctl is-active sshd      # 应回 active
```

Docker 相关端口（`172.18.x`、`172.17.x`）与 virbr0（`192.168.124.1`）是板子上的虚拟网桥，**不要拿去当板子地址**。
