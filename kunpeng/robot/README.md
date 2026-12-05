# kunpeng/robot/ · 手眼标定与末端定位

> 2026-11-30 重写，同日随「彩色+深度单一流」改造再修。
> **只描述当前真实存在、当前能跑的东西。**
> 方案正文与踩坑记录见 `kunpeng/docs/机械臂-手眼标定-现行方案.md`（唯一权威）。
> 想看 2026-11-30 之前的排障史：`git log -p -- kunpeng/robot/README.md`。

## 现状

- 手眼标定已完成，`handeye_X.json` 为实测有效数据（`valid:true`）：
  X 平移 = (−11.77, 0.49, 4.27) cm，15 站，留一平均 1.49mm / 最大 2.85mm。
- 取流已统一成 **一条 Orbbec SDK pipeline**（彩色 + 已 D2C 对齐的深度，640×360@30），
  不再同时开 UVC 1920。网页用 `--orbbec` 启动。
- 网页「点选」**已经走手眼链 + 真实深度**：点哪个像素，就读那个像素的实测距离定 3D 点，
  不再依赖「抓取平面 z=2cm」这种假设。老的线性映射只作为「没开 --eye-in-hand」时的兜底。
- 640 档端到端实测：点靶标中心像素 → (0.56, 27.18, −0.03) cm，
  已知靶标中心 (0.50, 27.10)，**偏差 1.4~1.6mm**。

## 文件分工

- `handeye_collect.py` — 采集 + 求解 + 写 `handeye_X.json` / `camera_intrinsics.json`。
  含 `--selftest`（合成数据自检）、`--from-json`（不碰臂重算）、`--write`（过判据才落盘）。
- `handeye_geometry.py` — 消费端几何：`load_calib`、`Kinematics.fk_positions`、
  `EyeInHandLocalizer.localize`、`localize_with_depth`、`depth_at`、`object_above_table`。
  手眼标定与网页定位**共用这一份 FK**，别另写。
- `arm_ik.py` — 逆解（点选后求 6 路位置），与 `handeye_geometry.Kinematics` 用同一份 `arm_params.json`。
- `arm_params.json` — 连杆长度、零位、方向、落位偏置。**唯一尺寸来源**。
- 标定站表：内置在 `handeye_collect.py` 的 `DEFAULT_STATIONS`，不再单独维护 JSON（旧 `stations_he.json` 已删）。
- `pick_pipeline.py` / `action_primitives.py` — 抓取流水线与动作原语（先 `--dry-run`）。
- `voice_gateway.py` / `speech_agent.py` / `tts_push.py` / `audio_sink.py` — 语音入口链路。
- `check_esp32_link.py` — 串口/固件连通性自检。
- `make_charuco_pdf.py` + `charuco_9x6_20mm.pdf` — **现行标定板**：ChArUco 9×6 格，设计格长 20mm、marker 15mm，打印后用板上 100mm 校尺折算真实格长（2026-12-01 实测 99.5mm → 缩放 0.995 → **格长 19.900mm**，已写死在 `handeye_collect.py`）。旧的普通棋盘生成器与打印件已删除。

## 常用命令（板上 `/root/kunpeng_vision/`）

```bash
# 合成数据自检：公式写没写反，先过这关
python3 handeye_collect.py --selftest

# 采集前先验：当前姿态能不能把 ChArUco 板检全（只读位置 + 取一帧，不动臂）
python3 handeye_collect.py --verify-only

# 实采并写 handeye_X.json（独占串口与相机，先停网页；站表用脚本内 DEFAULT_STATIONS）
pkill -f '[w]eb_control'
python3 handeye_collect.py --write

# 不碰臂，用已存样本重算
python3 handeye_collect.py --from-json <样本.json> --write

# 链路诊断（不需要相机和串口）
python3 handeye_geometry.py
python3 handeye_geometry.py selftest

# 网页：一体化取流（彩色+深度同帧）+ 手眼
pkill -f '[w]eb_control'
cd /root/kunpeng_vision
PYTHONPATH=/opt/pyorbbecsdk/install/lib:/root/kunpeng_vision \
  setsid nohup python3 web_control.py \
  /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 --orbbec --eye-in-hand \
  >/tmp/web.log 2>&1 </dev/null &

# 导出深度原始件（标定/排查用）
export PYTHONPATH=/opt/pyorbbecsdk/install/lib:/root/kunpeng_vision
python3 -m orbbec.cli snap --out ./gemini_snap
```

`--orbbec` 与 `--camera` 二选一：同时开会抢 USB2.0 带宽，而且两路不是同一时刻曝光，
「点选的像素」和「深度那一帧」对不上，深度就白有了。

## 四条别再踩的线

1. **J3 不许贴死限位（≤820）**：目标 826 会压到硬限位（实际落 827），连杆变形让刚性 FK 失效，
   那几站单独就能把留一误差从 2.9mm 拉到 5.2mm。网页现在遇到 J3>820 直接拒绝下发，
   并给出「换成多少度 tilt 能到」。
2. **取帧先冲缓冲**：臂一次走位 4~7 秒，不冲帧会拿到上一站的旧画面。
   🔴 别指望 SDK 的 `read(drop_stale=…)`：它内部 `wait_for_frames(1)` 只等 1ms，
   30fps 下等不到帧就 break，等于没丢。`handeye_collect.Cam.flush()` 是自己连读若干帧。
   本机没有 `/dev/video*`，取图只有 pyorbbecsdk 一条路，`cv2.VideoCapture(CAP_V4L2)` 打不开。
3. **只认一套 FK**：`Kinematics.fk_positions`（原点=爪尖、x=工具轴、含 wrist_ecc）。
   用 `arm_ik.forward_pose`（原点=腕心、无 ecc）解出来的 X 与消费端不兼容。
4. **像素必须先换算到内参那一档**：K 是按 1920 存的，推流缩到 960 / 深度 640 时必须按
   `img_w/1920` 缩放 K，否则越靠画面边缘偏得越多（曾差 2 倍）。

## 深度与可达范围（实测，2026-11-30）

- 档位：640×360@30，`fx=fy=358.48 / cx=319.67 / cy=179.01`，**正好是 1920 内参的 1/3**，
  同视场，手眼矩阵直接共用；内参由设备上报（`source=device`，非 FOV 推算）。
- 深度质量：局部平面拟合残差 0.5~0.9mm；整幅图有效像素约 54%（下半幅被夹爪挡住）。
- 深度解 vs 平面解在画面中心区互差 1~2mm，画面边缘 6~8mm（边缘入射角大，属正常）。
- 桌面 z≈0 已被两套方法互证（点云转基座系 z 中值 −0.4mm）。
- **可达边界**（z=0，x≈0.5cm，J3≤820 才算可达）：
  tilt=0° 时 y≤22cm；tilt=10° 时 y≤24cm；tilt=20° 时 y≤24cm（J3=805）；
  tilt=30° 时 y=27cm（J3=809，已到末段）；tilt=40° 时 y=27cm 就不行了（J3=898）。
  结论：**棋盘所在的 y≈27cm 正好压在臂展末端**，抓 25mm 方块建议放到 y≈22~24cm。

## 一个会自己长出来的目录

`Log/OrbbecSDK.log.txt` 是 SDK 自己写的运行日志（约 1MB/小时，关不掉），删了会重建。
它不是项目文件，也不参与任何逻辑；嫌占地方就 `rm -rf Log`，下次跑还会再出现。
