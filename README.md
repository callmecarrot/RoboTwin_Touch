# RoboTwin_Touch

用 3D Systems **Touch / Touch X** 力反馈笔遥操作 [RoboTwin](https://github.com/RoboTwin-Platform/RoboTwin) 的双臂机器人，采集示教数据。数据格式与 RoboTwin 官方脚本数据一致（HDF5），也可以一键转成 **LeRobot v2.1**。

- 按住笔上的按钮，夹爪就跟着笔动；松开就停。
- 有力反馈：碰到桌面或物体会被顶住，夹起东西能感到重量。
- RoboTwin 的所有任务都能直接用，不需要改 RoboTwin 的代码。

---

## 上手指南

### 第 0 步：准备

- 一台装有 NVIDIA 显卡的 Linux 电脑（8 GB 显存够用）
- 一支 Touch 或 Touch X 力反馈笔
- conda（Miniconda 或 Anaconda）

### 第 1 步：安装 RoboTwin

按 [RoboTwin 官方文档](https://github.com/RoboTwin-Platform/RoboTwin) 安装，包括它的 conda 环境（命名为 `robotwin`）和资源文件。

先用 RoboTwin 自带的采集脚本跑通一个任务，确认仿真和渲染都正常，再继续。

### 第 2 步：下载本项目

把本项目放在 RoboTwin **旁边**（同一个父目录下）：

```
你的目录/
├── RoboTwin/
└── RoboTwin_Touch/
```

```bash
git clone <本项目地址> RoboTwin_Touch
```

> RoboTwin 放在别处也可以，把 `configs/teleop.yml` 第一行 `robotwin_root` 改成它的路径即可。

### 第 3 步：安装力反馈笔的驱动和 SDK

1. 从 3D Systems 官网下载并安装 **Touch 设备驱动**，以及 **OpenHaptics 3.4 SDK**（Linux 版）。
2. 插上设备，用驱动里自带的 `Touch_Setup` / `Touch_Diagnostic` 确认设备能被识别、移动笔时坐标有变化。

### 第 4 步：编译设备接口

在本项目目录下运行：

```bash
bash haptics/build.sh
```

如果 SDK 只是解压在某个文件夹里，而不是安装到系统，就把路径告诉它：

```bash
OH_SDK=/path/to/openhaptics_3.4-0-developer-edition-amd64 bash haptics/build.sh
```

看到 `built .../libtouch_shim.so` 就成功了。

### 第 5 步：启动采集

```bash
bash scripts/run_teleop.sh beat_block_hammer
```

`beat_block_hammer` 是任务名，换成 RoboTwin 里任意一个任务即可（任务列表见 `RoboTwin/envs/`）。

稍等片刻会弹出一个窗口，显示机器人头部相机的视角，左上角是任务面板（Task）。

### 第 6 步：采第一条数据

**先点一下窗口，让它获得焦点**，键盘才有效。

1. 看任务面板上的 **Goal** 和 **Instruction**，了解要做什么。
2. **按住笔上的按钮**，移动、转动笔，当前手臂的夹爪会跟着动。录制从第一次按下按钮时开始。
   - 笔往右 = 机器人往右，笔往前推 = 往桌子远处，笔往上 = 往上。
   - 手够不着了就松开按钮，把手挪回舒服的位置，再按住继续。
3. 按 `g` 开合夹爪，按 `s` 切换左右手臂。绿色小球标出的是当前在控制的那只手臂。
4. 完成任务后保持一下，程序检测到成功会**自动保存**并加载下一个场景。也可以随时按 `n` 手动保存。
5. 做砸了就按 `x` 放弃，换一个新场景。
6. 采够了按 `q` 退出。退出时会等后台把剩余的数据处理完。

| 按键 | 作用 |
| --- | --- |
| 按住笔上的按钮 | 控制当前夹爪；松开即停 |
| `g` | 夹爪 开 / 关 |
| `s` | 切换左 / 右臂 |
| `n` | 保存本条 |
| `x` | 放弃本条，换场景 |
| `c` | 视角复位 |
| `q` | 退出 |
| 鼠标拖动 | 临时调整视角 |

> 保存后数据在后台生成，面板上的 `rendering: N` 是还在处理的条数。你操作时后台会自动暂停，不会让画面卡顿。

### 第 7 步：找到数据

数据保存在 RoboTwin 的数据目录里：

```
RoboTwin/data/touch_teleop/<任务名>/aloha_agilex/
├── data/        每条一个 .hdf5（相机图像、关节状态、动作，15 Hz）
├── video/       每条的头部相机视频，方便快速检查
└── instruction/ 每条的语言指令
```

### 第 8 步（可选）：转成 LeRobot v2.1

只需要准备一次 LeRobot 环境：

```bash
conda create -n lerobot21 python=3.10 -y
conda run -n lerobot21 pip install lerobot==0.3.3
```

然后转换：

```bash
bash scripts/export_lerobot_v21.sh beat_block_hammer
```

结果在本项目的 `lerobot_datasets/touch_teleop_beat_block_hammer/`。用 LeRobot 读取时请指定 `video_backend='pyav'`。

---

## 常见问题

**不按按钮，机器人也不动？** 正常，只有按住按钮时才控制。确认窗口有焦点、设备在第 3 步里能正常识别。

**手臂停在某处不肯再往前？** 到了手臂的可达范围边界，程序会让它停住而不是硬拉，此时笔上会感到回推力。往回收一点就好。

**中途关掉了程序，有数据没处理完？** 运行下面的命令补上：

```bash
conda run -n robotwin python scripts/render_pending.py beat_block_hammer
```

**觉得太灵敏 / 太迟钝，或者力太大？** 改 `configs/teleop.yml`：`position_scale`、`rotation_scale` 调灵敏度，`force` 一段调力的大小。每项都有注释。

**conda 环境名不一样？** 用环境变量指定 Python，例如 `ROBOTWIN_PYTHON=/path/to/python bash scripts/run_teleop.sh ...`（导出脚本对应 `LEROBOT_PYTHON`）。

---

## 工作原理（简述）

实时操作时只记录每一步的控制指令，不做耗时的相机渲染，所以操作流畅。每保存一条，后台进程就用同一个随机种子重建场景、原样回放这些指令，同时渲染相机，生成数据文件。

## 目录

```
configs/teleop.yml  所有可调参数
haptics/            设备接口（C）及编译脚本
touch_teleop/       主程序
scripts/            启动、导出、补渲染脚本
```
