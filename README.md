# RoboTwin_Touch

用 3D Systems **Touch X** 力反馈设备遥操作 RoboTwin 场景并采集数据，输出 RoboTwin 原生 HDF5，并可转为 **LeRobot v2.1**。

## 环境准备

1. [RoboTwin](https://github.com/RoboTwin-Platform/RoboTwin) 及其 conda 环境（默认环境名 `robotwin`，或用 `ROBOTWIN_PYTHON` 指定 python）。默认 RoboTwin 放在本项目旁边（`../RoboTwin`），否则改 `configs/teleop.yml` 的 `robotwin_root` 或设 `ROBOTWIN_ROOT`。
2. Touch / Touch X 的驱动和 OpenHaptics 3.4 SDK。系统级安装（`/usr/include/HD`、`/usr/lib/libHD.so*`）可直接编译；只解压了 SDK 的话，首次编译时指定目录：
   ```bash
   OH_SDK=/path/to/openhaptics_3.4-0-developer-edition-amd64 bash haptics/build.sh
   ```
   `build.sh` 会在 `haptics/lib/` 建 libHD 的软链接，系统缺 `libncurses.so.5` 时用 `.so.6` 代替，不需要 sudo。
3. 转 LeRobot 需要另一个装有 lerobot==0.3.3 的环境（默认环境名 `lerobot21`，或用 `LEROBOT_PYTHON` 指定）。

## 使用

```bash
bash scripts/run_teleop.sh beat_block_hammer          # 采集（首次运行会自动编译 haptics/libtouch_shim.so）
bash scripts/export_lerobot_v21.sh beat_block_hammer  # 转 LeRobot v2.1（H.264 视频）
python scripts/render_pending.py beat_block_hammer    # 仅在后台渲染被中断时需要
```

## 操作

焦点需在 SAPIEN 窗口上。

| 操作 | 作用 |
| --- | --- |
| 按住笔上任一按钮 | 拖动 / 旋转当前手臂的夹爪；松开即停（离合式相对映射，可松开后重新握位） |
| `s` | 切换左 / 右臂 |
| `g` | 当前夹爪 开 ↔ 关 |
| `n` | 立即保存（任务成功并保持 0.6 s 会自动保存） |
| `x` | 放弃本条，换下一个场景 |
| `c` | 回到第一视角 |
| `q` | 退出（未保存的本条丢弃） |
| 鼠标 | 临时调整观察视角 |

- 画面是**第一视角**：与数据里的 `cam_head` 同位置同朝向，视场角放宽到 60°（`viewer.fovy_deg`）。
- 顶部 **Task 面板**：任务、目标、本场景的一条语言指令、当前手臂 / 夹爪 / 离合 / 反馈力、录制帧数、成功与否、已保存数和后台渲染数。
- **当前手臂**有绿色标记：夹爪上方小球、垂线和桌面上的投影圆片。标记只在实时窗口里，不会出现在数据图像中。
- 坐标映射：笔往右 = 机器人往右，笔往前推 = 往桌子远端，笔往上 = 往上；位置放大 2.5 倍、旋转 1.3 倍（`device.position_scale / rotation_scale`）。

## 实现要点

- **IK 保护**：IK 解必须经正运动学验证到达指令（1 cm / 0.1 rad）、关节单步变化 ≤ 0.4 rad、且不会更深入奇异位形（雅可比最小奇异值 ≥ 0.012），否则退回半步、四分之一步，仍不行就停住。所以伸出工作空间时手臂停在边界，不会突然伸直，你会感到回推力。
- **力反馈**（`force:` 段）：
  - 手指向的目标与仿真末端之间的弹簧（80 N/m），被挡住时有回推；目标最多领先 3 cm，顶住桌面时力饱和约 2 N。
  - 夹爪接触力 × 0.03。
  - 虚拟重量：夹住的物体离开支撑时加向下的力。RoboTwin 物体几乎无质量，所以按碰撞体积 × 700 kg/m³ 估算（锤子约 0.93 N），仿真本身不变；`weight_density: 0` 可关闭。
  - 力在 C 写的 1 kHz 伺服回调里渲染（低通、限斜率、阻尼），松开按钮或 Python 端 200 ms 未更新时归零。
- **后台渲染**：数据相机是光线追踪，每帧约 250 ms，不能实时拍。
  1. 实时环节只记录每个 4 ms 物理步的指令。
  2. 保存后，后台进程用同一 seed 重建场景、逐步回放、在相同时刻拍照写 HDF5。回放逐位一致，qpos 偏差为 0。
  3. 你握住按钮操作时以及松开后 1.5 s 内，后台渲染暂停，以免卡住窗口。
  4. 退出时会等待剩余条目渲染完成。
- **语言指令**：用 RoboTwin 的 `description/task_instruction/<task>.json` 模板，每条生成约 100 条 seen/unseen 描述。物体占位符按任务 `play_once` 里 `self.info["info"]` 的表达式对当前场景求值，手臂取本条用得最多的一只。
- **CuRobo 规划器被替换**为只做夹爪插值的桩，因为遥操作用不到路径规划；这样每个进程省约 3 GB 显存，实时进程和后台进程能同时放进 8 GB 显卡。

## 输出

```
<robotwin_root>/data/<data_name>/<task>/aloha_agilex/
├── data/episode_0000000.hdf5       # RoboTwin 原生格式，15 Hz
├── video/episode_0000000.mp4
├── instruction/episode_0000000.json
├── teleop_raw/episode_0000000.pkl  # 指令日志，可重新渲染
├── scene_info.json
└── seed.txt
```

LeRobot 数据集默认输出到 `lerobot_datasets/<repo_id>`（可用 `HF_LEROBOT_HOME` 修改），需要 `lerobot21` 环境（lerobot==0.3.3）。转换用 RoboTwin 自带的 XPolicyLab 脚本，`scripts/lerobot_convert.py` 只在内存里把视频编码改成 H.264，普通播放器可以直接播放。读取时用 `video_backend='pyav'`。

## 目录

```
configs/teleop.yml   全部可调参数
haptics/             touch_shim.c（1 kHz 伺服回调）、build.sh
touch_teleop/
  teleop_app.py      主程序：离合映射、IK 保护、控制循环、保存
  arm_controller.py  Pinocchio IK / FK
  haptic_feedback.py 力反馈
  viewer.py          第一视角、Task 面板、手臂标记
  episode_io.py      指令记录与回放渲染
  bridge.py          按 RoboTwin collect_data 的方式构建场景、生成指令
  touch_device.py    设备 ctypes 封装
  transforms.py      SE(3) 工具
scripts/             run_teleop.sh、export_lerobot_v21.sh、lerobot_convert.py、render_pending.py、env.sh
```
