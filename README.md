# agentic_vla_franka

Franka Panda 遥操作与数据采集脚本（panda_py + SpaceMouse + RealSense）。

| 文件 | 作用 |
|---|---|
| `spacemouse.py` | SpaceMouse 笛卡尔速度遥操作，「1」复位、「3」抓取、「4」张开 |
| `spacemouse_test.py` | 遥操作测试与延迟分析（`--dry-run` / 机器人模式 / `--analyze`） |
| `spacemouse_latency.py` | 测量 SpaceMouse 帧间隔 |
| `record_trajectory.py` | 记录 / 回放轨迹 |
| `realsense_camera.py` | RealSense 相机读取 |
| `python_tools_utils.py` | 位姿与旋转工具函数 |
| `docs/spacemouse_touches_zh_fr.md` | 按键说明（中法双语） |

```bash
python3 spacemouse.py 172.16.0.2
python3 spacemouse_test.py --dry-run
python3 spacemouse_test.py 172.16.0.2 --damping 50 50 50 20 10 10 5
```

依赖：`panda_py`、`roboticstoolbox-python`、`pyspacemouse`、`numpy`、`scipy`、`pandas`、`pyrealsense2`、`opencv-python`。
SpaceMouse 用 USB 直连时（`256f:c638`），需要给 pyspacemouse 打补丁，见 [changelog/2026-12-11_spacemouse_teleop.md](changelog/2026-12-11_spacemouse_teleop.md)。

更新记录见 [changelog/](changelog/)，每次工作一个文件，命名为 `YYYY-MM-DD_主题.md`。
