# 交付目录与首次运行

本分支包含双视网页、相机配置、标定、录制数据集与接收工具，以及 weitiao2 的 PT 和 RKNN 权重。UART6 / OLED 接入和最新运行方式见 [README.md](README.md)。

当前离线回归源码位于tests目录，覆盖新版CRC、任务约束、序号/会话、阶段切换、目标关联和核验禁止放行。运行 `python -m unittest discover -s tests -v` 可复查，主机验证不代替串口和实车验收。

```text
perception/
├─ rescue_vision/                 完整Python模块及web网页
├─ config/                       双摄配置、标定与原配置示例
│  └─ dual_calibration/           上视/下视映射及检查报告
├─ stm32/
│  ├─ vision_simple.c
│  ├─ vision_simple.h
│  └─ SIMPLE_PROTOCOL.md
├─ tools/
│  ├─ run_dual_orangepi.sh
│  ├─ run_dual_dashboard.cmd
│  └─ run_dual_cameras.cmd
├─ models/
│  ├─ best.pt                    电脑PT模型
│  ├─ best_rknn_model/
│  │  ├─ best-rk3588.rknn         板端RKNN模型
│  │  └─ metadata.yaml           类别表与输入尺寸
│  └─ rknn_compat.py             与现有板端一致的兼容脚本副本
├─ pyproject.toml                安装元数据与依赖声明
├─ README.md                     当前能力与启动选项
├─ TASK_PROTOCOL.md              双向任务协议与实现边界
├─ tests/                        离线回归检查
└─ START_HERE.md
```

## 电脑运行

使用已经装好依赖的Python环境，在`perception/`根目录执行：

```text
python -m rescue_vision.dashboard
```

浏览器访问`http://127.0.0.1:8080`。默认只开网页，真实双摄需配置编号或执行：

```text
python -m rescue_vision.dashboard --cameras --upper-source 1 --lower-source 2
```

电脑模型已改为`config/dual_camera.json`中的`../models/best.pt`，不依赖原电脑的仿真目录。Windows脚本使用`VISION_PYTHON`指定的解释器，未设置时使用当前环境的`python`。

## 双视与主控串口同屏

在桌面版 Chrome 或 Edge 打开 `http://127.0.0.1:8080/`。双视工作台左边显示相机，右边主控串口通过网页从电脑访问 UART5。点击「连接遥测串口」，选择主控 USB 转串口对应的 COM 口，参数为 115200 / 8N1。若另一程序已打开该 COM 口，先在另一程序断开。

「读取主控状态」通过原有 UART5 写入队列发送只读 `GET`。「收发记录」显示最近的报文摘要，「导出记录」使用原程序的记录格式。「详细联调」在同一个串口会话中展开地图、任务、采样与原有发送操作。USART6 的视觉上报和记录选项仍在视觉区域。

连接状态分别计算。视觉以新鲜画面为准，串口以电脑是否打开 UART5 为准，已打开但未收到遥测时有单独提示。即使电脑未接相机，仍可用默认启动方式查看和操作 UART5。

当香橙派通过普通局域网 HTTP 提供视觉页面时，使用现有 SSH 登录账号把视觉服务转发到电脑的本地端口：

```text
ssh -N -L 8080:127.0.0.1:8080 <视觉设备登录账号>@<视觉设备地址>
```

在电脑浏览器打开 `http://127.0.0.1:8080/`，再选择电脑的 UART5 COM 口。运行时保留仓库根目录的 `tools/vision_xy.html`，它也是可单独打开的原串口调试入口。

## 香橙派与现有环境

```bash
sh tools/run_dual_orangepi.sh
```

脚本优先使用`VISION_PYTHON`指定的解释器，默认沿用`/home/orangepi/venvs/yolo-rknn-board/bin/python`，不存在时尝试`python3`。板端模型使用本包的 `models/best_rknn_model/`。脚本默认从 `/dev/ttyS6` 发送 RV4，可通过 `VISION_CONTROLLER_PORT` 或命令行参数覆盖串口。

`config/dual_orangepi.json`的`existing_project`仍为`/home/orangepi/yolo_deploy`，用于加载板端已有`rknn_compat.py`和匹配的`runtime-2.3.2/librknnrt.so`。本包`models/rknn_compat.py`为同版备份；当前配置不直接从备份位置加载，因为那里没有复制底层运行库。更换原部署目录时须同步核对辅助脚本、运行库位置和配置，不能只移动一个脚本。

本包不包含NumPy、OpenCV、pyserial、PyYAML、Ultralytics、Torch、RKNNLite安装包或虚拟环境，也不包含`librknnrt.so`。它们沿用目标设备现有环境。`pyproject.toml`只是项目声明，不是上述环境文件；依赖已就绪时可直接从源码运行，也可选择`python -m pip install -e . --no-deps`登记项目。

相机 USB 路径、分辨率、ROI 和安装姿态按设备配置核对。实车配置使用下视夹爪 ROI `[158,42,486,452]`，上视启用安全区布局纠正。无地面位置时 `angle` 为 `NA`，累计帧龄达到 150 ms 时清除位置与角度有效位。

## 使用范围

当前入口为双摄`dashboard`；`config/vision.json`等其他配置保留为原流程示例，若运行旧单摄/标定命令，还需准备其各自输入数据。保留三个双摄启动脚本与当前回归测试，不附实验录像、照片、缓存、历史压缩包或旧二进制C接收器。

双向任务通信见 [TASK_PROTOCOL.md](TASK_PROTOCOL.md)，启动选项见 [README.md](README.md)。启用 `rescue_json_v2` 前主控需要适配。视觉可报告入区结果，并在松爪、退出后的 `delivery_check` 阶段核验留存；库口姿态仍待验证。
