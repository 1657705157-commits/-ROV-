# 6 推矢量 ROV：ArduSub 自定义混控

<p align="center">
  <img src="ROV_Photo.jpg" alt="6 推矢量 ROV：4 个 45° 角推 + 2 个侧推" width="720">
</p>

本仓库只包含对 **ArduPilot ArduSub 4.8** 的混控改动，不包含完整 ArduPilot
源码（完整源码约 521 MB，且子模块很大）。目标机架为 6 推矢量 ROV：

- 4 个角推在 y-z 平面内 45° 斜置；
- 2 个侧推沿 x 轴布置；
- 原生 ArduSub 没有这种布局，本仓库新增 `FRAME_CONFIG=8` 几何混控。

## 仓库内容

```text
ArduSub/Parameters.cpp                          # 仅增加 FRAME_CONFIG 的 @Values
libraries/AP_Motors/AP_Motors6DOF.h              # 新增机架枚举与混控成员
libraries/AP_Motors/AP_Motors6DOF.cpp           # 新增机架分支与几何混控调用
libraries/AP_Motors/AP_Motors6DOF_Vectored6.h   # 新增：几何/矩阵/混控接口
libraries/AP_Motors/AP_Motors6DOF_Vectored6.cpp # 新增：wrench 求逆与饱和分配
Tools/sub_vectored6/vectored6_selftest.cpp      # 主机混控自测
Tools/sub_vectored6/README.md                   # 自测说明
firmware_changes.patch                          # 全部改动的 unified diff
docs/6推矢量ROV固件说明.md                        # 完整中文说明
```

## 使用方法

### 方式 1：打补丁（推荐）

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout ArduSub-4.8   # 或与本仓库对应的提交
git apply /path/to/firmware_changes.patch

./waf configure --board <你的板>
./waf sub
```

### 方式 2：覆盖文件

把本仓库的 `ArduSub/`、`libraries/AP_Motors/`、`Tools/sub_vectored6/` 按相同
路径覆盖到你的 ArduPilot 源码树，然后编译。

### 主机自测（可选）

```bash
g++ -std=c++11 -O2 -Wall -Wextra -I libraries \
    Tools/sub_vectored6/vectored6_selftest.cpp \
    libraries/AP_Motors/AP_Motors6DOF_Vectored6.cpp \
    -o vectored6_selftest
./vectored6_selftest
```

预期输出末尾：

```
worst wrench reconstruction error: 4.52e-007
all checks passed
```

## 使用参数

烧写后必须手动设置：

```
FRAME_CONFIG = 8      # Vectored_6_Custom
```

然后重启飞控。默认值仍是原生的 `1:Vectored`。

电机 1–6 对应关系、正推力方向、`MOT_n_DIRECTION`、螺旋桨拆下后的动作检查表、
浅水 AltHold 验证步骤，见 [完整说明](docs/6推矢量ROV固件说明.md)。

## 注意

- 本仓库**不是** ArduPilot 官方固件，是基于 ArduPilot 的修改版本；
- 未在本仓库提供编译好的 `.apj`，需要自行用 waf 编译；
- 混控几何按 `docs/6推矢量ROV固件说明.md` 第 1 节的位置/方向编写；实际 CAD
  不同则需修改 `AP_Motors6DOF_Vectored6.cpp` 的 `geometry()` 并重跑自测；
- ArduPilot 采用 GPLv3，本修改同样遵循 GPLv3，请保留原始版权与许可声明；
- 首次上电务必拆桨，浅水系绳试验后再下水。
