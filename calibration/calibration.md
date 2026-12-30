# 相机内参与手眼外参标定 — 使用方法

`./build/calibration/calibrate` 支持两种模式：
1. **仅内参模式**（默认）：标定 `camera_matrix` / `distort_coeffs`，无需连接云台。
2. **手眼外参模式**（`--handeye`）：接入串口云台四元数（`io::UartPort`），标定 `R_camera2gimbal` / `t_camera2gimbal` 并输出固定标定板在世界系下的一致性检验指标。

车上跑无窗口程序推流；调试 PC 用 OmniScope host 打开网页操作。

---

## 1. 准备

| 项目 | 说明 |
|------|------|
| 棋盘格 | 默认 **11×8 内角点**，方格 **40 mm**（在 `calibration/result.yaml` 或对应 `configs/*.yaml` 改） |
| 相机 | 默认海康 `hikCamera`（兼容 `hikrobot`）；`exposure_ms` 单位为**毫秒**（也兼容显式 `exposure_us` 微秒字段） |
| 网络 | 车与 PC 同一局域网；车发 beacon，host 自动发现 |
| 目录 | 建议在**仓库根目录**运行（也可从子目录启动，会向上找 `calibration/result.yaml`） |

---

## 2. 编译

```bash
cmake -B build
cmake --build build --target calibrate -j$(nproc)
```

---

## 3. 启动（两台机器）

### 模式 A：仅内参标定（默认）

```bash
./build/calibration/calibrate
```

### 模式 B：手眼外参标定（`--handeye`）

```bash
# 默认复用 ~/.config/ckyf_auto_aim/robot.yaml 中的内参与 R_gimbal2imubody，通过串口 io::UartPort 读四元数
./build/calibration/calibrate --handeye --config=~/.config/ckyf_auto_aim/robot.yaml

# 如需同时重新标定内参（至少 20 组样本）
./build/calibration/calibrate --handeye --config=~/.config/ckyf_auto_aim/robot.yaml --recalib-cam
```

| 参数 | 说明 |
|------|------|
| `--handeye` / `-e` | 开启手眼标定（接入云台四元数，启用静止门控） |
| `--config` / `-c` | 机器人 YAML 配置路径（`--handeye` 时默认 `~/.config/ckyf_auto_aim/robot.yaml`） |
| `--imu` | 四元数来源：仅支持 `gimbal`（串口 `io::UartPort`） |
| `--recalib-cam` | 手眼模式下强制重标内参（默认直接复用 config 中已有内参） |
| `--test` | 无相机/无云台联调假数据源 |

**调试 PC：**

```bash
./library/OmniScope/host/start.sh
# 兼容入口：./library/OmniScope/host/calibrate.sh
```

浏览器打开 `http://127.0.0.1:8080`，首页「车辆」里出现标定进程（beacon `app=calibrate`）后点进去。

无相机/无云台联调（如 macOS 开发机 `AUTO_AIM_WITH_IO=OFF`）：

```bash
./cmake-build-debug/calibration/calibrate --test
./cmake-build-debug/calibration/calibrate --handeye --test
```

---

## 4. 自检（无相机）

```bash
cmake --build cmake-build-debug --target test_calibrate
ctest --test-dir cmake-build-debug -R test_calibrate --output-on-failure
```
