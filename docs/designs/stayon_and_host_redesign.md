# Stayon 职责重构与 OmniScope Host 整合设计

*   **Author:** lbw
*   **Status:** Proposed
*   **Date:** 2026-12-30

--------------------------------------------------------------------------------

## Overview

本设计重构 RoboMaster 车端常驻程序 `stayon-sliver`（下文简称 `stayon`）与上位机调试门户 `OmniScope/host` 的职责边界：

*   **车端 `stayon-sliver`（仅 Ubuntu，原生 C++/Qt5，不引入 Python 运行时依赖）**：随车端图形桌面会话开机自启，承担三项职责——(1) 本地 Qt5 图形化窗口与托盘，用于直接在车上查看和调节机器人参数（无需打开浏览器或启动 `OmniScope/host`）；(2) 运行在真实桌面会话环境中的持久可重连 PTY 远程终端，替代日常 SSH 调试（命令、`vim`、编译、`git`、查看文件、启动带图形界面的程序）；(3) 单车参数管理 HTTP API 与局域网发现。移除旧版 `stayon-host` 二进制、取消“配方进程（recipes）”及 300 秒空闲休眠强杀机制。
*   **Host 端 `OmniScope/host`（支持 Ubuntu 与 macOS）**：由 Python 后端与 CLI（`rdbg`，即 `library/OmniScope/host/rdbg/`）和 React 前端（`host/ui`）组成，承担全部 Host 侧工作：CLI、本机/远端参数管理界面（未配置设备展示空态与《创建机器人参数》按钮）、`xterm.js` 远程终端，以及现有的波形、3D Marker（三维空间可视化图元）、图传、日志、标定与 SWD（Serial Wire Debug，单片机在线变量监视）等 OmniScope 本体功能。用户界面不区分“主机/从机”，所有可连接设备以平级节点呈现。

车端单车参数目录由 `~/.config/auto_aim/` 迁移至 `~/.config/ckyf_auto_aim/`（关联前置设计见 [per_robot_param_management.md](./per_robot_param_management.md)）。`library/OmniScope` 子模块不硬编码业务路径或 Schema，通过 `~/.config/omniscope/binding.json` 与主仓 `param_check` 二进制保持业务无关。

## The Problem

当前车端运维与调试存在四类问题：

1.  **SSH 会话与车端桌面可视化环境割裂**：通过 SSH 登录 NUC 时，默认缺少桌面图形会话的 `DISPLAY`、`WAYLAND_DISPLAY`、`XAUTHORITY` 与 `DBUS_SESSION_BUS_ADDRESS` 等环境变量，远程启动带 OpenCV 窗口、标定界面或可视化工具的程序常因显示环境不一致而失败；此外，赛场 Wi-Fi 抖动会导致普通 SSH 会话中断，正在执行的编译或调试命令随之终止。
2.  **旧版 `stayon` 职责错位且限制过多**：现有 `stayon` 禁止任意 shell、只允许通过预配置的“配方进程（recipes）”启停程序，并强制采用“默认休眠 `sleep` + 300 秒空闲自动杀掉所有配方进程”的状态机；同时 `stayon-host` 作为独立 C++ CLI 与 `OmniScope/host` 并存，导致入口割裂且无法在 macOS 上低成本维护。
3.  **车端本地调参、远程调参与多车参数管理分散**：车端插显示器时需要直接打开本地图形窗口改参数；远程联调时需要从 Ubuntu 或 macOS 笔记本统一查看、修改、校验与回滚多台车的参数，并随时切换到 OmniScope 查看波形、3D 与图像；现有方案把参数编辑（`omniscope -p`）、进程控制（`stayon-host`）和波形观测（`host` 网页）分散在三套工具里。
4.  **局域网发现与并发写盘存在既有隐患**：现有 `stayon` 的 `presence.cpp` 在 Release 下禁用回环地址、仅依赖容易在赛场 Wi-Fi/跨 VLAN 丢包的 UDP 广播且存在频率钳位缺陷；`rdbg/cli.py` 写入参数文件前未获取 `.lock` 文件锁，存在与车端 C++ 写盘并发竞态的风险。

## Goals

*   **收紧车端 `stayon-sliver` 职责（仅 Ubuntu）**：
    *   保留原生 C++/Qt5 实现（不引入 Python 运行时依赖）与 XDG Autostart 图形会话开机自启；
    *   将本地 Qt5 窗口改造为车端机器人参数查看与调节界面（关窗收进托盘，服务常驻）；
    *   提供可断线重连的完整交互式 PTY 远程终端（继承图形桌面环境变量，支持 shell 命令、`vim`、编译、`git`、查看文件与启动程序）；
    *   对外提供单车参数读写/校验/备份/恢复 API 与局域网发现（Release 下开放回环）；
    *   移除 `stayon-host`、`recipes`（配方进程）及 `sleep`/`wake` 300 秒休眠强杀机制。
*   **在 `OmniScope/host` 统一全部 Host 能力（Ubuntu + macOS）**：
    *   在现有 `host/rdbg` + `host/ui` + `omniscope` CLI 中整合设备平级列表（局域网发现 + 手动保存 IP 直连）、参数管理页、持久远程终端（`xterm.js`）以及现有波形/3D/图传/日志/标定/SWD 功能；
    *   用户界面不出现“主机/从机”区分，但顶部导航栏固定显示当前操作的设备名与 IP；
    *   本机打开默认展示本机参数管理；当本机未配置机器人参数（如 macOS 或未配置开发机）时，显示“无参数（当前设备不是已配置机器人）”并提供《创建机器人参数》按钮。
*   **参数存储迁移与子模块解耦**：
    *   机器人端参数根目录由 `~/.config/auto_aim/` 迁移至 `~/.config/ckyf_auto_aim/`；
    *   `library/OmniScope` 不硬编码业务仓库路径或参数 Schema，继续通过 `~/.config/omniscope/binding.json` 与 `param_check` 交互；
    *   所有参数写入路径统一走文件锁 + `param_check` 校验 + 备份 + 原子替换。

## Non-Goals

*   **不做文件传输**：不支持 `scp`、SFTP 或网页文件上传/下载功能。
*   **v1 不做鉴权体系**：第一版不引入用户登录、口令或证书配对流程。
*   **macOS 不运行 `stayon-sliver`**：`stayon-sliver` 仅面向 Ubuntu 车端；macOS 仅运行 `OmniScope/host`。
*   **不新建独立跨平台桌面套壳应用**：不引入 Electron/Tauri 等新桌面壳工程，Host 界面继续通过 `OmniScope/host` 在浏览器中提供。
*   **不重构 OmniScope 遥测数据面**：现有 `:15000+` 多车遥测/波形/3D/图像接收与分流机制在 v1 保持不变。
*   **v1 不做多文件参数拆分**：`~/.config/ckyf_auto_aim/` 内具体拆分几个文件及命名规则留待后续专题确定；v1 接口严格面向单文件绑定契约，不做推测性多文件抽象。

## Open Questions

*   **Question 1（`~/.config/ckyf_auto_aim/` 未来多文件拆分）**：后续专题确定该目录下是否拆分多个参数文件及命名规则；本设计 v1 按单文件 `robot.yaml` 实现，待后续方案确定后再演进 API。

## Critical User Journeys (CUJs)

### CUJ 1: 车端 Ubuntu 开机自启与本地窗口调参

*   **Given**: 机器人 NUC 安装 Ubuntu 桌面系统，已部署新版 `stayon-sliver` 且配置好 `~/.config/omniscope/binding.json`（指向 `~/.config/ckyf_auto_aim/robot.yaml` 与 `param_check`）。
*   **When**: NUC 开机自动登录图形桌面，队员接上显示器点击系统托盘图标打开 `stayon-sliver` 窗口，修改参数并点击保存。
*   **Then**: `stayon-sliver` 开机后已在桌面会话中自动常驻；保存时自动加文件锁、调用 `param_check --check --json` 校验、备份旧配置并原子替换；若校验失败则提示具体错误且不破坏原文件；关闭窗口后 `stayon-sliver` 退回托盘继续提供远程终端与参数 API。

### CUJ 2: macOS / Ubuntu 通过 OmniScope 远程终端替代 SSH 调试（含断线重连）

*   **Given**: 调试电脑（macOS 或 Ubuntu）运行 `OmniScope/host` 打开浏览器，车端 Ubuntu NUC 运行 `stayon-sliver` 并处于同一局域网（自动发现或已保存 IP）。
*   **When**: 队员在节点列表切换到目标车辆，打开远程终端执行 `git pull`、`cmake --build build`、`vim` 查看文件，并直接启动带可视化窗口的程序；期间 Wi-Fi 闪断 5 秒后恢复或队员刷新浏览器页面。
*   **Then**: 远程终端在车端图形会话环境中正常运行（带 `DISPLAY` 等环境变量，图形程序正常弹出）；网络恢复或刷新页面后自动重连至原 PTY 会话并回放缓存输出，编译与 `vim` 进程未中断。

### CUJ 3: macOS 未配置本机打开 OmniScope 管理多车参数并查看波形

*   **Given**: 队员在 macOS 笔记本（本机未配置机器人参数）上启动 `OmniScope/host`。
*   **When**: 浏览器打开首页，先看到本机视图，随后点击侧边栏中发现的 `nuc-sentry` 节点，修改其参数并保存，再切换至波形/3D 观测视图。
*   **Then**: 本机默认页面显示“无参数（当前设备不是已配置机器人）”与《创建机器人参数》按钮（在无本地 `stayon-sliver`/`param_check` 的 macOS 上点击后提示选择并连接到一台 Ubuntu 车辆执行初始化）；切换到 `nuc-sentry` 后，所有参数请求经本机 `rdbg` 代理转发至车端 `stayon-sliver`（无浏览器跨域或证书弹窗），经车端 `param_check` 校验通过后原子写回并备份；在同一工作台即可打开该车的 OmniScope 波形、3D 与图传视图。

## Technical Plan (Architecture)

### 1. 总体架构与端口映射

所有机器在用户界面中表现为平级节点（Node），不区分“主机/从机”；控制面（参数管理、持久 PTY 终端、节点信息）与高频遥测数据面保持分离（遥测数据面 `:15000+` 在 v1 保持现有机制不变）：

```text
[调试机：Ubuntu / macOS]                              [车端：Ubuntu NUC]
┌────────────────────────────────────┐                ┌────────────────────────────────────────────┐
│ 浏览器 (OmniScope/host UI)         │                │ stayon-sliver (C++/Qt5, 图形会话开机自启)   │
│  ├─ 平级节点切换 (本机 / 远端车辆) │                │  ├─ 本地 Qt5 窗口 + 托盘 (本地参数调节)     │
│  ├─ 参数管理页 (空态/编辑/备份)    │                │  ├─ 局域网发现 (UDP hello_port=16999)       │
│  ├─ 远程终端 (xterm.js)            │                │  ├─ REST 控制服务 (TCP api_port=16080)      │
│  └─ OmniScope 本体 (波形/3D/图传)  │                │  └─ WS PTY 服务 (Qt5::WebSockets, 16081)    │
└────────────────┬───────────────────┘                └────────────┬───────────────────────────────┘
                 │ http://127.0.0.1:8080 (--port 可配)             │ 调用 param_check --json + flock
                 ▼                                                 ▼
┌────────────────────────────────────┐                ┌────────────────────────────────────────────┐
│ rdbg (Python, OmniScope/host)      │ REST (:16080)  │ ~/.config/ckyf_auto_aim/                   │
│  ├─ 节点发现 + machines.json 收藏  ├───────────────►│  ├─ robot.yaml (v1 单文件生效参数)          │
│  ├─ 请求转发代理 (/api/nodes/...)  │ WS   (:16081)  │  ├─ robot.yaml.lock (flock 互斥)           │
│  ├─ 本机参数路由 (优先走回环stayon)│                │  └─ backups/ (时间戳自动备份)               │
│  ├─ omniscope CLI (-p / param)     │                └────────────────────────────────────────────┘
│  └─ OmniScope 遥测接收 (:15000+)   │◄══ UDP/TCP (v1 保持不变) ══► 车端自瞄/标定主程序
└────────────────────────────────────┘
```

端口映射（配置于 `stayon.json` 与 `rdbg` 启动参数）：
*   `hello_port`：UDP `16999`（节点发现广播与应答）。
*   `api_port`：TCP `16080`（HTTP REST 参数管理、节点信息、PTY 会话管理）。
*   `ws_port`：TCP `16081`（基于 `Qt5::WebSockets` 的 `QWebSocketServer`，承载持久 PTY 双向字节流，避免手写 RFC 6455 帧解析）。
*   `OmniScope/host` 本机监听端口：默认 `127.0.0.1:8080`（可通过 `omniscope --port <N>` 配置）。

### 2. 配置文件契约（`binding.json`、`stayon.json`、`machines.json`）

*   **`~/.config/omniscope/binding.json`**（既有契约，保持业务无关）：
    ```json
    {
      "robot_config_path": "/home/<user>/.config/ckyf_auto_aim/robot.yaml",
      "template_path": "/path/to/Refactor_Aim/configs/robot.template.yaml",
      "param_check_bin": "/path/to/Refactor_Aim/build/tools/param_check",
      "backup_dir": "/home/<user>/.config/ckyf_auto_aim/backups"
    }
    ```
*   **`~/.config/stayon/stayon.json`**：
    ```json
    {
      "machine": "nuc-sentry",
      "hello_port": 16999,
      "api_port": 16080,
      "ws_port": 16081,
      "hello_hz": 0.5,
      "param_binding": "~/.config/omniscope/binding.json"
    }
    ```
*   **`~/.config/omniscope/machines.json`**（Host 侧手动保存的车辆 IP 列表，用于跨 VLAN/丢广播场景兜底）：
    ```json
    {
      "saved": [
        { "id": "sentry-1", "name": "nuc-sentry", "host": "192.168.1.20", "api_port": 16080, "ws_port": 16081 }
      ]
    }
    ```

### 3. 车端 `stayon-sliver`（仅 Ubuntu，原生 C++/Qt5）

*   **移除历史包袱**：移除 `stayon-host` 目标（`host_main.cpp`、`cli.cpp`、`include/stayon/cli.hpp`）、移除 `recipes` 模块（`recipes.cpp`、`include/stayon/recipes.hpp`）、移除 `sleep`/`wake` 状态门控与 300 秒空闲强杀定时器。
*   **本地 Qt5 参数调节窗口（`settings_window.cpp`）**：
    *   保留原因：作者明确要求车端插显示器时无需打开浏览器或启动 `OmniScope/host` 即可直接调参。
    *   改造现有窗口为机器人参数查看与编辑界面，复用 `LoadParamBinding()` 与 `RunParamChecker()`（通过异步 `QProcess` 调用 `param_check --json`，避免阻塞 UI 与 PTY 事件循环）；状态栏展示当前活跃远程 PTY 连接数；关窗隐藏至系统托盘。
*   **HTTP REST 控制面（`control_server.cpp`，TCP `:16080`）**：
    *   复用并扩展现有 `LoadParamBinding()` 与 `RunParamChecker()`；所有接口仅接受回环与 RFC1918 私有网段来源（非允许来源返回 `403 Forbidden`）。
    *   `GET /v1/info` → `200 OK`：`{"machine":"nuc-sentry","platform":"linux","ws_port":16081,"param_configured":true,"active_pty_count":1}`。
    *   `GET /v1/params` → `200 OK`：`{"configured":true,"path":"...","content":"<yaml>"}`（未配置时返回 `{"configured":false}`）。
    *   `POST /v1/params/validate`（请求体 `{"content":"<yaml>"}`）→ 调用 `param_check --check --json`，返回 `200 OK`：`{"ok":true,"errors":[]}` 或 `422 Unprocessable Entity`：`{"ok":false,"errors":[...]}`。
    *   `PUT /v1/params`（请求体 `{"content":"<yaml>"}`）→ 获取 `robot.yaml.lock`（非阻塞/短超时 2s，超时返回 `409 Conflict`）→ `param_check --check --json` → 时间戳备份至 `backup_dir` → `rename` 原子替换；返回 `200 OK` 或 `422`。
    *   `GET /v1/params/backups` → `200 OK`：`{"backups":[{"name":"robot.20261230_170000.yaml","mtime":1767085200}]}`。
    *   `POST /v1/params/restore`（请求体 `{"name":"robot.20261230_170000.yaml"}`）→ 加锁校验并恢复指定备份。
    *   `POST /v1/params/init` → 调用 `param_check --init --json` 按模板初始化车端参数文件。
    *   `GET /v1/pty` / `POST /v1/pty`（可选 `{"cols":120,"rows":40,"cwd":"..."}`）/ `DELETE /v1/pty/{id}` → 列举、创建、销毁 PTY 会话。
*   **WebSocket 持久 PTY 服务（`pty_manager.{hpp,cpp}` + `Qt5::WebSockets`，TCP `:16081`）**：
    *   端点：`WS /v1/pty/{id}/ws`。
    *   帧格式：**Binary 帧**承载原始 PTY stdin/stdout 字节流；**Text 帧**承载 JSON 控制消息（如 `{"type":"resize","cols":120,"rows":40}` 触发 `TIOCSWINSZ`，或服务端推送 `{"type":"exit","code":0}`）。单帧上限 `64 KB`。
    *   生命周期与上限：使用 Linux `openpty()`/`forkpty()`（链接 `-lutil`）继承 `stayon-sliver` 所在图形会话环境变量，默认 shell 取 `$SHELL`（回退 `/bin/bash`），默认 `cwd` 取 `$HOME`。最多允许 `8` 个并发会话（超限返回 `429 Too Many Requests`），会话 ID 为 8 位随机十六进制串；每会话环形输出缓存固定 `256 KB`；支持多客户端同时附着（输出广播、最近一次 `resize` 生效）；WebSocket 断开仅 detach 不发 `SIGHUP`，重连立即回放缓存；子进程退出后保留退出码供前端展示，直至显式 `DELETE` 或会话槽位回收。
*   **局域网发现（`presence.cpp`）**：移除 Release 下禁用回环的限制，修复 `hello_hz` 频率计算缺陷，广播包携带 `api_port` 与 `ws_port` 并移除 `mode=sleep/wake` 门控字段。

### 4. Host 端 `OmniScope/host`（Ubuntu + macOS）

*   **节点注册与代理转发（`host/rdbg/nodes.py`、`proxy.py`、`hub_app.py`）**：
    *   `GET /api/nodes`：合并本机节点（`id: local`）、UDP `16999` 自动发现节点与 `machines.json` 手动保存节点（按 `host:api_port` 去重）。
    *   `POST /api/nodes/saved` / `DELETE /api/nodes/saved/{id}`：管理 `machines.json`。
    *   `/api/nodes/{id}/params*` 与 `WS /ws/nodes/{id}/pty/{sessionId}/ws`：原样转发 HTTP 状态码、请求/响应体与 WebSocket 帧至目标节点（浏览器始终只访问 `127.0.0.1:8080`，规避跨域与自签证书拦截）。
    *   **本机写入收敛**：当操作 `local` 节点且本机 `127.0.0.1:16080`（`stayon-sliver`）可达时，本机参数读写优先转发给 `stayon-sliver`，避免 C++/Python 双写路径漂移；仅在无 `stayon-sliver` 运行时（如维护态停服或 CLI 离线编辑），`rdbg/cli.py` 走本地回退路径并获取 `target + ".lock"`（`flock(LOCK_EX)`，2s 超时）。
    *   **CLI 边界**：保持现有 `omniscope`、`omniscope -p`、`omniscope param <subcmd>` 入口不变；节点切换、保存与远程终端统一在 Web UI 中提供，不额外复制 `stayon-host` 子命令。
*   **前端工作台（`host/ui`）**：
    *   在顶部导航栏固定展示当前节点名称与 IP（不出现“主机/从机”字样），侧边栏平级列出本机与局域网/已保存车辆。
    *   默认选中 `local` 参数管理页：未配置时展示“无参数（当前设备不是已配置机器人）”与《创建机器人参数》按钮（Ubuntu 本机可直接触发初始化；macOS 无本地 `stayon-sliver`/`param_check` 时弹出引导对话框提示选择并连接一台 Ubuntu 车辆）。
    *   终端页使用 `@xterm/xterm` 与 `@xterm/addon-fit` 连接 `/ws/nodes/{id}/pty/{sessionId}/ws`，支持断线自动重连与窗口 `resize`。

## Alternatives Considered

### Alternative A: 车端与 Host 端全部统一为 Python 守护进程 + 浏览器页面

*   **Pros**: 仅需维护单一 Python 实现，消除 Qt5 依赖，跨平台维护成本最低。
*   **Cons**: 车端常驻进程依赖 Python 运行时环境，无法保留车端原生 Qt5 本地调参窗口。
*   **Reason for Rejection**: Rejected by author: 车端 `stayon-sliver` 需保持原生 C++/Qt5 实现并保留本地图形调参窗口。

### Alternative B: 新建独立跨平台桌面套壳应用（Tauri / Electron）替代 `OmniScope/host`

*   **Pros**: 可提供原生安装包、菜单栏图标与独立窗口。
*   **Cons**: 引入额外桌面壳工程与打包发布链，与现有 `OmniScope/host` 网页门户形成两套前端入口，维护成本高。
*   **Reason for Rejection**: Rejected by author: 收紧策略后不另起独立桌面软件，全部 Host 能力统一收口到 `OmniScope/host`。

### Alternative C: 保留旧版“配方进程（recipes）”白名单启停与 300 秒空闲休眠强杀

*   **Pros**: 限制远程可执行命令范围。
*   **Cons**: 无法满足远程 `vim`、编译、`git` 和临时调试命令需求；300 秒空闲强杀会意外中断调试或机器人程序；与持久 PTY 终端职责重复。
*   **Reason for Rejection**: Rejected by author: 取消配方进程与空闲强杀，远程统一通过持久 PTY 发送 shell 指令执行。

### Alternative D: 在旧版 `control_server.cpp` 上手工实现单端口 HTTP + RFC 6455 WebSocket

*   **Pros**: 少用一个端口。
*   **Cons**: 现有解析器为单次 `Connection: close` 手工实现，混写 RFC 6455 帧解析复杂度高、边界脆弱。
*   **Reason for Rejection**: 改用 Qt5 标准模块 `Qt5::WebSockets`（`QWebSocketServer` 运行于独立 `ws_port: 16081`），消除手工协议解析风险。

### Alternative E: 在浏览器端直接跨域请求车端 `stayon-sliver`

*   **Pros**: 省去本机 `rdbg` 转发层。
*   **Cons**: 在 macOS/Ubuntu 浏览器上直接请求局域网 IP 易触发 CORS 拦截与证书弹窗。
*   **Reason for Rejection**: 由本机 `rdbg` 代理转发，使浏览器仅访问 `127.0.0.1:8080`。

## Risks & Mitigations

*   **风险 1（v1 无鉴权局域网 PTY 暴露）**：在共享实验室或赛场 Wi-Fi 下，同子网任意设备均可访问 `:16080`/`:16081` 执行任意图形会话 shell 命令。
    *   **缓解**：v1 仅用于隔离的队内/实验局域网；服务端默认限制仅接受回环与 RFC1918 私有网段来源（其余返回 `403`）；车端 Qt5 状态栏与托盘持续显示当前活跃远程 PTY 连接数，便于现场察觉异常接入。
*   **风险 2（PTY 会话泄漏与 `/dev/pts` 耗尽）**：由于断线不杀子进程，长期累积可能耗尽伪终端资源或内存。
    *   **缓解**：硬性限制最大并发会话数为 `8`，单会话环形输出缓存上限 `256 KB`，单 WS 帧上限 `64 KB`，并在 UI 提供显式销毁会话按钮。
*   **风险 3（`stayon-sliver` 异常退出导致全部 PTY 中断）**：所有 PTY 子进程由 `stayon-sliver` 托管，进程崩溃将丢失活动会话。
    *   **缓解**：通过异步 `QProcess` 执行 `param_check` 与短超时 `flock` 防止主循环卡死；依赖 Ubuntu 桌面会话自启快速拉起，并保持 `stayon-sliver` 代码精简以降低崩溃面。
*   **风险 4（Ubuntu 桌面会话假设）**：若 NUC 无头启动未登录图形会话，XDG Autostart 不会拉起 `stayon-sliver` 或缺少 `DISPLAY`。
    *   **缓解**：明确本方案面向已配置自动登录图形会话（含虚拟显示器/HDMI 欺骗器）的 Ubuntu 车端部署环境。

## Non-Functional Requirements

*   **Resource Bounds**：车端 `stayon-sliver` 为原生 C++/Qt5 单进程；单 PTY 会话输出环形缓存上限 `256 KB`，最大并发 PTY 会话 `8` 个，单 WS 帧上限 `64 KB`。
*   **Concurrency & Integrity**：参数写入统一经 `flock(LOCK_EX)`（2s 超时）→ `param_check --check --json` 校验 → 时间戳备份 → `rename`/`os.replace` 原子替换。
*   **Rollout & Migration**：参数默认路径由 `~/.config/auto_aim/` 迁移至 `~/.config/ckyf_auto_aim/`；启动校验若检测到旧目录存在而新目录缺失，日志打印迁移指引但不静默回退旧路径。

## Detailed Implementation Plan

### Execution Phases

1.  **Phase 1（主仓参数路径迁移）**：更新 `tools/yaml.hpp` 与相关文档，确认 `param_check --json` 与单元测试通过。
2.  **Phase 2（车端 `stayon-sliver` 重构）**：移除 `stayon-host`/`recipes`/`sleep`，接入 `Qt5::WebSockets` + `pty_manager`，升级 REST 接口与本地 Qt5 参数窗口，修复 `presence.cpp`。
3.  **Phase 3（`OmniScope/host` 整合）**：实现 `nodes.py`、`proxy.py`、`cli.py` 文件锁回退与前端节点/参数/终端页面，完成跨平台联调。

### Target Files to Create/Modify/Delete

#### 1. 主仓参数路径迁移（`Refactor_Aim`）

*   `tools/yaml.hpp` (**Modify**):
    *   将 `default_robot_config_path()` 与 `default_robot_backup_dir()` 的默认路径由 `~/.config/auto_aim/robot.yaml` 及 `~/.config/auto_aim/backups` 迁移至 `~/.config/ckyf_auto_aim/robot.yaml` 及 `~/.config/ckyf_auto_aim/backups`。
*   `tools/param_check.cpp` (**Verify / Minimal Modify**):
    *   现有实现已通过 `rep.to_json()` / `res.to_json()` 支持 `--json` 输出并委托 `tools/yaml.hpp` 解析默认路径；仅核对错误字段满足 `stayon-sliver` 与 `rdbg` 解析需求（若缺失旧目录迁移提示则补充）。
*   `modules/params/param_store.cpp` & `modules/params/param_store.hpp` (**Verify / Minimal Modify**):
    *   核对备份与锁路径与新目录一致，保持 `flock` + 原子替换逻辑不变。
*   `docs/designs/per_robot_param_management.md` (**Modify**):
    *   同步更新固定路径为 `~/.config/ckyf_auto_aim/` 及与新版 `stayon-sliver` 的对接说明。

#### 2. 车端 `stayon-sliver`（`library/OmniScope/stayon/`）

*   `library/OmniScope/stayon/CMakeLists.txt` (**Modify**):
    *   `find_package(Qt5 REQUIRED COMPONENTS Widgets Network WebSockets)`；链接 `Qt5::WebSockets` 与 `util`（`openpty`/`forkpty`）；移除 `stayon-host` 构建目标及 `recipes` 源码；新增 `pty_manager.{hpp,cpp}`；Release 默认开启本机回环发现。
*   `library/OmniScope/stayon/src/host_main.cpp`, `src/cli.cpp`, `include/stayon/cli.hpp` (**Delete**):
    *   移除独立 `stayon-host` CLI。
*   `library/OmniScope/stayon/src/recipes.cpp`, `include/stayon/recipes.hpp` (**Delete**):
    *   移除配方进程模块。
*   `library/OmniScope/stayon/include/stayon/pty_manager.hpp` & `src/pty_manager.cpp` (**Create**):
    *   实现基于 `openpty()`/`forkpty()` 的持久 PTY 会话管理（上限 8 会话、256 KB 环形缓存、非阻塞读写、`TIOCSWINSZ` 同步、断开 detach、重连回放、退出码保留）。
*   `library/OmniScope/stayon/include/stayon/control_server.hpp` & `src/control_server.cpp` (**Modify**):
    *   扩展现有 `LoadParamBinding()` 与 `RunParamChecker()`（改为异步 `QProcess` 调用 `param_check --json`）；在 `:16080` 提供 `/v1/info`、`/v1/params*`、`/v1/pty*` REST 接口；在 `:16081` 挂载 `QWebSocketServer` 提供 `WS /v1/pty/{id}/ws`（Binary I/O + JSON 控制帧，单帧上限 64 KB）；增加 RFC1918 + loopback 来源检查（非允许来源返回 `403`）。
*   `library/OmniScope/stayon/src/presence.cpp` & `include/stayon/config.hpp` & `src/config.cpp` (**Modify**):
    *   新增 `ws_port` 配置字段；移除 `session_idle_s` 与 `recipes`；移除 Release 回环屏蔽并修复 `hello_hz` 定时器频率计算；广播包包含 `api_port` 与 `ws_port`。
*   `library/OmniScope/stayon/src/core.cpp` & `src/app.cpp` (**Modify**):
    *   移除 `sleep`/`wake` 状态机与 300s 强杀定时器；挂载 `pty_manager` 与 `QWebSocketServer`。
*   `library/OmniScope/stayon/include/stayon/settings_window.hpp` & `src/settings_window.cpp` (**Modify**):
    *   重构为车端本地机器人参数查看与调节窗口，调用 `param_check --json` 校验并加锁原子保存，状态栏显示活跃远程 PTY 数量。
*   `library/OmniScope/stayon/config/stayon.json`, `DESIGN.md`, `README.md` (**Modify**):
    *   同步更新配置样例与文档。

#### 3. Host 端 `OmniScope/host`（`library/OmniScope/host/`）

*   `library/OmniScope/host/rdbg/nodes.py` (**Create**):
    *   维护本机节点（`local`）、UDP `16999` 发现节点与 `~/.config/omniscope/machines.json` 手动保存节点的合并与去重逻辑。
*   `library/OmniScope/host/rdbg/proxy.py` (**Create**):
    *   实现 HTTP REST（转发状态码、响应头与响应体）与 WebSocket 帧转发代理；`local` 节点在 `127.0.0.1:16080` 可达时优先走 `stayon-sliver`。
*   `library/OmniScope/host/rdbg/apps/hub_app.py` (**Modify**):
    *   挂载节点发现线程、`/api/nodes*` 与 `/ws/nodes*` 路由。
*   `library/OmniScope/host/rdbg/cli.py` (**Modify**):
    *   在 `_run_param_edit()` 中优先检测并走 `stayon-sliver` 或在本地回退写入时加 `target + ".lock"`（`flock(LOCK_EX)`，2s 超时）。
*   `library/OmniScope/host/ui/package.json` (**Modify**):
    *   新增 `@xterm/xterm` 与 `@xterm/addon-fit` 依赖。
*   `library/OmniScope/host/ui/src/app/App.tsx`, `AppShell.tsx`, `HomePage.tsx` (**Modify**):
    *   在顶部导航栏固定展示当前节点名与 IP；接入节点侧边栏与默认 `local` 参数管理视图路由。
*   `library/OmniScope/host/ui/src/features/nodes/NodeSidebar.tsx`, `ParamManagerPage.tsx`, `RemoteTerminalPage.tsx`, `AddMachineModal.tsx` (**Create**):
    *   实现平级节点列表、手动添加/删除车辆弹窗、参数编辑/校验/备份恢复页（含未配置空态与《创建机器人参数》按钮）及 `@xterm/xterm` 持久终端页。
*   `library/OmniScope/README.md` & `library/OmniScope/host/HOST.md` (**Modify**):
    *   同步更新架构与使用文档。

### Verification Plan

*   **主仓编译与单测**：
    *   `cmake --build build --target param_check test_param_store && ./build/test_param_store` 全部通过，且验证 `param_check --check --json` 默认解析 `~/.config/ckyf_auto_aim/robot.yaml`。
*   **车端 `stayon-sliver` 构建与冒烟（Ubuntu）**：
    *   `cd library/OmniScope/stayon && cmake -B build && cmake --build build -j` 编译通过，仅产出 `stayon-sliver`。
    *   验证本地 Qt5 参数窗口可打开、编辑、拦截非法 YAML 并保存；关窗最小化至托盘。
    *   验证 `GET /v1/info` 与 `GET /v1/params` 在 `127.0.0.1:16080` 与局域网 IP 均返回 `200`，非 RFC1918 来源返回 `403`。
*   **持久 PTY 终端验证**：
    *   从 macOS 与 Ubuntu 的 `OmniScope/host` 打开远程终端，验证 `echo $DISPLAY` 非空、可运行 `git`/`cmake`/`vim`。
    *   运行持续输出命令或 `vim` 时断网 5 秒或刷新页面重连，验证原进程存活、缓存回放，且终端缩放后 `tput cols` / `tput lines` 与 `xterm.js` 视口尺寸一致。
    *   验证创建第 9 个并发 PTY 会话返回 `429`。
*   **Host 后端自动化单测与前端构建**：
    *   新增 Python 单测（`library/OmniScope/host/tests/test_nodes_proxy.py`）覆盖 `nodes.py` 合并去重、`proxy.py` 路由转发与 `cli.py` `flock` 并发互斥。
    *   `./library/OmniScope/host/ui/build.sh` 构建通过；验证 macOS 未配置本机展示“无参数（当前设备不是已配置机器人）”与《创建机器人参数》引导弹窗。

--------------------------------------------------------------------------------

*Drafted with EGM*
