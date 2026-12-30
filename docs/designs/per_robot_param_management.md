# 单车固定路径参数管理与系统级 `omniscope` CLI 工具

*   **Author:** lbw
*   **Status:** Proposed
*   **Date:** 2026-12-30

--------------------------------------------------------------------------------

## Overview

每台 RoboMaster 机器人的硬件标定参数（相机内参、手眼外参、串口路径、云台零点偏置）以及算法参数（EKF、IMM、MPC、弹道与检测阈值）均因单车个体差异而不同。本设计将“代码逻辑与唯一规范参数模板”保存在 Git 仓库内，将“每台车的唯一完整生效参数文件”固定存放在本机仓库外路径，使车端 `git pull` 更新代码逻辑时不触碰、不覆盖已调好的单车参数。

运维、参数检查与调试交互统一收口到 OmniScope：在 `library/OmniScope` 中提供 `install.sh` 将 `omniscope` 安装为系统命令（支持启动 Host 与 `omniscope -p` 本机编辑），并复用仓库已有的车端常驻程序 `library/OmniScope/stayon`（`stayon-sliver`）在不依赖 SSH 的前提下完成远程参数初始化、差异检查、编辑与主程序启停。车端 C++ 主程序执行严格零兜底原则，且标定程序（`calibration/calibrate`）与 OmniScope 运行期热调参均直接持久化写回该单车固定参数文件。

## The Problem

当前所有机器人配置直接存放在 Git 仓库的 `configs/*.yaml`（`configs/sentry.yaml`、`configs/sentry_src.yaml`、`configs/auto_aim_pixel.yaml`）中，日常研发与赛场运维存在四个核心痛点：

1. **代码更新与本车参数互相覆盖**：车端执行 `git pull` 更新算法逻辑时，仓库内 YAML 改动会覆盖或冲突车上已经调好的标定参数与 EKF/MPC 参数。
2. **多车隔离困难与模板漂移**：每台车的硬件与 EKF 参数各不相同，难以用 Git 分支或提交长期维护；同时仓库内多份 `configs/*.yaml` 键集合不一致，导致校验标准不统一。
3. **缺少严格的参数完整性防线**：`modules/params/assemble.hpp` 中多处使用 `param_or<T>`，键名拼写错误或模板新增键缺失时会静默回退默认值，存在带着错误参数启动云台控制的风险。
4. **标定与热调参落盘割裂**：`calibration/calibrate` 仅写回仓库内 `calibration/result.yaml` 需人工复制；OmniScope 运行期热调参仅修改内存，重启即丢失；日常从机参数维护缺乏不依赖 SSH 的统一入口。

## Goals

*   **代码与参数物理分离**：每台车在固定仓库外路径维护唯一一份完整 YAML 参数文件，车端 `git pull` 与重新编译绝不修改或覆盖本车参数。
*   **唯一规范模板与严格零兜底**：仓库收敛为单一规范参数模板；车端在线主程序启动前对照模板执行全量严格校验，遇到文件缺失、任意键缺失、存在模板外未知/拼错键或类型/维度错误时直接报错退出，不做任何默认值兜底。
*   **无 SSH 远程参数运维与系统级 CLI**：通过 `library/OmniScope/install.sh` 将 `omniscope` 安装为系统命令（`omniscope` 启动网页、`omniscope -p` 本机安全编辑）；复用 `stayon-sliver` 在主程序未运行或因缺参退出时仍可远程检查、初始化、编辑参数并重新拉起主程序，且不将 `refactor_auto_aim` 专属路径或 Schema 硬编码进 `library/OmniScope` 子模块。
*   **标定直写与热调参持久化**：`calibration/calibrate` 标定结果与 OmniScope 运行期热调参均直接持久化写回本车固定参数文件，同时保留原文件中文注释与单行矩阵格式，并满足并发安全、防断电损坏与自动时间戳备份。
*   **开发机与离线回放零侵入**：`offline_debug` 与单元测试在无车端固定参数文件的开发机上正常运行；所有在线与离线程序支持显式 `--config` 覆盖默认路径。

## Non-Goals

*   不在 `library/OmniScope`（含 `stayon`）子模块内硬编码 `refactor_auto_aim` 的业务参数 Schema 或固定仓库路径。
*   不另造第二套车端常驻运维守护进程（直接复用 `library/OmniScope/stayon`）。
*   不允许任何形式的“缺文件拿模板跑真车”或“缺键/拼错键静默回退默认值”。
*   不依赖 SSH 作为从机日常参数操控方式。
*   不在第一版实现复杂的三方 YAML AST 自动重排合并（同步新键采用保留原文件 + 追加缺失键方式，避免破坏既有注释与矩阵格式）。

## Open Questions

当前无未决问题：

*   ~~Question 1（车端固定路径选型）~~：作者已确认采用用户级路径 `~/.config/ckyf_auto_aim/robot.yaml`（备份目录 `~/.config/ckyf_auto_aim/backups/`），免 `sudo` 安装，C++ 侧显式展开 `$HOME`，与 `stayon-sliver` 同属同一图形会话用户。
*   ~~Question 2（热调参落盘触发策略）~~：作者已确认采用 **500ms 异步防抖自动落盘**（内存立即生效，后台独立线程合并写入）。

## Critical User Journeys (CUJs)

### CUJ 1: 新车首次装机与参数初始化

*   **Given**: 一台新部署的机器人 NUC，已拉取 `refactor_auto_aim` 仓库，本机尚未存在单车固定参数文件。
*   **When**: 队员执行 `./library/OmniScope/install.sh` 安装 `omniscope` 与 `stayon-sliver`，随后在本机运行 `omniscope param init`（或在调试电脑通过 `omniscope` 网页连上 `stayon-sliver` 远程触发初始化）。
*   **Then**: 仓库唯一规范模板被复制到车端固定路径，自动通过 C++ 严格校验；`stayon-sliver` 可正常识别并管理该文件。

### CUJ 2: 日常 `git pull` 更新代码逻辑（含模板新增键拦截）

*   **Given**: 车端已存在调好的固定参数文件；仓库代码逻辑与规范模板新增了一个参数键，队员在车上执行 `git pull && cmake --build build`。
*   **When**: 车端启动在线自瞄主程序。
*   **Then**:
    *   车端固定参数文件未被 `git pull` 改动。
    *   主程序启动校验检测到缺失新键，立即打印缺失键名并报错退出（不启动云台控制，不兜底）。
    *   队员通过 OmniScope 网页（经 `stayon-sliver`）或本机 `omniscope param sync` 仅追加缺失键并填写取值，校验通过后重新拉起主程序正常运行。

### CUJ 3: 运行期热调参持久化与本机安全编辑

*   **Given**: 车端主程序正在运行，调试电脑运行 `omniscope` 连接到该车。
*   **When**: 队员在 OmniScope 网页调整某个 EKF/规划参数；或在车端终端执行 `omniscope -p` 编辑参数并保存退出。
*   **Then**:
    *   网页热调参在车端内存即时生效，并经异步防抖写盘线程加锁、局部替换键值、校验、备份旧版后原子写回固定参数文件，重启后参数保持生效且原有中文注释与单行矩阵格式完好。
    *   `omniscope -p` 在临时副本中编辑，若保存的内容存在语法错误、缺键或拼错键，校验立即拦截并提示重新编辑或放弃，绝不破坏当前生效文件。

### CUJ 4: 相机内参与手眼外参标定直写

*   **Given**: 车端已存在固定参数文件，队员启动 `calibration/calibrate`（或 `calibrate --handeye`）并通过调试电脑 `omniscope` 网页完成采样。
*   **When**: 队员在网页点击 **CALIBRATE** 完成解算。
*   **Then**: 标定程序通过统一安全写盘链路（文件锁 → 局部替换 `camera_matrix` / `distort_coeffs` / `R_camera2gimbal` / `t_camera2gimbal` → C++ 严格校验 → 时间戳备份 → 原子替换）直接更新车端固定参数文件，重启主程序即可直接生效。

## Technical Plan (Architecture)

```text
+-------------------------------------------------------------------------+
|                         Git 仓库 (refactor_auto_aim)                    |
|  configs/robot.template.yaml   modules/params/param_store.{hpp,cpp}     |
|                                tools/param_check (C++ 严格零兜底校验)   |
+---------------+------------------------------------+--------------------+
                | init / sync / validate             | link / invoke
                v                                    v
+-------------------------------+     +-----------------------------------+
|  ~/.config/ckyf_auto_aim/          |     |  library/OmniScope (通用子模块)   |
|    robot.yaml  (单车唯一文件) |<----+  install.sh -> ~/.local/bin/      |
|    robot.yaml.lock  (flock)   |     |    omniscope (Host + -p + param)  |
|    backups/                   |     |  stayon/stayon-sliver (常驻运维)  |
|      robot.YYYYMMDD_HHMMSS    |     |    UDP 16999 / TLS 16080          |
+------+---------------+--------+     +-----------------+-----------------+
       ^               ^                                ^
       | read+check    | direct safe write              | binding.json
       | +500ms flush  | (lock->patch->check->bak->mv)  | ~/.config/omniscope/
+------+--------+  +---+---------------+                | binding.json
| 在线主程序    |  | calibration/      |                +-------------------+
| apps/*/main   |  | calibrate         |
+---------------+  +-------------------+
```

### 1. 单一规范模板与统一路径解析

*   **规范模板**：将 `configs/sentry_src.yaml`、`configs/sentry.yaml`、`configs/auto_aim_pixel.yaml` 收敛为单一规范模板 `configs/robot.template.yaml`（覆盖所有在线模块与 `remote_logger`、`pixel_ekf` 字段）。
*   **路径优先级（在线 App）**：
    1. 显式命令行参数：`--config <path>` / `-c <path>`（兼容现有位置参数 `<path>`）。
    2. 环境变量：`AUTO_AIM_CONFIG`。
    3. 固定车端路径：`~/.config/ckyf_auto_aim/robot.yaml`（C++ 侧显式展开 `$HOME`，不依赖 shell 展开）。
*   **离线开发与测试隔离**：`offline_debug` 与单元测试保持默认读取仓库模板或测试夹具路径，不强依赖本机存在 `~/.config/ckyf_auto_aim/robot.yaml`。
*   **启动日志**：所有 App 启动时打印解析后的配置**绝对路径**。

### 2. 严格零兜底校验器（`param_store` + `param_check`）

*   **单一事实来源**：复用 `yaml-cpp`、`tact::ParamTable` 与 `modules/params/assemble.hpp` 的全部规则，不另写 Python Schema。
*   **校验项（任一失败均打印精确键名与原因并退出码非 0）**：
    1. 文件存在且 YAML 语法合法。
    2. 模板中的所有键在目标文件中均存在（即使 `assemble.hpp` 中历史遗留了 `param_or`，启动校验也按模板键集合严格拦截缺失）。
    3. 目标文件中不存在模板未声明的未知键或废弃键（彻底拦截 `q_jrek` 类拼写错误）。
    4. 标量类型兼容 C++ 读取规则（`int` 可喂给 `double` 字段），向量/矩阵长度与 `assemble.hpp` 约束一致（如 `camera_matrix` 必须为 9 个有限浮点数）。
*   **独立 CLI 目标 `param_check`**：支持 `--check`、`--diff`（JSON 输出缺失键/未知键/类型错误，供 `omniscope` 与 `stayon-sliver` 直接调用）。

### 3. 统一安全写盘原语（保注释、并发锁、原子替换）

所有写端（`calibration/calibrate` 直写、热调参 500ms 异步防抖、`stayon-sliver` 远程修改、`omniscope -p` 编辑）共用同一套写盘协议：

1. **排他文件锁**：对 `~/.config/ckyf_auto_aim/robot.yaml.lock` 加 `flock(LOCK_EX)`，串行化跨进程/跨线程写入。
2. **局部保注释修改**：
   * 更新已有键（热调参、标定直写、远程单键修改）：按行定位目标键并仅替换其值部分，保留行尾单位注释、分段标题注释与单行矩阵格式（`[...]`）。
   * 同步模板新键（`sync`）：保留原文件全部内容不动，仅将模板中新增键及其关联注释追加到文件末尾的 `# === Synced from template (YYYY-MM-DD) ===` 分段。
3. **临时文件 + 校验**：写入同目录临时文件 `robot.yaml.tmp.<pid>` 并执行 `param_check` 严格校验；校验失败则删除临时文件并返回错误，绝不改动现网文件。
4. **备份 + 原子替换**：将现网文件复制到 `~/.config/ckyf_auto_aim/backups/robot.YYYYMMDD_HHMMSS.yaml`（默认保留最近 20 份），再通过 `fsync` + `rename`/`os.replace` 原子覆盖 `~/.config/ckyf_auto_aim/robot.yaml`。

### 4. 运行期热调参 500ms 异步防抖持久化

*   `modules::Parameters::run()` 收到 OmniScope 下发的 `{"param","value"}` 后：
    1. 校验键存在与类型合法（非法直接拒绝并记录错误日志，不落盘）。
    2. 立即更新内存中的 `ParamTable`（实时生效，不阻塞控制线程）。
    3. 将 `(key, value)` 写入待落盘队列并重置 500ms 防抖定时器。
*   后台独立写盘线程在最后一次修改后 500ms（或进程优雅退出时立即 flush）合并所有脏键，调用上述统一安全写盘原语一次性原子落盘。

### 5. `library/OmniScope` 系统级 CLI 与 `install.sh`（子模块解耦）

*   **免 `sudo` 安装**：`library/OmniScope/install.sh` 将启动包装脚本安装到 `~/.local/bin/omniscope`（若 `~/.local/bin` 不在 `$PATH` 中，输出明确的添加指引），不直接复制 Host Python 源码以免 `git pull` 漂移。
*   **延迟绑定文件 `~/.config/omniscope/binding.json`**：记录 `robot_config_path`、`template_path`、`param_check_bin` 与 `backup_dir`（由 `omniscope param init` 或安装时写入）。`library/OmniScope` 内部不硬编码任何 `refactor_auto_aim` 路径或 Schema。
*   **命令路由（在进入 `rdbg/cli.py` 之前拦截）**：
    *   `omniscope`：启动 OmniScope Host 网页控制台。
    *   `omniscope -p`：按 `$VISUAL` → `$EDITOR` → `nano` → `vi` 打开临时副本，退出后调用 `param_check` 校验，通过则备份并原子替换；失败则提示 `[R]e-edit / [A]bort`。
    *   `omniscope param <init|check|diff|sync|backups|restore>`：执行对应的参数生命周期操作。

### 6. 复用 `library/OmniScope/stayon` 远程参数接口

*   在 `~/.config/stayon/stayon.json` 中新增可选字段 `"param_binding": "~/.config/omniscope/binding.json"`。
*   `stayon-sliver`（UDP `16999` 发现 / TLS `16080` 控制面）新增参数管理路由：
    *   `GET /params/status`、`GET /params/diff`、`GET /params/get`、`GET /params/backups`
    *   `POST /params/init`、`POST /params/sync`、`POST /params/set`、`POST /params/restore`
*   所有校验与安全写盘动作均委托 `binding.json` 指向的 `param_check` 与安全写盘逻辑完成，使主程序因缺参退出时仍可通过 OmniScope 网页无 SSH 修复参数，并用 `stayon` 既有的 `recipe start` 重新拉起主程序。

## Non-Functional Requirements

*   **离线零依赖**：参数校验与写回链路完全基于 C++ `yaml-cpp` 与 Python 标准库，车端断网环境下 100% 可用，不依赖 `PyYAML` 或 `ruamel.yaml`。
*   **断电与并发安全**：同目录临时文件 + `fsync` + `rename` 原子替换 + `flock` 跨进程排他锁，确保多写端并发或突然断电不产生截断/半成品配置。
*   **实时性**：热调参磁盘 I/O 与校验完全移出主控制循环，由独立后台线程 500ms 防抖执行。
*   **同用户一致性**：`stayon-sliver`、其 `recipe` 拉起的主程序与 `omniscope -p` 运行在同一普通用户下，避免 `root` 与普通用户路径分裂（文档明确禁止混用 `root` 级 `systemd` 服务启动主程序）。

## Alternatives Considered

### Alternative A: 缺文件或模板新增键时自动使用默认值兜底启动

*   **Pros**: `git pull` 更新代码后旧车无需补键即可直接启动，减少一次手动/远程操作。
*   **Cons**: 若车端文件缺失会拿着别车或未标定的模板参数直接驱动云台；若拼错键名或遗漏关键新键会静默跑在默认值上，赛场极难排查。
*   **Reason for Rejection**: Rejected by author: 严禁兜底，缺文件、缺新键、未知/拼错键或类型/维度错误必须直接停止、报错退出。

### Alternative B: 使用 SSH 远程登录从机维护参数

*   **Pros**: 无需在 `stayon-sliver` 中新增 `/params/*` 远程参数接口。
*   **Cons**: 赛场调试需要额外开终端记 IP 和账号密码，与 OmniScope 统一控制台割裂。
*   **Reason for Rejection**: Rejected by author: 不采用 SSH 远程控制从机，统一走 OmniScope / `stayon-sliver` 远程操控能力（本机仍保留 `omniscope -p` 快捷编辑）。

### Alternative C: 新建独立的车端常驻运维守护进程

*   **Pros**: 可完全按 `refactor_auto_aim` 业务定制协议，不改动 `library/OmniScope/stayon`。
*   **Cons**: 与仓库内已有的 `stayon-sliver`（UDP `16999` / TLS `16080` + `recipes`）职责重叠，增加额外部署与排障成本。
*   **Reason for Rejection**: 仓库已有 `library/OmniScope/stayon`，通过 `stayon.json` 注入 `param_binding` 即可复用其发现、TLS 控制面与进程启停能力。

### Alternative D: 系统级固定路径 `/etc/auto_aim/robot.yaml`

*   **Pros**: 全机唯一路径，即使混用 `root` 级 `systemd` 与普通用户也不会读错文件。
*   **Cons**: `install.sh` 需要一次 `sudo` 权限设置目录属主/属组。
*   **Reason for Rejection**: Rejected by author: 选择用户级路径 `~/.config/ckyf_auto_aim/robot.yaml`，免 `sudo` 安装且与 `~/.config/stayon/stayon.json` 目录习惯一致。

### Alternative E: 按 App 拆分成多份单车 YAML 文件

*   **Pros**: 每个 App 只关注自己的参数子集，单文件更短。
*   **Cons**: 跨 App 共享的相机内外参、串口和 EKF 参数会重复维护并产生漂移。
*   **Reason for Rejection**: Rejected by author: 正式上场每车只有一套代码，坚持单车单文件。

### Alternative F: 标定结果仅写入 `calibration/result.yaml` / 热调参仅改内存

*   **Pros**: 实现最简单，不涉及文件锁、局部保注释替换与异步防抖写盘。
*   **Cons**: 标定后需人工复制粘贴容易出错；热调参重启即丢失。
*   **Reason for Rejection**: Rejected by author: 标定程序与运行期热调参都必须直接持久化写回 `~/.config/ckyf_auto_aim/robot.yaml`。

### Alternative G: 运行期热调参改为显式点击保存

*   **Pros**: 调试试错时不会自动改写现网配置文件。
*   **Cons**: 队员调完忘记点击保存直接重启会导致参数丢失。
*   **Reason for Rejection**: Rejected by author: 选择 **500ms 异步防抖自动落盘**，配合 `backups/` 提供回滚保护。

### Alternative H: 使用纯 Python（`PyYAML` / `ruamel.yaml`）实现校验与全文重序列化

*   **Pros**: 无需编译独立的 C++ `param_check` 可执行文件。
*   **Cons**: `library/OmniScope/host/requirements.txt` 不含第三方 YAML 库，无网车端离线部署会失败；Python 类型规则易与 C++ `assemble.hpp` 漂移；全文重序列化会丢失中文注释与单行矩阵格式。
*   **Reason for Rejection**: 采用 C++ `param_check`（复用 `yaml-cpp` + `assemble.hpp`）与局部保注释替换策略，保证 100% 离线可用且零规则漂移。

--------------------------------------------------------------------------------

## Detailed Implementation Plan

### Target Files to Create/Modify

#### 1. `configs/robot.template.yaml` (Create) 与旧模板收敛 (Modify/Delete)

*   **Type / Scope**: 仓库唯一规范参数模板
*   **Proposed Changes**: 以当前键集合最完整的 `configs/sentry_src.yaml` 为基底，补齐 `configs/auto_aim_pixel.yaml` 中的 `pixel_ekf` 段以及 `modules/params/assemble.hpp` 读取的全部必填/可选键，形成唯一规范模板 `configs/robot.template.yaml`（保留中文分段注释、单位注释与单行矩阵格式）。`configs/sentry.yaml`、`configs/sentry_src.yaml`、`configs/auto_aim_pixel.yaml` 仅作历史参考删除或迁移指引，不再作为车端默认模板。

#### 2. `tools/yaml.hpp` (Modify)

*   **Type / Scope**: C++ 基础路径解析工具
*   **Proposed Changes**: 新增 `expand_home(const std::string & path)` 显式展开前导 `~/`（读取 `$HOME`）；`tools::project_path()` 对 `~/` 开头路径先展开再原样返回。新增 `default_robot_config_path()` 返回展开后的 `~/.config/ckyf_auto_aim/robot.yaml`。

#### 3. `modules/params/param_store.hpp` 与 `modules/params/param_store.cpp` (Create)

*   **Type / Scope**: C++ 单车参数校验与安全写盘核心库
*   **Proposed Changes**:
    *   `validate_against_template(target_path, template_path)`：解析两者为点分键集合，严格校验文件存在性、YAML 语法、缺失键（零兜底）、未知/废弃键（防拼写错误）、类型兼容性（`int` 可赋给 `double`）以及 `assemble_*` 矩阵维度约束；返回结构化 `ValidationReport`（含 `ok`、`missing_keys`、`unknown_keys`、`type_errors`、`assembly_error`）。
    *   `patch_keys_safely(target_path, template_path, updates, backup_dir, max_backups)`：对 `<target_path>.lock` 加 `flock(LOCK_EX)`，按行局部替换已有键值（保留行尾注释与单行 `[...]` 格式），写入同目录临时文件并调用 `validate_against_template()`，通过后备份现网文件至 `~/.config/ckyf_auto_aim/backups/robot.YYYYMMDD_HHMMSS.yaml`（保留最近 20 份），再 `fsync` + `rename` 原子替换。
    *   `sync_missing_keys_safely(target_path, template_path, backup_dir, max_backups)`：保留原文件全部内容，仅提取模板中缺失键及其关联注释追加到文件末尾 `# === Synced from template (YYYY-MM-DD) ===` 分段，经过同样的校验、备份与原子替换链路。

#### 4. `tools/param_check.cpp` 与 `tools/CMakeLists.txt` (Create / Modify)

*   **Type / Scope**: 独立 C++ 离线校验 CLI 工具（目标名 `param_check`）
*   **Proposed Changes**: 提供 `--check`、`--diff --json`、`--init`、`--sync`、`--set <key=val>`、`--backups`、`--restore <name>` 子命令，直接复用 `param_store` 与 `modules/params/assemble.hpp`。`omniscope` CLI 与 `stayon-sliver` 均直接调用该二进制，保证零 Python 第三方依赖、零规则漂移。

#### 5. `modules/params/parameters.hpp` (Modify)

*   **Type / Scope**: TacT 运行期参数模块
*   **Proposed Changes**:
    *   `init()` 启动时打印解析后的配置绝对路径，并调用 `validate_against_template()`；任一失败直接打印精确键名并退出码非 0 停止（严禁兜底）。
    *   `run()` 收到 OmniScope 热调参 JSON `{"param","value"}` 后：先校验键存在与类型合法（非法拒绝并打日志），内存立即更新生效，同时将 `(key, value)` 写入待落盘队列并重置 **500ms 防抖定时器**；后台独立写盘线程合并脏键后调用 `patch_keys_safely()` 原子落盘；析构/停机前强制 flush 一次。

#### 6. `apps/*/main.cpp` (Modify)

*   **Type / Scope**: 在线 App 启动入口（`sentry`、`infantry`、`auto_aim`、`auto_aim_pixel`、`auto_buff`、`waggle`）
*   **Proposed Changes**: 统一配置路径解析优先级为：**CLI `--config` / `-c`（兼容位置参数） > 环境变量 `AUTO_AIM_CONFIG` > `~/.config/ckyf_auto_aim/robot.yaml`**。`apps/offline_debug/main.cpp` 保持默认读仓库配置 `configs/robot.template.yaml`（可用 `--config` 覆盖），避免开发机无车端文件时失败。

#### 7. `calibration/calibrate.cpp` 与 `calibration/calibrator.cpp` (Modify)

*   **Type / Scope**: 相机内参与手眼外参标定程序
*   **Proposed Changes**: 未显式传 `--config` 时默认读取 `~/.config/ckyf_auto_aim/robot.yaml`（`--test` 模式仍可使用仓库模板）。点击 **CALIBRATE** 解算完成后，调用 `patch_keys_safely()` 将 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal`、`t_camera2gimbal` 直接持久化写回 `~/.config/ckyf_auto_aim/robot.yaml`（保留原有注释与其他参数）。

#### 8. `library/OmniScope/install.sh` (Create)

*   **Type / Scope**: 系统级 CLI 免 `sudo` 安装脚本（保持子模块项目无关）
*   **Proposed Changes**: 幂等创建 `~/.local/bin/omniscope` 包装脚本（指向当前仓库 `library/OmniScope/host/`，不拷贝 Python 源码以免 `git pull` 漂移）；若 `~/.local/bin` 不在 `$PATH` 则输出添加提示；不硬编码 `refactor_auto_aim` 业务路径。

#### 9. `library/OmniScope/host/rdbg/cli.py` (Modify)

*   **Type / Scope**: `omniscope` CLI 参数路由
*   **Proposed Changes**: 在 `argv[0].startswith("-")` 重写为 `serve` 之前拦截 `-p` 与 `param` 子命令：
    *   `omniscope`：保持原有启动 Host 网页行为。
    *   `omniscope -p`：读取 `~/.config/omniscope/binding.json` 获取目标文件与 `param_check_bin`，按 `$VISUAL` → `$EDITOR` → `nano` → `vi` 打开临时副本，退出后调用 `param_check --check`，通过则备份并原子替换，失败提示 `[R]e-edit / [A]bort`。
    *   `omniscope param <init|check|diff|sync|backups|restore>`：转发到 `binding.json` 指定的 `param_check_bin` 与模板路径执行。

#### 10. `library/OmniScope/stayon/` (`config/stayon.json`, `include/stayon/config.hpp`, `src/control_server.cpp`) (Modify)

*   **Type / Scope**: 车端常驻运维服务远程参数接口（保持子模块解耦）
*   **Proposed Changes**: 在 `stayon.json` 新增可选字段 `"param_binding": "~/.config/omniscope/binding.json"`。在 `ControlServer::Route()` 中新增 `/params/status`、`/params/diff`、`/params/get`、`/params/backups` 与 `POST /params/init`、`/params/sync`、`/params/set`、`/params/restore` 路由，通过调用 `binding.json` 声明的 `param_check_bin` 完成校验与安全写盘；主程序缺参退出时仍可远程修复并通过既有 `recipe start` 重启。

#### 11. `tests/test_param_store.cpp` 与 `CMakeLists.txt` (Create / Modify)

*   **Type / Scope**: 单元测试
*   **Proposed Changes**: 覆盖缺失文件、缺失键、未知/拼错键、类型与矩阵维度错误拦截；`patch_keys_safely()` 保留中文注释与单行矩阵格式；`sync_missing_keys_safely()` 仅追加缺失键；时间戳备份数量上限与恢复；并发写入 `flock` 安全；以及 500ms 异步防抖落盘合并验证。

### Verification Plan

*   **Compilation/Build**: `cmake --build cmake-build-debug --target param_check test_param_store calibrate offline_debug`（以及 Linux 车端 `AUTO_AIM_WITH_IO=ON` 全量构建）。
*   **Unit Tests**: `ctest --test-dir cmake-build-debug --output-on-failure`（包含新增 `test_param_store`）。
*   **E2E / Manual Checks**:
    1. 执行 `./library/OmniScope/install.sh` 后在新终端验证 `omniscope --help` 与 `omniscope param check`。
    2. 临时移走 `~/.config/ckyf_auto_aim/robot.yaml`，确认在线主程序直接报错退出且打印明确初始化提示；随后通过 `stayon-sliver` 远程 `/params/init` 初始化并拉起 `recipe`。
    3. 向模板新增一个测试键，确认主程序报错退出并列出缺失键名；执行 `omniscope param sync` 验证原有注释与单行矩阵格式完整保留。
    4. 运行 `omniscope -p` 故意写入语法错误/拼错键，确认被校验拦截且现网文件未被破坏。
    5. 运行期热调参后等待 1s 并重启程序，确认修改值已持久化且无注释丢失。

--------------------------------------------------------------------------------

*Drafted with EGM*
