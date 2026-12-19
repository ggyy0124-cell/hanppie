---
name: verify
description: How to verify a change in the hanppie repository before calling it done or opening a PR — which checks to run for C++ SDK, Python, Kotlin/KMP and docs changes, what only a real robot can confirm, and real-robot safety rules. Use before reporting work as finished, before opening or approving a PR, or when asked to test/验证/自查 a change.
---

# 验证改动

按改动的影响面选检查，不做无关的全量测试。交付时写明做到了哪一层证据：静态检查 → 自动化测试 → 平台构建 → UI 运行 → 设备连接 → 物理动作。上一层不能代替下一层，没做到的层级要说出来。CI 实际跑哪些作业以 `.github/workflows/ci.yml` 为准；master 的必过检查以分支保护设置为准。

## C++ SDK（`cpp/`）

Linux / macOS 上一条命令跑完 CI 中除 Windows 以外的全部 C++ 检查：

```bash
scripts/check-cpp.sh            # 或单独一步：build | single-header | classroom | golden
```

- `classroom` 需要 Git LFS 音轨 `friday_disco/audio/0_friday_night.opus`。没有 git-lfs 的机器可用 curl 从 `https://media.githubusercontent.com/media/ggyy0124-cell/hanppie/master/<路径>` 取，用完 `git restore` 还原。
- 改了 `src/hanppie` 的协议或载荷：重新生成 `cpp/tests/golden_vectors.inc` 再跑 `golden`。
- 改了课堂样例：先 `python3 cpp/tools/generate_classroom_samples.py`，再跑 `classroom`。

**Windows**：以 CMake/ctest 为准（`task cpp:test`），Dev-C++ 4.9.2 由 CI 的 `devcpp` 作业检查，`check-cpp.sh` 不支持 Git Bash。没装 Visual Studio 时，CMake 默认的 VS 生成器会失败，配置时加 `-G Ninja` 或 `-G "MinGW Makefiles"`。

- 新生成的 exe 第一次联网时，Windows 防火墙会短暂拦截 UDP，首次运行的连接结果不可信，放行后重跑。
- PowerShell 默认编码与 GBK 控制台不同，看到乱码先确认编码，再判断是不是程序问题。SDK 输出只用 ASCII。

## Python（`src/hanppie`、`tests/`、`scripts/`）

```bash
task lint && task test      # ruff 格式与规则、离线 pytest
uv run prek run --all-files # 含 __all__ 布局检查
```

机内载荷（`src/robomaster`、presets 脚本）要保持 Python 3.6 兼容，现有工具不检查这一点，改动时人工确认没有用到 3.7+ 语法（如 f-string 里的 `=`、海象运算符、`dataclasses`）。

## Kotlin / KMP

```bash
task kotlin:test            # robot-core 桌面测试、shared JVM 测试、桌面 App 编译
```

Gradle 配置了 `-Xmx4g`，小内存机器上先关掉其他大进程。UI 改动先在桌面运行验证（`task desktop:run`），用户确认功能完整后才做 Android。界面验收按 `DESIGN.md`。

## 文档

链接和锚点有效；图用 Mermaid；同一事实只在一处维护（见 `AGENTS.md` 文档边界）。

## 只能在真机上确认的

这些在模拟、回环测试或编译里都确认不了，PR 里必须给出真机证据（报文、日志或现场确认），或者明确写“未真机验证”：

- 协议、载荷、报文字段的任何改动
- 底盘、云台、发射器的运动行为，包括停车、归零、失联后的表现
- 依赖电量、姿态、传感器或相机的行为

本地回环（`test_loopback.cpp` 的假机器人）只证明代码与预期报文一致，不证明机器人会那样动。

## 真机安全

- 运行前由负责人确认场地空旷，有人守在机器人旁随时断电。
- 启动前倒数 5 秒；电量不低于 30% 且没有低电告警（告警时灯光等外显行为会被覆盖，无法观测）。
- 中断运动用程序的正常退出或停止指令，不强杀进程：强杀时程序来不及发出停止和归零。
- 同一时间只有一个控制端连接。
- AppID 只留在进程内存里，不写入配置文件或环境变量；输出和记录里的 AppID 打码；不提交设备备份、序列号或自动生成的实机日志。
