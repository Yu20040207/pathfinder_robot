#!/usr/bin/env bash
# 唯一的构建入口（2026-11-29 加，因为踩了两次坑）
#
# 为什么要包一层：
#  1) **必须在 `ros2_ws/` 里 build**。在仓库根跑 `colcon` 会按 cwd 另建一套平行的
#     `build/ install/ log/`，而那套没有依赖包的 `package.sh` → 直接
#     `Failed to find .../share/<pkg>/package.sh`（2026-11-29 15:11 踩过）。
#  2) **必须带 `--symlink-install`**。不带的话 `install/fwr_bringup/share/.../launch`
#     会变成**真实拷贝**，launch 里靠 `__file__` 反推仓库根的老写法算错 →
#     `tf_gate_activate.py` 路径为空 → `python3 ''` 秒崩 → collision_monitor 永远
#     unconfigured → 手机端一直「等待安全链」（2026-11-29 14:41 踩过）。
#     （`_repo_root()` 现在已改成向上搜索，两种安装都活，但请仍然用 symlink-install，
#      这样改 launch/config/python 不需要再手工拷到 install。）
#
# 用法：
#   scripts/build.sh                                  # 全量
#   scripts/build.sh --packages-select fwr_bringup    # 只编一个
#   scripts/build.sh --packages-up-to fwr_bringup     # 编依赖链
# ⚠️ 不能用 `set -u`：`/opt/ros/humble/setup.bash` 里有未定义变量
#   （`AMENT_TRACE_SETUP_FILES` 等），一开 nounset 就在这里炸
#   （2026-11-29 首次跑本脚本就踩到，构建根本没开始、却像"构建失败"）。
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -d "$ROOT/ros2_ws/src" ]]; then
  echo "找不到 $ROOT/ros2_ws/src，你是不是把脚本挪走了？" >&2
  exit 1
fi

cd "$ROOT/ros2_ws"

# 防呆：仓库根若残留平行工作区（老手误操作留下的），提醒一句，不自动删
for d in build install log; do
  if [[ -d "$ROOT/$d" && -f "$ROOT/$d/.colcon_install_layout" ]]; then
    echo "⚠️ 仓库根还残留一套 colcon 工作区（$ROOT/$d），它和 ros2_ws 里的无关。" >&2
  fi
done

# shellcheck disable=SC1091
set +u
source /opt/ros/humble/setup.bash
set -u

echo "== 构建目录: $PWD（必须带 --symlink-install）=="
exec colcon build --symlink-install "$@"
