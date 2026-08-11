#!/usr/bin/env bash

# 将项目源码镜像同步到 Jetson，并在目标设备上执行干净的原生构建。
set -Eeuo pipefail

readonly SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
readonly PROJECT_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd -P)"
readonly REMOTE="ubuntu@10.23.0.78"
readonly REMOTE_DIR="~/zyj_ws/arm_motor_cpp/"
readonly CONTROL_SOCKET="/tmp/arm-motor-sync-${UID}-$$.sock"

usage() {
    cat <<'EOF'
用法：
  ./tools/sync_to_jetson.sh            同步并在 Jetson 上编译
  ./tools/sync_to_jetson.sh --dry-run  仅显示将发生的变更
  ./tools/sync_to_jetson.sh --sync-only 仅同步，不编译
  ./tools/sync_to_jetson.sh --help     显示帮助

注意：正式同步会删除目标目录中本地不存在的文件以及所有编译产物，
随后在 build-orin 中重新配置、编译并运行测试。
EOF
}

dry_run=0
build_remote=1
case "${1:-}" in
    "") ;;
    --dry-run) dry_run=1 ;;
    --sync-only) build_remote=0 ;;
    --help|-h)
        usage
        exit 0
        ;;
    *)
        printf '错误：未知参数：%s\n\n' "$1" >&2
        usage >&2
        exit 2
        ;;
esac

if (($# > 1)); then
    printf '错误：参数过多。\n\n' >&2
    usage >&2
    exit 2
fi

ssh_options=(
    -o StrictHostKeyChecking=accept-new
    -o ControlMaster=auto
    -o ControlPersist=60
    -o "ControlPath=${CONTROL_SOCKET}"
)

close_control_connection() {
    ssh "${ssh_options[@]}" -O exit "${REMOTE}" >/dev/null 2>&1 || true
}
trap close_control_connection EXIT

# rsync 的 -e 参数需要单个命令字符串。ControlPath 由本脚本生成，不含空白字符。
rsync_ssh="ssh -o StrictHostKeyChecking=accept-new -o ControlMaster=auto -o ControlPersist=60 -o ControlPath=${CONTROL_SOCKET}"

if ! command -v rsync >/dev/null 2>&1; then
    printf '错误：未找到 rsync，请先安装。\n' >&2
    exit 127
fi

rsync_options=(
    --archive
    --itemize-changes
    --human-readable
    --delete
    --delete-excluded
    --mkpath
    '--exclude=/.git/'
    '--exclude=/build*/'
    '--exclude=/cmake-build-*/'
    '--exclude=CMakeFiles/'
    '--exclude=CMakeCache.txt'
    '--exclude=cmake_install.cmake'
    '--exclude=CTestTestfile.cmake'
    --exclude='*.o'
    --exclude='*.obj'
    --exclude='*.a'
    --exclude='*.so'
    --exclude='*.so.*'
    --exclude='*.out'
    --exclude='*.d'
    --exclude='*.gcda'
    --exclude='*.gcno'
    '--exclude=compile_commands.json'
)

if ((dry_run)); then
    rsync_options+=(--dry-run)
    printf '正在预检：%s/ -> %s:%s\n' "${PROJECT_DIR}" "${REMOTE}" "${REMOTE_DIR}"
else
    printf '正在同步：%s/ -> %s:%s\n' "${PROJECT_DIR}" "${REMOTE}" "${REMOTE_DIR}"
fi

rsync "${rsync_options[@]}" \
    -e "${rsync_ssh}" \
    "${PROJECT_DIR}/" "${REMOTE}:${REMOTE_DIR}"

if ((dry_run)); then
    printf '预检完成，未修改远端文件。\n'
    exit 0
fi

printf '同步完成。\n'
if ((!build_remote)); then
    exit 0
fi

printf '正在 Jetson 上配置、编译并测试 build-orin...\n'
ssh "${ssh_options[@]}" "${REMOTE}" bash -s <<'REMOTE_BUILD'
set -Eeuo pipefail
cd ~/zyj_ws/arm_motor_cpp
cmake -S . -B build-orin \
    -DCMAKE_BUILD_TYPE=Release \
    -DARM_MOTOR_BUILD_EXAMPLES=ON \
    -DARM_MOTOR_BUILD_TESTS=ON
cmake --build build-orin --parallel "$(nproc)"
ctest --test-dir build-orin --output-on-failure
REMOTE_BUILD
printf 'Jetson 编译和测试完成。\n'
