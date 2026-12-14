#!/usr/bin/env bash
# 仅本机 USB/IP 4-15 + 本车的六个 UID。默认直接启动，Ctrl+C 手动停止。
set -eu
cd "$(dirname "$(realpath "$0")")"
root=$(git rev-parse --show-toplevel)
artifacts="$root-artifacts"
station="$artifacts/2026-12-14/station"
python="$HOME/.espressif/tools/python_env/idf6.1_py3.13_env/bin/python"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
case "${1-}" in
    --stop|--estop|--park|--resume)
        read -r out < "$artifacts/持续平衡.current"
        case "$1" in
            --estop) touch "$out/STOP" ;;
            --stop) if test -f "$out/diagonal"; then touch "$out/SHUTDOWN"; else touch "$out/STOP"; fi ;;
            --park) test -f "$out/diagonal" && ! test -e "$out/state.json" || { echo '没有对角起停会话' >&2; exit 1; }
                    if ! test -f "$out/PARKED"; then touch "$out/PARK"; fi ;;
            --resume) test -f "$out/PARKED" && ! test -e "$out/state.json" || { echo '未处于停车待命状态' >&2; exit 1; }
                      touch "$out/RESUME" ;;
        esac
        exit 0 ;;
    --stroke)
        read -r out < "$artifacts/持续平衡.current"
        if test -f "$out/PARKED"; then echo '当前已停车，先运行启动平衡.sh' >&2; exit 1; fi
        shift
        exec "$python" -Bu stroke.py "$out" "$@" ;;
    --vmc)
        mode=--live-vmc
        export VMC_VIDEO_PYTHON="${VMC_VIDEO_PYTHON:-$HOME/projects/ok-wuthering-waves/.venv/bin/python}" ;;
    --check)
        test -S "$XDG_RUNTIME_DIR/wheel-4-15"
        test -r "$station/ch.py" && test -r "$station/link.py" || exit 1
        "$python" -B -c 'import esptool, stand_runner as s
assert b"RECOVER\0" in s.RECOVER.read_bytes()
image=s.MANUAL.read_bytes()
assert b"STAND_MANUAL_REAR\0" in image and b"STAND_ONCE\0" not in image
print("持续版 RAM 镜像和本机依赖已就绪，未连接设备")'
        exit 0 ;;
    ''|--diagonal)
        mode=--diagonal
        export VMC_VIDEO_PYTHON="${VMC_VIDEO_PYTHON:-$HOME/projects/ok-wuthering-waves/.venv/bin/python}" ;;
    --wheels-only) mode=--wheels-only ;;
    --lock) mode=--continuous ;;
    *) echo "用法：$0 [--wheels-only|--lock|--vmc|--stroke 毫米...|--check|--park|--resume|--stop|--estop]" >&2; exit 2 ;;
esac
exec 9>"$XDG_RUNTIME_DIR/stand.lock"
if ! flock -n 9; then
    if [[ "$mode" == --diagonal ]]; then exec ./启动平衡.sh --resume; fi
    echo "已有平衡会话正在运行" >&2
    exit 1
fi
out="$artifacts/持续平衡/$(date +%Y%m%d-%H%M%S)"
printf '%s\n' "$out" > "$artifacts/持续平衡.current"
exec "$python" -B -u stand_runner.py --station "$station" --video-python "${VMC_VIDEO_PYTHON:-$python}" "$mode" "$out"
