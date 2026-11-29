#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
trial="${VOICE_RVV_RUNTIME_DIR:-/home/laijinxuan/k1-rvv-voice-20261128.hEGCu0}"
source /opt/ros/humble/setup.bash
source "$here/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1
port="${VOICE_CHAT_PORT:-18094}"
if [[ "${1:-}" == --show-args ]]; then
    exec ros2 launch jetarm_bringup voice.launch.py --show-args
fi
log_dir="${VOICE_CHAT_LOG_DIR:-$HOME/.cache/k1-voice}"
mkdir -p -- "$log_dir"
LD_LIBRARY_PATH="$trial/runtime-ON:$trial/build-OFF/bin" taskset -c 0-3 "$trial/build-OFF/bin/llama-server" -m "$HOME/local-llm-VipZIN/Qwen2.5-0.5B-Instruct-Q4_0.gguf" --host 127.0.0.1 --port "$port" --alias candidate-qwen -t 4 -tb 4 -c 1024 -np 1 --no-webui >"$log_dir/chat-server.log" 2>&1 &
server=$!
trap 'kill "$server" 2>/dev/null || true; wait "$server" 2>/dev/null || true' EXIT
for attempt in {1..75}; do
    kill -0 "$server"
    if curl -fsS --max-time 1 "http://127.0.0.1:$port/health" >/dev/null 2>&1; then
        ros2 launch jetarm_bringup voice.launch.py chat_port:="$port" "$@"
        exit
    fi
    sleep 1
done
exit 1
