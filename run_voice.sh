#!/bin/bash
# T800 语音联调：喊「小白」或「小白小白」唤醒，自动保存当次录音。
# 密钥从 ~/.dashscope_key 读取，不出现在进程命令行里。
set -u

cd /home/ubuntu

# 确保从 systemd / 网页控制台非交互启动时也能连上本机 PulseAudio
: "${XDG_RUNTIME_DIR:=/run/user/$(id -u)}"
: "${PULSE_SERVER:=unix:${XDG_RUNTIME_DIR}/pulse/native}"
export XDG_RUNTIME_DIR PULSE_SERVER

if [ ! -r "$HOME/.dashscope_key" ]; then
  echo "缺少密钥文件 $HOME/.dashscope_key" >&2
  exit 1
fi
export DASHSCOPE_API_KEY="$(cat "$HOME/.dashscope_key")"

# 可选加载 Zenative Agent 环境变量（6 个 ZENATIVE_* 字段，权限建议 600，不入 git）。
# 文件不存在时自动降级为纯百炼模式。
if [ -r "$HOME/.zenative_env" ]; then
  set -a
  # shellcheck disable=SC1090
  . "$HOME/.zenative_env"
  set +a
fi

# 扬声器拉满：T800 的 USB DAC 硬件满格 56 只有 -8dB，PulseAudio 设 150%(+10.5dB) 补足音量。
amixer -c 0 sset 'PCM' 100% unmute >/dev/null 2>&1
pactl set-sink-mute @DEFAULT_SINK@ 0 2>/dev/null
pactl set-sink-volume @DEFAULT_SINK@ 200% 2>/dev/null

# 麦克风拉到 153%。出厂只有 33%(-28.6dB)，等于把声音压掉约 27 倍，
# 不拉满就必须贴着机器人说话。实测 ch3 说话峰值：
#   100% -> 4545，153% -> 4545 附近，250% -> 32015（已顶满量程，出现削顶失真）
# 所以 153% 是"够响且不失真"的取值，不要再往上调。
# PulseAudio 重启会回落到 33%，所以每次都设。
MIC=alsa_input.usb-XF_AIUI-USB-MC_000000MCB_1.2.2-00.multichannel-input
pactl set-source-volume "$MIC" 153% 2>/dev/null
pactl set-default-source "$MIC" 2>/dev/null

echo "麦克风：$(pactl get-source-volume "$MIC" 2>/dev/null | head -1 | sed 's/.*: //')"
echo "扬声器：$(pactl get-sink-volume @DEFAULT_SINK@ 2>/dev/null | head -1 | sed 's/.*: //')"

exec python3 -u t800_voice.py \
  --wake-model-dir /home/ubuntu/.local/share/t800-wake/model \
  --shared-endpoint \
  --no-barge-in \
  "$@"

