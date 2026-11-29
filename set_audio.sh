#!/bin/bash
# 小车语音识别音频配置脚本
# 用法: chmod +x setup_audio.sh && ./setup_audio.sh

set -e

echo "=== 小车语音识别音频配置 ==="

# 1. 设置录音增益
echo "[1/4] 设置录音增益..."
amixer -c 0 sset Capture 70%
amixer -c 0 sset 'Mic Boost' 2
echo "  Capture: 70% / Mic Boost: 2"

# 2. 卸载已有的降噪模块 (避免重复)
echo "[2/4] 清理旧降噪模块..."
for mod in $(pactl list modules short | grep module-echo-cancel | awk '{print $1}'); do
    pactl unload-module "$mod" 2>/dev/null
    echo "  已卸载模块 $mod"
done

# 3. 加载降噪模块
echo "[3/4] 加载 WebRTC 降噪模块..."
SRC=$(pactl info | grep "默认信源" | awk '{print $3}')
if [ -z "$SRC" ]; then
    SRC="alsa_input.pci-0000_00_1f.3.analog-stereo"
fi
pactl load-module module-echo-cancel \
    use_master_format=1 \
    aec_method=webrtc \
    source_name=denoised_mic \
    source_master="$SRC"
echo "  降噪源: denoised_mic (master: $SRC)"

# 4. 设为默认输入
echo "[4/4] 设为默认输入源..."
pactl set-default-source denoised_mic
pactl info | grep "默认信源"

echo "=== 配置完成 ==="

