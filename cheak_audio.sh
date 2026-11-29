#!/bin/bash
# 小车语音识别音频配置验证脚本

check_pass=0
check_fail=0

check() {
    local label="$1"
    local expected="$2"
    local actual="$3"
    if [ "$actual" = "$expected" ]; then
        echo "  [OK] $label: $actual"
        check_pass=$((check_pass + 1))
    else
        echo "  [FAIL] $label: 当前=$actual, 期望=$expected"
        check_fail=$((check_fail + 1))
    fi
}

echo "=== 录音增益 ==="
cap_l=$(amixer -c 0 sget Capture | grep "Front Left:" | grep -oP '\d+%')
cap_r=$(amixer -c 0 sget Capture | grep "Front Right:" | grep -oP '\d+%')
check "Capture Left"  "71%" "$cap_l"
check "Capture Right" "71%" "$cap_r"

echo ""
echo "=== Mic Boost ==="
boost_l=$(amixer -c 0 sget 'Mic Boost' | grep "Front Left:" | grep -oP '\d+%')
boost_r=$(amixer -c 0 sget 'Mic Boost' | grep "Front Right:" | grep -oP '\d+%')
check "Mic Boost Left"  "67%" "$boost_l"
check "Mic Boost Right" "67%" "$boost_r"

echo ""
echo "=== 降噪模块 ==="
mod_count=$(pactl list modules short | grep -c echo-cancel)
if [ "$mod_count" -eq 1 ]; then
    echo "  [OK] 降噪模块数量: 1"
    check_pass=$((check_pass + 1))
else
    echo "  [FAIL] 降噪模块数量: $mod_count, 期望: 1"
    check_fail=$((check_fail + 1))
fi

echo ""
echo "=== 降噪源 ==="
src_count=$(pactl list sources short | grep -c denoised)
if [ "$src_count" -ge 1 ]; then
    echo "  [OK] 降噪源 denoised_mic 存在"
    check_pass=$((check_pass + 1))
else
    echo "  [FAIL] 降噪源 denoised_mic 不存在"
    check_fail=$((check_fail + 1))
fi

echo ""
echo "=== 默认信源 ==="
def_src=$(pactl info | grep "默认信源" | awk '{print $3}')
check "默认信源" "denoised_mic" "$def_src"

echo ""
echo "=== 结果: $check_pass 通过 / $check_fail 失败 ==="
[ "$check_fail" -eq 0 ] && echo "配置正常" || echo "配置异常，请执行 setup_audio.sh"

