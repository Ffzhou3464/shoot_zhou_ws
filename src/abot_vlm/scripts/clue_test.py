#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
"""
clue_test.py —— 不开 ROS、直接拿一张图测线索识别（调 API 用）

用法
  python3 clue_test.py                      # 用 temp2/vl_now.jpg
  python3 clue_test.py /path/to/clue.jpg    # 指定图片
  python3 clue_test.py /path/to/clue.jpg ep-20260829212233-5nwsq   # 指定模型

作用：只验证「API 能不能通 + 模型返回的 JSON 能不能解析 + 编码是否合法」，
不启动任何 ROS 节点，不发布任何话题，可以放心在车上跑。
"""
import base64
import json
import re
import sys

import openai

sys.path.insert(0, "/home/abot/shoot_zhou_ws/src/abot_vlm/scripts")
try:
    from API_KEY import YI_KEY
except Exception:
    YI_KEY = ""
try:
    from API_KEY import CLUE_KEY
except Exception:
    CLUE_KEY = ""

BASE = "https://ark.cn-beijing.volces.com/api/v3"
DEFAULT_MODEL = "ep-20260929235523-b5gmc"
DEFAULT_IMG = "/home/abot/shoot_zhou_ws/src/abot_vlm/temp2/vl_now.jpg"

PROMPT = (
    "图片分为上下两部分：上方是小学数学应用题，下方是水果照片。\n"
    "任务1：识别上方数学题并计算答案，答案必须在1~5之间；无数学题则math_ans=0。\n"
    "任务2：识别下方水果，编码规则：榴莲=6，杨桃=7，山竹=8；没有这三种水果则fruit_code=0。\n"
    "要求：只输出一行JSON，不要任何解释、换行、多余文字，格式严格如下：\n"
    '{"math_ans":数字,"fruit_code":数字}'
)

img_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_IMG
model = sys.argv[2] if len(sys.argv) > 2 else DEFAULT_MODEL
key = (CLUE_KEY or YI_KEY).strip()

print("图片:", img_path)
print("模型:", model)
print("key :", (key[:12] + "..." + key[-6:]) if key else "缺失")

with open(img_path, "rb") as f:
    b64 = base64.b64encode(f.read()).decode()

client = openai.OpenAI(api_key=key, base_url=BASE)
try:
    resp = client.chat.completions.create(
        model=model,
        messages=[{"role": "user", "content": [
            {"type": "text", "text": PROMPT},
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + b64}},
        ]}],
        timeout=40,
    )
except Exception as e:
    print("API 失败:", type(e).__name__, str(e)[:300])
    sys.exit(1)

raw = (resp.choices[0].message.content or "").strip()
print("原始回话:", raw)
m = re.search(r"\{[^{}]*\}", raw, re.S)
if not m:
    print("解析失败: 回话里没有 JSON")
    sys.exit(1)
try:
    d = json.loads(m.group(0))
except Exception as e:
    print("解析失败:", e)
    sys.exit(1)

am, fc = int(d.get("math_ans", 0)), int(d.get("fruit_code", 0))
ok = am in (1, 2, 3, 4, 5) and fc in (6, 7, 8)
print("解析结果: math_ans=%d  fruit_code=%d  ->  %s" % (am, fc, "可用" if ok else "无效(需人工核对)"))
print("靶号映射: 旋转靶=%d  移动靶=%d" % (am, fc))
print("token:", resp.usage)
