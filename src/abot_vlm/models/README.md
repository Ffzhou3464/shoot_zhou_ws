# 本地水果分类模型

`fruit_cls.onnx` 是 MobileNetV3-Small 四分类模型，输入为 ImageNet 归一化后的 RGB `float32` 张量 `[1, 3, 224, 224]`，输出为 `[1, 4]` logits。推理前对 logits 做 softmax，类别顺序固定为：

| 索引 | 类别 | 线索编号 |
| --- | --- | --- |
| 0 | 榴莲 | 6 |
| 1 | 杨桃 | 7 |
| 2 | 山竹 | 8 |
| 3 | 其他 | 0（交由视觉模型兜底） |

机器人运行环境安装推理依赖：

```bash
pip install rapidocr_onnxruntime onnxruntime
```

训练依赖为 `torch`、`torchvision`、`onnx`、`onnxruntime`、`numpy`、`Pillow` 和 `opencv-python`。训练数据目录应含 `train/` 与 `val/`，各自包含 `0_durian/`、`1_starfruit/`、`2_mangosteen/`、`3_other/` 子目录。使用工作区外的数据集训练并导出：

```powershell
$dataset = Join-Path $env:LOCALAPPDATA 'fruit_dataset'
python '.\src\abot_vlm\scripts\train_fruit_onnx.py' --dataset-root $dataset
```

训练脚本使用 MobileNetV3-Small ImageNet 预训练权重，并对训练图像做随机旋转、亮度/色彩/色温变化及模糊增强。导出后脚本会检查 ONNX 图、对每类验证图片逐张进行 CPU 推理，并报告准确率、softmax 置信度与单张耗时；验证准确率低于 90% 时以失败状态退出。

## 训练图片来源

本地训练集在工作区外的 `C:\Users\sunny\AppData\Local\fruit_dataset` 临时收集和划分，没有随仓库提交。杨桃、山竹和“其他”图片取自 [Fruits-360](https://github.com/fruits-360/fruits-360-100x100)，其数据集许可为 [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)。榴莲图片取自 [Wikimedia Commons 的 Durian 分类](https://commons.wikimedia.org/wiki/Category:Durian)，仅选择页面标注为 CC BY、CC BY-SA、CC0 或公有领域的图片；外部数据目录内的 `source_manifest.csv` 记录了逐图来源、许可和校验值。

Fruits-360 使用白色背景、旋转拍摄的水果图像，因此其验证指标仅代表本次留出集；部署到赛场前还应使用实际相机、题板和光照条件检查误识率，并根据实拍样本补充训练数据。

本次导出验证集含 48 张图片（每类 12 张）：ONNX Runtime CPU 总准确率为 91.7%（44/48），各类准确率依次为榴莲 91.7%、杨桃 83.3%、山竹 100%、其他 91.7%。最高类别 softmax 达到 0.70 的 30 张图片全部正确；其余 18 张低置信度图会回退到视觉模型。ONNX 单张 CPU 推理约 3.0 ms（RTX 5060 Laptop 主机）。
