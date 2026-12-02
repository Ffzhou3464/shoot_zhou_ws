# Fruit classifier head fine-tuning

From the workspace root, with `onnx`, `onnxruntime`, `scipy`, OpenCV and
Poppler (`pdftoppm`, `pdfimages`) available:

```bash
python3 ros2_ws/src/shoot_vision_ros2/training/train_fruit_head.py \
  --pdf '/home/sun/文档/2026-AIC任务挑战识别模型图像(1).pdf' \
  --base-model src/abot_vlm/models/fruit_cls.onnx \
  --output ros2_ws/src/shoot_vision_ros2/models/fruit_cls.onnx \
  --workspace "$PWD" \
  --durian-camera ros2_ws/src/shoot_vision_ros2/training/samples/durian_camera_1.png \
  --durian-camera ros2_ws/src/shoot_vision_ros2/training/samples/durian_camera_2.png \
  --other-camera ros2_ws/src/shoot_vision_ros2/training/samples/incomplete_board.png
```

The original ONNX feature extractor remains frozen; only its four-class head
is fitted. Labels 0, 1, 2 map to target IDs 6, 7, 8; label 3 is other.
The official PDF contains only three distinct fruit photographs for these
classes. Augmented views and the supplied camera frames do not constitute an
independent generalization test. The incomplete board is a negative example.
