#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Train and verify the four-class fruit model used by clue_identify.py."""

import argparse
import copy
import json
import random
import time
from pathlib import Path

import cv2
import numpy as np
import onnx
import onnxruntime as ort
import torch
from PIL import Image
from torch import nn
from torch.utils.data import DataLoader
from torchvision import datasets, transforms
from torchvision.models import MobileNet_V3_Small_Weights, mobilenet_v3_small


CLASS_NAMES = ("0_durian", "1_starfruit", "2_mangosteen", "3_other")
IMAGENET_MEAN = (0.485, 0.456, 0.406)
IMAGENET_STD = (0.229, 0.224, 0.225)


class ColorTemperature:
    def __call__(self, image):
        array = np.asarray(image, dtype=np.float32).copy()
        array[:, :, 0] *= random.uniform(0.82, 1.18)
        array[:, :, 2] *= random.uniform(0.82, 1.18)
        return Image.fromarray(np.clip(array, 0, 255).astype(np.uint8))


class ProductionPreprocess:
    """Match clue_identify.py: RGB, OpenCV linear resize, ImageNet normalization."""

    def __call__(self, image):
        rgb = np.asarray(image.convert("RGB"))
        rgb = cv2.resize(rgb, (224, 224), interpolation=cv2.INTER_LINEAR)
        tensor = rgb.astype(np.float32) / 255.0
        tensor = (tensor - np.asarray(IMAGENET_MEAN, dtype=np.float32))
        tensor = tensor / np.asarray(IMAGENET_STD, dtype=np.float32)
        return torch.from_numpy(np.transpose(tensor, (2, 0, 1)).copy())


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset-root", required=True,
                        help="Folder containing train/ and val/ class directories")
    parser.add_argument("--model-out", default=str(
        Path(__file__).resolve().parents[1] / "models" / "fruit_cls.onnx"))
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch-size", type=int, default=16)
    parser.add_argument("--patience", type=int, default=10)
    parser.add_argument("--target-accuracy", type=float, default=0.90)
    parser.add_argument("--fruit-conf-thresh", type=float, default=0.70)
    parser.add_argument("--seed", type=int, default=20261130)
    return parser.parse_args()


def set_seed(seed):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def make_transforms():
    train_transform = transforms.Compose([
        transforms.RandomResizedCrop(224, scale=(0.72, 1.0)),
        transforms.RandomHorizontalFlip(),
        transforms.RandomRotation(28),
        transforms.RandomApply([
            transforms.ColorJitter(brightness=0.28, contrast=0.25,
                                   saturation=0.28, hue=0.035)
        ], p=0.75),
        transforms.RandomApply([ColorTemperature()], p=0.55),
        transforms.RandomApply([
            transforms.GaussianBlur(kernel_size=3, sigma=(0.1, 1.2))
        ], p=0.25),
        transforms.ToTensor(),
        transforms.Normalize(IMAGENET_MEAN, IMAGENET_STD),
    ])
    val_transform = ProductionPreprocess()
    return train_transform, val_transform


def evaluate(model, loader, device, criterion):
    model.eval()
    total_loss = 0.0
    total = 0
    correct = 0
    class_total = [0] * len(CLASS_NAMES)
    class_correct = [0] * len(CLASS_NAMES)
    with torch.inference_mode():
        for images, labels in loader:
            images = images.to(device)
            labels = labels.to(device)
            logits = model(images)
            total_loss += criterion(logits, labels).item() * labels.size(0)
            predictions = logits.argmax(dim=1)
            total += labels.size(0)
            correct += (predictions == labels).sum().item()
            for label, prediction in zip(labels.cpu().tolist(), predictions.cpu().tolist()):
                class_total[label] += 1
                class_correct[label] += int(label == prediction)
    per_class = {
        name: (class_correct[index] / class_total[index] if class_total[index] else 0.0)
        for index, name in enumerate(CLASS_NAMES)
    }
    return total_loss / max(total, 1), correct / max(total, 1), per_class


def train(args):
    set_seed(args.seed)
    torch.set_num_threads(min(torch.get_num_threads(), 8))
    root = Path(args.dataset_root).expanduser().resolve()
    train_transform, val_transform = make_transforms()
    train_set = datasets.ImageFolder(str(root / "train"), transform=train_transform)
    val_set = datasets.ImageFolder(str(root / "val"), transform=val_transform)
    if tuple(train_set.classes) != CLASS_NAMES or tuple(val_set.classes) != CLASS_NAMES:
        raise ValueError("Dataset class folders must be exactly: " + ", ".join(CLASS_NAMES))
    if len(train_set) < 4 or len(val_set) < 4:
        raise ValueError("Train and validation splits must contain all four classes")
    for name in CLASS_NAMES:
        if not any(label == train_set.class_to_idx[name] for _, label in train_set.samples):
            raise ValueError("No training images in " + name)
        if not any(label == val_set.class_to_idx[name] for _, label in val_set.samples):
            raise ValueError("No validation images in " + name)

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    loader_generator = torch.Generator().manual_seed(args.seed)
    train_loader = DataLoader(
        train_set, batch_size=args.batch_size, shuffle=True, num_workers=0,
        generator=loader_generator)
    val_loader = DataLoader(
        val_set, batch_size=args.batch_size, shuffle=False, num_workers=0)
    print("device:", device)
    print("train:", len(train_set), "validation:", len(val_set))
    print("classes:", json.dumps(train_set.class_to_idx, ensure_ascii=False))

    weights = MobileNet_V3_Small_Weights.DEFAULT
    model = mobilenet_v3_small(weights=weights)
    model.classifier[-1] = nn.Linear(model.classifier[-1].in_features, len(CLASS_NAMES))
    model.to(device)

    criterion = nn.CrossEntropyLoss()
    optimizer = torch.optim.AdamW([
        {"params": model.features.parameters(), "lr": 1.0e-4},
        {"params": model.classifier.parameters(), "lr": 8.0e-4},
    ], weight_decay=1.0e-4)
    scheduler = torch.optim.lr_scheduler.ReduceLROnPlateau(
        optimizer, mode="max", factor=0.5, patience=3, min_lr=1.0e-6)
    best_accuracy = -1.0
    best_state = None
    stale_epochs = 0

    for epoch in range(1, args.epochs + 1):
        model.train()
        running_loss = 0.0
        running_correct = 0
        seen = 0
        for images, labels in train_loader:
            images = images.to(device)
            labels = labels.to(device)
            optimizer.zero_grad(set_to_none=True)
            logits = model(images)
            loss = criterion(logits, labels)
            loss.backward()
            optimizer.step()
            running_loss += loss.item() * labels.size(0)
            running_correct += (logits.argmax(dim=1) == labels).sum().item()
            seen += labels.size(0)

        val_loss, val_accuracy, per_class = evaluate(model, val_loader, device, criterion)
        scheduler.step(val_accuracy)
        print("epoch {}/{} train_loss={:.4f} train_acc={:.3f} val_loss={:.4f} val_acc={:.3f} per_class={}".format(
            epoch, args.epochs, running_loss / max(seen, 1),
            running_correct / max(seen, 1), val_loss, val_accuracy,
            json.dumps(per_class, ensure_ascii=False, sort_keys=True)))
        if val_accuracy > best_accuracy:
            best_accuracy = val_accuracy
            best_state = copy.deepcopy(model.state_dict())
            stale_epochs = 0
        else:
            stale_epochs += 1
        if best_accuracy >= args.target_accuracy:
            print("target validation accuracy reached")
            break
        if stale_epochs >= args.patience:
            print("early stopping: validation accuracy stopped improving")
            break

    if best_state is None:
        raise RuntimeError("Training did not produce a model")
    model.load_state_dict(best_state)
    model.eval()
    model_out = Path(args.model_out).expanduser().resolve()
    model_out.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.zeros(1, 3, 224, 224, dtype=torch.float32, device=device)
    torch.onnx.export(
        model, dummy, str(model_out), input_names=["input"],
        output_names=["logits"], opset_version=17,
        do_constant_folding=True, dynamo=False)
    onnx.checker.check_model(onnx.load(str(model_out)))
    print("exported:", model_out)
    print("onnx input:", onnx.load(str(model_out)).graph.input[0].name,
          [d.dim_value for d in onnx.load(str(model_out)).graph.input[0].type.tensor_type.shape.dim])

    session = ort.InferenceSession(str(model_out), providers=["CPUExecutionProvider"])
    sample = np.zeros((1, 3, 224, 224), dtype=np.float32)
    for _ in range(3):
        session.run(None, {"input": sample})
    inference_ms = []
    correct = 0
    total = 0
    onnx_class_correct = [0] * len(CLASS_NAMES)
    confidence_sums = [0.0] * len(CLASS_NAMES)
    class_counts = [0] * len(CLASS_NAMES)
    confusion = np.zeros((len(CLASS_NAMES), len(CLASS_NAMES)), dtype=np.int64)
    top_confidences = []
    accepted_count = 0
    accepted_correct = 0
    for image_path, target in val_set.samples:
        with Image.open(image_path) as image:
            tensor = val_transform(image.convert("RGB")).numpy()[np.newaxis, ...]
        start = time.perf_counter()
        logits = session.run(None, {"input": tensor})[0][0]
        inference_ms.append((time.perf_counter() - start) * 1000.0)
        logits = logits - np.max(logits)
        probabilities = np.exp(logits) / np.sum(np.exp(logits))
        prediction = int(np.argmax(probabilities))
        top_confidence = float(probabilities[prediction])
        top_confidences.append(top_confidence)
        confidence_sums[target] += float(probabilities[target])
        class_counts[target] += 1
        is_correct = int(prediction == target)
        confusion[target, prediction] += 1
        onnx_class_correct[target] += is_correct
        correct += is_correct
        if top_confidence >= args.fruit_conf_thresh:
            accepted_count += 1
            accepted_correct += is_correct
        total += 1
    onnx_accuracy = correct / max(total, 1)
    report = {
        "model": str(model_out),
        "classes": {str(index): name for index, name in enumerate(CLASS_NAMES)},
        "validation_images": total,
        "onnx_accuracy": onnx_accuracy,
        "confidence_threshold": args.fruit_conf_thresh,
        "accepted_by_confidence": accepted_count,
        "accepted_accuracy": accepted_correct / max(accepted_count, 1),
        "mean_top_softmax_confidence": float(np.mean(top_confidences)),
        "min_top_softmax_confidence": float(np.min(top_confidences)),
        "confusion_rows_true_cols_pred": confusion.tolist(),
        "per_class_accuracy": {
            name: onnx_class_correct[index] / max(class_counts[index], 1)
            for index, name in enumerate(CLASS_NAMES)
        },
        "validation_images_per_class": {
            name: class_counts[index] for index, name in enumerate(CLASS_NAMES)
        },
        "mean_single_image_cpu_ms": float(np.mean(inference_ms)),
        "median_single_image_cpu_ms": float(np.median(inference_ms)),
        "mean_true_class_softmax": {
            name: confidence_sums[index] / max(class_counts[index], 1)
            for index, name in enumerate(CLASS_NAMES)
        },
    }
    print("ONNX validation:", json.dumps(report, ensure_ascii=False, indent=2))
    if onnx_accuracy < args.target_accuracy:
        raise SystemExit("ONNX validation accuracy {:.3f} is below target {:.3f}".format(
            onnx_accuracy, args.target_accuracy))


if __name__ == "__main__":
    train(parse_args())
