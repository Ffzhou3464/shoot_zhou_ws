#!/usr/bin/env python3
"""Fine-tune the existing ONNX classifier head on the supplied AIC images.

The three source photos recur throughout the PDF; augmented-image accuracy is
not evidence of performance on independent photos.
"""
import argparse
import copy
import subprocess
import tempfile
from pathlib import Path

import cv2
import numpy as np
import onnx
import onnxruntime as ort
from onnx import helper, numpy_helper
from scipy.optimize import minimize

MEAN = np.array([.485, .456, .406], np.float32)
STD = np.array([.229, .224, .225], np.float32)
FEATURE = '/classifier/classifier.1/HardSwish_output_0'


def preprocess(image):
    image = cv2.resize(cv2.cvtColor(image, cv2.COLOR_BGR2RGB), (224, 224))
    return ((image.astype(np.float32) / 255 - MEAN) / STD).transpose(2, 0, 1)[None]


def augment(image, rng):
    h, w = image.shape[:2]
    margin = rng.uniform(0, .15)
    x, y = int(w * margin * rng.random()), int(h * margin * rng.random())
    crop = image[y:max(y + 2, h - int(h * margin * rng.random())),
                 x:max(x + 2, w - int(w * margin * rng.random()))]
    crop = cv2.resize(crop, (320, 320))
    pts = np.float32([[0, 0], [319, 0], [319, 319], [0, 319]])
    warped = pts + rng.uniform(-25, 25, (4, 2)).astype(np.float32)
    crop = cv2.warpPerspective(crop, cv2.getPerspectiveTransform(pts, warped), (320, 320), borderValue=(245,245,245))
    matrix = cv2.getRotationMatrix2D((160, 160), float(rng.uniform(-17, 17)), float(rng.uniform(.85, 1.08)))
    crop = cv2.warpAffine(crop, matrix, (320, 320), borderValue=(245,245,245))
    crop = np.clip(crop.astype(np.float32) * rng.uniform(.72, 1.25) + rng.uniform(-20, 20), 0, 255).astype(np.uint8)
    if rng.random() < .25:
        crop = cv2.GaussianBlur(crop, (3, 3), rng.uniform(.1, 1.0))
    return crop


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pdf', required=True)
    ap.add_argument('--base-model', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--workspace', required=True)
    ap.add_argument('--durian-camera', action='append', default=[])
    ap.add_argument('--other-camera', action='append', default=[])
    args = ap.parse_args()
    root = Path(args.workspace)
    rng = np.random.default_rng(20261201)
    model = onnx.load(args.base_model)
    feature_model = copy.deepcopy(model)
    feature_model.graph.output.clear()
    feature_model.graph.output.append(helper.make_tensor_value_info(FEATURE, onnx.TensorProto.FLOAT, [1, 1024]))
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    session = ort.InferenceSession(feature_model.SerializeToString(), opts, providers=['CPUExecutionProvider'])
    samples, labels = [], []
    with tempfile.TemporaryDirectory(prefix='shoot_fruit_') as tmp:
        source = []
        for page in (1, 6, 11):
            stem = str(Path(tmp) / ('page' + str(page)))
            subprocess.run(['pdftoppm','-f',str(page),'-l',str(page),'-png','-r','110','-singlefile',args.pdf,stem], check=True, stdout=subprocess.DEVNULL)
            subprocess.run(['pdfimages','-f',str(page),'-l',str(page),'-png',args.pdf,stem + '_image'], check=True, stdout=subprocess.DEVNULL)
            page_im = cv2.imread(stem + '.png')
            photo_files = sorted(Path(tmp).glob('page' + str(page) + '_image-*.png'))
            if page_im is None or not photo_files:
                raise RuntimeError('Unable to extract official page {}'.format(page))
            fruit = cv2.imread(str(photo_files[0]))
            h, w = page_im.shape[:2]
            trimmed = page_im[int(.07*h):int(.80*h), int(.12*w):int(.88*w)]
            source.append([fruit, trimmed, page_im])
        for camera_path in args.durian_camera:
            image = cv2.imread(camera_path)
            if image is None:
                raise FileNotFoundError(camera_path)
            source[0].append(image)
        other_files = sorted((root / 'src' / 'abot_find' / 'object').glob('*.png'))[:60]
        other = [cv2.imread(str(path)) for path in other_files]
        other = [image for image in other if image is not None]
        if not other:
            raise RuntimeError('No available other-class images')
        for label, images in enumerate(source):
            for image in images:
                samples.append(preprocess(image)); labels.append(label)
            for i in range(150):
                samples.append(preprocess(augment(images[i % len(images)], rng))); labels.append(label)
        for i in range(150):
            samples.append(preprocess(augment(other[i % len(other)], rng))); labels.append(3)
        for camera_path in args.other_camera:
            image = cv2.imread(camera_path)
            if image is None:
                raise FileNotFoundError(camera_path)
            samples.append(preprocess(image)); labels.append(3)
            for _ in range(75):
                samples.append(preprocess(augment(image, rng))); labels.append(3)
    features = np.vstack([session.run([FEATURE], {'input': image})[0] for image in samples]).astype(np.float64)
    targets = np.array(labels)
    scale = np.maximum(features.std(axis=0), .1)
    x = np.hstack([features / scale, np.ones((len(features), 1))])
    expected = np.eye(4)[targets]
    def objective(flat):
        weights = flat.reshape(x.shape[1], 4)
        logits = x @ weights
        logits -= logits.max(axis=1, keepdims=True)
        probs = np.exp(logits); probs /= probs.sum(axis=1, keepdims=True)
        loss = -np.log(np.maximum(probs[np.arange(len(x)), targets], 1e-12)).mean() + 0.0003 * np.sum(weights[:-1] ** 2)
        grad = x.T @ (probs - expected) / len(x)
        grad[:-1] += 0.0006 * weights[:-1]
        return loss, grad.ravel()
    result = minimize(objective, np.zeros(x.shape[1] * 4), jac=True, method='L-BFGS-B', options={'maxiter': 250})
    print('samples',len(x),'optimization',result.message,flush=True)
    fitted = result.x.reshape(x.shape[1], 4)
    weight = (fitted[:-1] / scale[:, None]).T.astype(np.float32)
    bias = fitted[-1].astype(np.float32)
    for i, tensor in enumerate(model.graph.initializer):
        if tensor.name == 'classifier.3.weight': model.graph.initializer[i].CopyFrom(numpy_helper.from_array(weight, tensor.name))
        if tensor.name == 'classifier.3.bias': model.graph.initializer[i].CopyFrom(numpy_helper.from_array(bias, tensor.name))
    onnx.checker.check_model(model)
    dest = Path(args.output); dest.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, dest)
    print('saved',dest,flush=True)

if __name__ == '__main__': main()
