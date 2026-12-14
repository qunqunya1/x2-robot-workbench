"""Run the existing segmentation weights on one immutable RGB-D capture."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
from ultralytics import YOLO


def detect(capture, model, output, imgsz=640):
    capture, model, output = map(Path, (capture, model, output))
    if output.exists():
        raise FileExistsError(output)
    result = YOLO(str(model)).predict(str(capture / 'rgb.png'), imgsz=imgsz, conf=.25, verbose=False)[0]
    detections = []
    for index, box in enumerate(result.boxes):
        detections.append(dict(class_id=int(box.cls.item()), label=result.names[int(box.cls.item())],
            confidence=float(box.conf.item()), xyxy=box.xyxy[0].cpu().tolist(),
            polygon_xy=None if result.masks is None else result.masks.xy[index].tolist()))
    # One physical connector can produce boxes of both classes. Suppress only
    # strongly overlapping duplicates, without selecting by image position.
    kept = cv2.dnn.NMSBoxes([ [d['xyxy'][0], d['xyxy'][1],
        d['xyxy'][2]-d['xyxy'][0], d['xyxy'][3]-d['xyxy'][1]] for d in detections],
        [d['confidence'] for d in detections], .25, .6)
    selected = [detections[int(i)] for i in kept]
    packet = dict(detections=selected, raw_detections=detections,imgsz=imgsz,
        duplicate_filter='Class-agnostic box NMS, IoU threshold 0.6',
        rgbd_sha256=hashlib.sha256((capture / 'rgbd.npz').read_bytes()).hexdigest(),
        model_path=str(model.resolve()), model_sha256=hashlib.sha256(model.read_bytes()).hexdigest())
    output.write_text(json.dumps(packet, ensure_ascii=False, indent=2), encoding='utf8')
    cv2.imwrite(str(output.with_suffix('.jpg')), result.plot())
    print(json.dumps([dict(label=d['label'], confidence=d['confidence'], xyxy=d['xyxy']) for d in selected]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('capture', 'model', 'output'):
        parser.add_argument('--' + key, type=Path, required=True)
    parser.add_argument('--imgsz',type=int,choices=(640,960,1280),default=640)
    args = parser.parse_args()
    detect(args.capture, args.model, args.output,args.imgsz)
