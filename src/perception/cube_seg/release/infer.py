# -*- coding: utf-8 -*-
"""立方体实例分割推理脚本（通用，两个版本共用）。

用法：
  python infer.py --weights weights/cube_seg_general.pt --source D:\\图片目录 --conf 0.35 --out out_general
  python infer.py --weights weights/cube_seg_specialist.pt --source D:\\a.jpg --conf 0.35

输出：
  out/<文件名>.jpg    叠加可视化（每个实例一个颜色 + 编号 + 置信度）
  out/result.json     每个实例的多边形、外接框、中心点、面积占比、置信度
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

COLORS = [(60, 200, 60), (60, 120, 235), (230, 170, 40), (200, 60, 200), (40, 200, 220)]
IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def imread(path):
    return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite(path, img):
    path.parent.mkdir(parents=True, exist_ok=True)
    ext = path.suffix.lower() if path.suffix else ".jpg"
    ok, buf = cv2.imencode(ext, img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if ok:
        buf.tofile(str(path))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--source", required=True, help="单张图片或图片目录")
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--out", default="out")
    a = ap.parse_args()

    src = Path(a.source)
    files = [src] if src.is_file() else sorted(p for p in src.rglob("*") if p.suffix.lower() in IMG_EXT)
    if not files:
        raise SystemExit("没有找到图片：%s" % src)

    model = YOLO(a.weights)
    out_dir = Path(a.out)
    report = []
    for p in files:
        im = imread(p)
        if im is None:
            print("跳过（读不出）：", p)
            continue
        h, w = im.shape[:2]
        r = model.predict(im, imgsz=a.imgsz, conf=a.conf, verbose=False, retina_masks=True)[0]
        inst = []
        vis = im.copy()
        if r.masks is not None:
            masks = r.masks.data.cpu().numpy()
            confs = r.boxes.conf.cpu().numpy().tolist()
            order = np.argsort(-np.array(confs))
            for rank, i in enumerate(order):
                m = masks[i]
                if m.shape != (h, w):
                    m = cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST)
                mb = m.astype(bool)
                color = COLORS[rank % len(COLORS)]
                vis[mb] = (0.6 * vis[mb] + 0.4 * np.array(color)).astype(np.uint8)
                cs, _ = cv2.findContours(mb.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(vis, cs, -1, color, 3)
                x, y, bw, bh = cv2.boundingRect(max(cs, key=cv2.contourArea) if cs else np.zeros((1, 1, 2), np.int32))
                cx, cy = x + bw // 2, y + bh // 2
                cv2.circle(vis, (cx, cy), 5, (255, 255, 255), -1)
                cv2.putText(vis, "#%d %.2f" % (rank + 1, confs[i]), (x, max(18, y - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)
                c = max(cs, key=cv2.contourArea).reshape(-1, 2) if cs else np.zeros((0, 2), np.int32)
                inst.append(dict(
                    id=rank + 1, conf=round(float(confs[i]), 4),
                    bbox=[int(x), int(y), int(bw), int(bh)],
                    center=[int(cx), int(cy)],
                    area_ratio=round(float(mb.sum()) / (w * h), 5),
                    polygon=[[int(px), int(py)] for px, py in c[::max(1, len(c) // 60)]]))
        cv2.putText(vis, "n=%d  %dx%d" % (len(inst), w, h), (12, h - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        imwrite(out_dir / (p.stem + ".jpg"), vis)
        report.append(dict(image=str(p), width=w, height=h, count=len(inst), instances=inst))
        print("%s  ->  %d 块" % (p.name, len(inst)), flush=True)

    (out_dir / "result.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n共 %d 张，可视化与 result.json 已写入 %s" % (len(report), out_dir.resolve()))


if __name__ == "__main__":
    main()
