#!/usr/bin/env python3
"""离线图片 AprilTag 检测测试 —— 不需要相机、不需要 ROS 话题。

用途: 先用手机拍一张"打印出来的 tag"照片, 拷到小车上, 用本脚本快速验证:
      - 这个检测库能不能认出你打印的 tag
      - ID 是否正确、汉明距离多少、耗时多少、tag 在画面里多大

用法:
  python3 apriltag_image_test.py --image /tmp/tag.jpg
  python3 apriltag_image_test.py --image /tmp/tag.jpg --family tag36h11 --save /tmp/out.jpg
  # 看不清/检不出时依次尝试:
  python3 apriltag_image_test.py --image /tmp/tag.jpg --minarea 100
  python3 apriltag_image_test.py --image /tmp/tag.jpg --thresholding canny
"""
import argparse
import os
import sys
import time

import cv2

# 允许直接运行本脚本时 import 同目录的 apriltag_python
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from apriltag_python import AprilTag  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--image', required=True, help='输入图片路径')
    ap.add_argument('--family', default='tag36h11',
                    choices=['tag36h11', 'tag25h9', 'tag16h5'])
    ap.add_argument('--minarea', type=int, default=400,
                    help='候选四边形最小像素面积, tag 在画面里小时调小')
    ap.add_argument('--sigma', type=float, default=0.8)
    ap.add_argument('--thresholding', default='adaptive',
                    choices=['adaptive', 'canny'])
    ap.add_argument('--save', default='', help='可选: 叠加结果后的输出图片路径')
    args = ap.parse_args()

    img = cv2.imread(args.image)
    if img is None:
        print(f'[错误] 读不到图片: {args.image}')
        return 1

    det = AprilTag()
    det.create_detector(family=args.family, sigma=args.sigma,
                        minarea=args.minarea, thresholding=args.thresholding)
    if det.tagfamily is None:
        print(f'[错误] 不支持的家族: {args.family}')
        return 1

    t0 = time.time()
    detections = det.detect(img)
    dt = (time.time() - t0) * 1000.0

    print(f'图片: {args.image}   尺寸: {img.shape[1]}x{img.shape[0]}')
    print(f'家族: {args.family}   耗时: {dt:.0f} ms')
    print(f'检出数量: {len(detections)}')

    for d in detections:
        pts = d.points.astype(int)
        cx = int(pts[:, 0, 0].mean())
        cy = int(pts[:, 0, 1].mean())
        w = int(pts[:, 0, 0].max() - pts[:, 0, 0].min())
        h = int(pts[:, 0, 1].max() - pts[:, 0, 1].min())
        print(f'  id={d.id}  hamming={d.hammingDistance}  rotation={d.rotation}  '
              f'中心=({cx},{cy})  外接={w}x{h}px')
        cv2.polylines(img, [pts], True, (0, 255, 0), 2)
        cv2.circle(img, (cx, cy), 4, (0, 255, 255), -1)
        cv2.putText(img, f'id={d.id}', (max(cx - 20, 0), max(cy - 12, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    if not detections:
        print('  未检出任何 tag。建议依次尝试:')
        print('   1) --minarea 100   (tag 在画面里太小, 被面积过滤掉了)')
        print('   2) --thresholding canny')
        print('   3) 确认打印的 tag 就是所选家族(默认 tag36h11)')
        print('   4) 提高照片清晰度/光照, 避免过曝和运动模糊')

    if args.save:
        cv2.imwrite(args.save, img)
        print(f'结果已保存: {args.save}')

    return 0


if __name__ == '__main__':
    sys.exit(main())
