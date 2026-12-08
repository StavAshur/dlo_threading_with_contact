#!/usr/bin/env python3
"""Generate a printable ChArUco board image (only needed if you want a new board).

usage:  python3 make_board.py --squares-x 7 --squares-y 5 --square-mm 40 --marker-mm 30 --out board.png
Print at 100% scale (no "fit to page"), glue to something flat and rigid, then MEASURE a square with calipers
and put the measured values in config/charuco.yaml.
"""
import argparse

import cv2

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--squares-x', type=int, default=7)
    ap.add_argument('--squares-y', type=int, default=5)
    ap.add_argument('--square-mm', type=float, default=35.0)
    ap.add_argument('--marker-mm', type=float, default=26.0)
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--margin-mm', type=float, default=10.0)
    ap.add_argument('--dictionary', default='DICT_4X4_50')
    ap.add_argument('--out', default='board.png')
    a = ap.parse_args()

    px = a.dpi / 25.4
    margin = int(round(a.margin_mm * px))
    w = int(round(a.squares_x * a.square_mm * px)) + 2 * margin
    h = int(round(a.squares_y * a.square_mm * px)) + 2 * margin
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dictionary))
    sl, ml = a.square_mm / 1000.0, a.marker_mm / 1000.0
    if hasattr(cv2.aruco, 'CharucoBoard_create'):
        board = cv2.aruco.CharucoBoard_create(a.squares_x, a.squares_y, sl, ml, dic)
        img = board.draw((w, h), marginSize=margin, borderBits=1)
    else:
        board = cv2.aruco.CharucoBoard((a.squares_x, a.squares_y), sl, ml, dic)
        img = board.generateImage((w, h), marginSize=margin, borderBits=1)
    if a.out.lower().endswith('.pdf'):
        # PDF with the true physical size embedded, so "print at 100% / actual size" gives exact dimensions
        from PIL import Image
        Image.fromarray(img).convert('RGB').save(a.out, resolution=a.dpi)
    else:
        cv2.imwrite(a.out, img)
    print('Wrote %s (%dx%d px at %d dpi = %.0f x %.0f mm)' % (
        a.out, w, h, a.dpi, w / px, h / px))
