#!/usr/bin/env python3
"""Read the onboard-video telemetry overlay (throttle, brake, hydraulic pressure, 4 motor torques).

Every frame is measured from the bar lengths (25 Hz, about 0.85 Nm per pixel). Every --step-th frame the printed
numbers are also read with OCR (0.1 Nm resolution). Works for the 1280x720 and 1920x1080 clips, whose overlay sits
at the same pixel position. The split-screen comparison video is not supported (scaled-down, partly hidden overlay).

    python extract_overlay.py video.mp4 out.csv [--step 3]

Needs: numpy, pillow, imageio-ffmpeg, rapidocr-onnxruntime.
"""
import argparse, csv, math, re, subprocess, sys
import numpy as np
from PIL import Image

W, H = 260, 420  # overlay crop at the top left of the frame
# number fields (x0, y0, x1, y1) inside the crop
REGIONS = {'thr': (28, 24, 150, 38), 'brk': (28, 62, 150, 76), 'hyd': (28, 100, 150, 114),
           'FL': (72, 285, 108, 298), 'FR': (150, 285, 186, 298), 'RL': (72, 385, 108, 398), 'RR': (150, 385, 186, 398)}
# bar geometry: torque bars (x column, top row of a 75 px window); horizontal bars (row)
TORQUE_BARS = {'FL': (96, 195), 'FR': (172, 195), 'RL': (96, 295), 'RR': (172, 295)}
H_BARS = {'thr': 45, 'brk': 83, 'hyd': 121}
NAN = float('nan')


def ffmpeg_exe():
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        return 'ffmpeg'


def masks(im):
    r, g, b = (im[..., i].astype(int) for i in range(3))
    return (g > 180) & (r < 80), (r > 180) & (g < 80), (r > 200) & (g > 100) & (g < 190) & (b < 60)


def bar_values(im):
    green, red, orange = masks(im)
    out = {}
    for k, y in H_BARS.items():
        out[k + '_px'] = int((green[y, 25:245] | red[y, 25:245] | orange[y, 25:245]).sum())
    for k, (x, y0) in TORQUE_BARS.items():
        out[k + '_px'] = int(green[y0:y0 + 75, x].sum()) - int(red[y0:y0 + 75, x].sum())
    return out


def tile(frame):
    """Stack the number fields, enlarged, into one image so a single OCR call reads them all."""
    crops, width = [], 0
    for k, (x0, y0, x1, y1) in REGIONS.items():
        c = Image.fromarray(frame[y0:y1, x0:x1]).resize(((x1 - x0) * 6, (y1 - y0) * 6), Image.BICUBIC)
        crops.append((k, c))
        width = max(width, c.width)
    height = sum(c.height + 40 for _, c in crops) + 40
    canvas = Image.new('RGB', (width + 80, height), (13, 13, 13))
    y, pos = 20, {}
    for k, c in crops:
        canvas.paste(c, (40, y))
        pos[k] = (y, y + c.height)
        y += c.height + 40
    return np.array(canvas), pos


def read_numbers(ocr, frame):
    canvas, pos = tile(frame)
    result, _ = ocr(canvas)
    texts = {k: [] for k in REGIONS}
    for box, text, _conf in result or []:
        yc = float(np.mean([p[1] for p in box]))
        xc = float(np.mean([p[0] for p in box]))
        for k, (a, b) in pos.items():
            if a <= yc <= b:
                texts[k].append((xc, text))
    out = {}
    for k, items in texts.items():
        s = ' '.join(t for _, t in sorted(items)).replace('O', '0').replace('o', '0').replace('−', '-').replace('–', '-')
        if k in ('thr', 'brk'):
            m = re.search(r'(\d+)\s*%', s)
        elif k == 'hyd':
            m = re.search(r'(\d+)\s*bar', s)
        else:
            m = re.search(r'([+-]?)\s*(\d+\.\d)', s)
        if not m:
            out[k] = NAN
        elif k in TORQUE_BARS:
            out[k] = float(m.group(2)) * (-1.0 if m.group(1) == '-' else 1.0)
        else:
            out[k] = float(m.group(1))
            # the OCR sometimes glues a stray '5' (from the S of "POS") in front of the brake position
            if k == 'brk' and out[k] > 100 and str(int(out[k])).startswith('5'):
                out[k] = float(str(int(out[k]))[1:])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('video')
    ap.add_argument('out')
    ap.add_argument('--step', type=int, default=3, help='read the printed numbers every N frames (default 3)')
    ap.add_argument('--fps', type=float, default=25.0)
    args = ap.parse_args()
    from rapidocr_onnxruntime import RapidOCR
    ocr = RapidOCR()

    cmd = [ffmpeg_exe(), '-hide_banner', '-loglevel', 'error', '-i', args.video, '-vf', f'crop={W}:{H}:0:0',
           '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-']
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    fields = ['t', 'frame'] + [f'{k}_ocr' for k in REGIONS] + [f'{k}_px' for k in list(H_BARS) + list(TORQUE_BARS)]
    n = 0
    with open(args.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(fields)
        while True:
            buf = proc.stdout.read(W * H * 3)
            if len(buf) < W * H * 3:
                break
            frame = np.frombuffer(buf, np.uint8).reshape(H, W, 3)
            bars = bar_values(frame)
            nums = read_numbers(ocr, frame) if n % args.step == 0 else {k: NAN for k in REGIONS}
            w.writerow([f'{n / args.fps:.2f}', n] + [nums[k] for k in REGIONS] + [bars[k + '_px'] for k in list(H_BARS) + list(TORQUE_BARS)])
            n += 1
            if n % 250 == 0:
                print(f'{n} frames', file=sys.stderr, flush=True)
    print(f'{n} frames written to {args.out}')


if __name__ == '__main__':
    main()
