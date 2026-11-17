# AI 후처리 비교 실험 (D 성완 11-17): TTA·NMS·WBF·입력 크기가 우리 모델에 도움되는지 검사 사진으로 잼
# 노트북 실행 (torch·torchvision·onnxruntime·opencv 필요, 예: yolo_train_data/lecture/.venv):
#   python eval_postprocess.py car/car_vision/models/traffic_signs_d_rf4_416.onnx ~/Desktop/yolo_train_data/dataset_rf4
# 결과 해석은 docs/AI_후처리_실험_1117.md
import sys, glob, os, time, json
import numpy as np, cv2, onnxruntime as ort, torch, torchvision

ONNX, DS = sys.argv[1], sys.argv[2]
LIMIT = int(sys.argv[3]) if len(sys.argv) > 3 else 10**9
NAMES = ['go', 'right', 'park', 'red', 'green', 'crosswalk', 'turn_right']
# 브리지(sign_bridge_test)가 실제로 쓰는 클래스별 점수 기준 (config.py SB_MIN_SCORE_BY_CLASS)
OP = {'go': .6, 'right': .6, 'park': .7, 'red': .6, 'green': .6, 'crosswalk': .45, 'turn_right': .6}

so = ort.SessionOptions(); so.intra_op_num_threads = 4
sess = ort.InferenceSession(ONNX, so, providers=['CPUExecutionProvider'])
iname = sess.get_inputs()[0].name


def letterbox(img, shape=(320, 416)):
    # pip yolov5 AutoShape 와 같음: 640x480 → 416x312 로 줄이고 위아래 4px 회색 채움
    h, w = img.shape[:2]; r = min(shape[0] / h, shape[1] / w)
    nh, nw = round(h * r), round(w * r)
    im = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top = (shape[0] - nh) // 2; left = (shape[1] - nw) // 2
    im = cv2.copyMakeBorder(im, top, shape[0] - nh - top, left, shape[1] - nw - left,
                            cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return im, r, (left, top)


def run(im):  # im: HxWx3 RGB uint8 → (N, 12) [x,y,w,h,obj,cls...]
    x = im.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return sess.run(None, {iname: np.ascontiguousarray(x)})[0][0]


def scale_img(im, s, gs=32):  # yolov5 scale_img (TTA): 줄인 뒤 32배수로 회색(0.447) 채움
    h, w = im.shape[:2]; nh, nw = int(h * s), int(w * s)
    r = cv2.resize(im, (nw, nh), interpolation=cv2.INTER_LINEAR)
    H, W = int(np.ceil(nh / gs) * gs), int(np.ceil(nw / gs) * gs)
    out = np.full((H, W, 3), int(0.447 * 255), np.uint8); out[:nh, :nw] = r
    return out


def nms(pred, conf=0.25, iou=0.45, agnostic=False):
    # yolov5 non_max_suppression (multi_label=False) → (M, 6) [x1,y1,x2,y2,score,cls]
    p = pred[pred[:, 4] > conf]
    if not len(p): return np.zeros((0, 6), np.float32)
    sc = p[:, 5:] * p[:, 4:5]; c = sc.argmax(1); s = sc.max(1)
    k = s > conf; p, c, s = p[k], c[k], s[k]
    b = np.stack([p[:, 0] - p[:, 2] / 2, p[:, 1] - p[:, 3] / 2, p[:, 0] + p[:, 2] / 2, p[:, 1] + p[:, 3] / 2], 1)
    off = 0 if agnostic else c[:, None] * 7680
    keep = torchvision.ops.nms(torch.from_numpy((b + off).astype(np.float32)), torch.from_numpy(s.astype(np.float32)), iou).numpy()[:300]
    return np.concatenate([b[keep], s[keep, None], c[keep, None]], 1).astype(np.float32)


def iou1(a, B):
    x1 = np.maximum(a[0], B[:, 0]); y1 = np.maximum(a[1], B[:, 1])
    x2 = np.minimum(a[2], B[:, 2]); y2 = np.minimum(a[3], B[:, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (B[:, 2] - B[:, 0]) * (B[:, 3] - B[:, 1]) - inter + 1e-9)


def wbf(dets_list, iou_thr=0.55, skip=0.25):
    # Weighted Boxes Fusion: 여러 결과(같은 사진의 다른 크기·다른 모델)에서 겹치는 상자를 점수 가중 평균
    n = len(dets_list); allb = [np.c_[d, np.full(len(d), i)] for i, d in enumerate(dets_list) if len(d)]
    if not allb: return np.zeros((0, 6), np.float32)
    A = np.concatenate(allb); A = A[A[:, 4] >= skip]; out = []
    for c in np.unique(A[:, 5]):
        B = A[A[:, 5] == c]; B = B[np.argsort(-B[:, 4])]
        clusters, fused = [], []
        for b in B:
            if fused:
                F = np.array(fused); m = iou1(b, F[:, :4]); j = int(m.argmax())
                if m[j] > iou_thr:
                    clusters[j].append(b); C = np.array(clusters[j]); w = C[:, 4:5]
                    fused[j] = np.r_[(C[:, :4] * w).sum(0) / w.sum(), C[:, 4].mean(), c]; continue
            clusters.append([b]); fused.append(np.r_[b[:4], b[4], c])
        for C, f in zip(clusters, fused):
            f = f.copy(); f[4] = f[4] * min(len(set(np.array(C)[:, 6])), n) / n; out.append(f)
    return np.array(out, np.float32)


def load_gt(lbl, r, pad):
    # YOLO 라벨(0~1, 640x480 기준) → 416 입력 좌표 상자
    g = []
    if os.path.exists(lbl):
        for line in open(lbl):
            v = line.split()
            if len(v) < 5: continue
            c, x, y, w, h = int(v[0]), *map(float, v[1:5])
            x, w = x * 640, w * 640; y, h = y * 480, h * 480
            g.append([(x - w / 2) * r + pad[0], (y - h / 2) * r + pad[1], (x + w / 2) * r + pad[0], (y + h / 2) * r + pad[1], c])
    return np.array(g, np.float32).reshape(-1, 5)


# ---------- 1) 사진마다 원재료 출력을 한 번씩만 계산 ----------
imgs = sorted(glob.glob(os.path.join(DS, 'images/val/*.jpg')))[:LIMIT]
raw, gts, tms = [], [], {'s1': 0, 'tta3': 0, 's512': 0}
for f in imgs:
    bgr = cv2.imread(f); rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    im, r, pad = letterbox(rgb)
    gts.append(load_gt(f.replace('images', 'labels').rsplit('.', 1)[0] + '.txt', r, pad))
    R = {}
    t = time.perf_counter(); R['s1'] = run(im); tms['s1'] += time.perf_counter() - t
    t = time.perf_counter()
    W = im.shape[1]
    y = run(scale_img(im[:, ::-1].copy(), 0.83)); y[:, :4] /= 0.83; y[:, 0] = W - y[:, 0]; R['f083'] = y
    y = run(scale_img(im, 0.67)); y[:, :4] /= 0.67; R['s067'] = y
    tms['tta3'] += time.perf_counter() - t + 0  # (1.0 은 s1 재사용)
    y = run(scale_img(im, 0.83)); y[:, :4] /= 0.83; R['s083'] = y
    # 더 크게 넣기(512x384): 멀리 있는 작은 물체에 도움되는지
    im5, r5, pad5 = letterbox(rgb, (384, 512))
    t = time.perf_counter(); y = run(im5); tms['s512'] += time.perf_counter() - t
    y[:, 0] = (y[:, 0] - pad5[0]) / r5 * r + pad[0]; y[:, 1] = (y[:, 1] - pad5[1]) / r5 * r + pad[1]
    y[:, 2:4] = y[:, 2:4] / r5 * r; R['s512'] = y
    raw.append(R)
N = len(imgs)
print(f'사진 {N}장, 1장당 ms: 기본 {tms["s1"]/N*1000:.1f}, TTA 추가 {tms["tta3"]/N*1000:.1f}, 512 {tms["s512"]/N*1000:.1f}')


def clip_aug(y0, ylast):  # yolov5 _clip_augmented: 큰 배율의 큰물체 칸, 작은 배율의 작은물체 칸 버림
    g = 21; i0 = len(y0) // g; il = len(ylast) // g * 16
    return y0[:-i0], ylast[il:]


# ---------- 2) 후처리 방법들 ----------
def m_base(R, **kw): return nms(R['s1'], **kw)
def m_tta_yolo(R):
    a, c = clip_aug(R['s1'], R['s067']); return nms(np.concatenate([a, R['f083'], c]))
def m_tta_noflip(R):
    a, c = clip_aug(R['s1'], R['s067']); return nms(np.concatenate([a, R['s083'], c]))
def m_tta_wbf(R): return wbf([nms(R['s1']), nms(R['s083']), nms(R['s067'])])
def m_512(R): return nms(R['s512'])
def m_416_512_wbf(R): return wbf([nms(R['s1']), nms(R['s512'])])

METHODS = {
    '기본 (conf .25, iou .45)': lambda R: m_base(R),
    'NMS iou 0.60': lambda R: m_base(R, iou=0.60),
    'NMS iou 0.30': lambda R: m_base(R, iou=0.30),
    'NMS 클래스 무시(agnostic)': lambda R: m_base(R, agnostic=True),
    'TTA yolov5식 (좌우뒤집기 포함)': m_tta_yolo,
    'TTA 뒤집기 없이 (크기 3개)': m_tta_noflip,
    'TTA 크기 3개 + WBF': m_tta_wbf,
    '512 크기로 넣기': m_512,
    '416 + 512 WBF': m_416_512_wbf,
}


def evaluate(dets_all):
    res = {}
    for ci, name in enumerate(NAMES):
        recs, npos = [], 0; tp_op = fp_op = 0; ious = []; bot = []
        for D, G in zip(dets_all, gts):
            g = G[G[:, 4] == ci]; npos += len(g)
            d = D[D[:, 5] == ci]; d = d[np.argsort(-d[:, 4])]; used = np.zeros(len(g), bool)
            for b in d:
                ok = False
                if len(g):
                    m = iou1(b, g[:, :4]); m[used] = 0; j = int(m.argmax())
                    if m[j] >= 0.5: used[j] = True; ok = True
                recs.append((b[4], ok))
                if b[4] >= OP[name]:
                    if ok:
                        tp_op += 1; ious.append(m[j]); bot.append(abs(b[3] - g[j, 3]))
                    else: fp_op += 1
        if npos == 0: continue
        recs.sort(key=lambda t: -t[0]); tp = np.cumsum([r[1] for r in recs]); fp = np.cumsum([not r[1] for r in recs])
        rc = tp / npos; pr = tp / np.maximum(tp + fp, 1e-9)
        mrec = np.r_[0, rc, 1]; mpre = np.r_[1, pr, 0]; mpre = np.flip(np.maximum.accumulate(np.flip(mpre)))
        x = np.linspace(0, 1, 101); ap = np.trapezoid(np.interp(x, mrec, mpre), x)
        res[name] = dict(n=npos, ap=ap, R=tp_op / npos, P=tp_op / max(tp_op + fp_op, 1), fp=fp_op,
                         miss=npos - tp_op, iou=float(np.mean(ious)) if ious else 0, bot=float(np.mean(bot)) if bot else 0)
    return res


out = {}
for k, fn in METHODS.items():
    out[k] = evaluate([fn(R) for R in raw])
    r = out[k]; mAP = np.mean([v['ap'] for v in r.values()])
    miss = sum(v['miss'] for v in r.values()); fp = sum(v['fp'] for v in r.values())
    iou = np.mean([v['iou'] for v in r.values()])
    print(f'{k:28s} mAP50 {mAP:.4f} | 기준점수에서 놓침 {miss:4d} 가짜 {fp:4d} | 상자 IoU {iou:.3f}')
json.dump(out, open('eval_result.json', 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
print('\n클래스별 (기본 → 각 방법) 놓침/가짜:')
for name in NAMES:
    if name not in out['기본 (conf .25, iou .45)']: continue
    row = ' '.join(f"{out[k][name]['miss']:3d}/{out[k][name]['fp']:<3d}" for k in METHODS)
    print(f"{name:10s} n={out['기본 (conf .25, iou .45)'][name]['n']:4d}  {row}")


# ---------- 3) 점수 기준을 바꿔 가며: 같은 '가짜 수'일 때 누가 덜 놓치나 ----------
def sweep(fn, ci, thr, iou_m=0.5):
    miss = fp = 0
    for R, G in zip(raw, gts):
        D = fn(R); d = D[(D[:, 5] == ci) & (D[:, 4] >= thr)]; d = d[np.argsort(-d[:, 4])]
        g = G[G[:, 4] == ci]; used = np.zeros(len(g), bool)
        for b in d:
            if len(g):
                m = iou1(b, g[:, :4]); m[used] = 0; j = int(m.argmax())
                if m[j] >= iou_m: used[j] = True; continue
            fp += 1
        miss += (~used).sum()
    return miss, fp

print('\n점수 기준별 놓침/가짜 (IoU 0.5 기준 | IoU 0.3 기준)')
for name in ['turn_right', 'park', 'red', 'crosswalk']:
    ci = NAMES.index(name)
    for lab, fn in [('416', lambda R: m_base(R)), ('512', m_512)]:
        row = []
        for t in [0.3, 0.4, 0.5, 0.6, 0.7]:
            a = sweep(fn, ci, t); b = sweep(fn, ci, t, 0.3)
            row.append(f'{t}:{a[0]}/{a[1]}|{b[0]}/{b[1]}')
        print(f'{name:10s} {lab}  ' + '  '.join(row))
