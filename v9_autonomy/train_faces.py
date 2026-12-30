"""Offline v9 face experiment. No world files or model are used by navigation."""
import argparse
from pathlib import Path
import cv2
import numpy as np

CLASSES = ("harmed","stable","unharmed","reject")
TEXTURES = Path(__file__).resolve().parent.parent/"Erebus-27.0.0/game/protos/textures"


def features(mask):
    x,y,w,h = cv2.boundingRect(mask)
    if min(w,h)<7 or max(w,h)>min(w,h)*1.25:
        return None
    crop = mask[y:y+h,x:x+w]
    if not .11 < crop.mean() < .58:
        return None
    return cv2.resize(crop.astype(np.float32),(16,16),interpolation=cv2.INTER_AREA).ravel()


def extract(image):
    # Reject clipped ink, coloured targets and unrelated dark backgrounds.
    rgb = image[:,:,:3]
    ink = (rgb.max(2)<30).astype(np.uint8)
    x,y,w,h = cv2.boundingRect(ink)
    if min(x,y)<1 or x+w>=64 or y+h>=64:
        return None
    patch = rgb[y:y+h,x:x+w]
    if ((np.ptp(patch,axis=2)<12)&(patch.min(2)>90)).mean()<.4:
        return None
    return features(ink)


def reference_masks():
    masks = []
    for name in CLASSES[:3]:
        tex = cv2.imread(str(TEXTURES/f"victim_{name}_not_found.png"),0)
        ink = (tex<80).astype(np.uint8)
        x,y,w,h = cv2.boundingRect(ink)
        masks.append(cv2.resize(ink[y:y+h,x:x+w].astype(np.float32),(32,32),
                                interpolation=cv2.INTER_AREA))
    return np.array(masks)


def examples(seed, count):
    rng = np.random.default_rng(seed)
    data = []
    for label, name in enumerate(CLASSES[:3]):
        tex = cv2.imread(str(TEXTURES/f"victim_{name}_not_found.png"),0)
        if tex is None:
            raise FileNotFoundError(name)
        for _ in range(count):
            n = int(rng.integers(10,72))
            m = cv2.getRotationMatrix2D((512,512),rng.uniform(-5,5),n/1024)
            m[:,2] += n/2-512+rng.uniform(-.5,.5,2)
            m[0,:2] *= rng.uniform(.93,1.07)
            mask = (cv2.warpAffine(tex,m,(n,n),flags=cv2.INTER_NEAREST,borderValue=255)<80).astype(np.uint8)
            f = features(mask)
            if f is not None:
                data.append((f,label))
            # Corrupt the face to produce examples lacking a readable mouth.
            if rng.random()<.42:
                if rng.random()<.5:
                    mask = np.flipud(mask).copy()
                else:
                    mask[int(n*.56):int(n*.79),int(n*.23):int(n*.77)] = 0
                f = features(mask)
                if f is not None:
                    data.append((f,3))
    x,y = zip(*data)
    return np.array(x),np.array(y)


def forward(x,w,b,v,c):
    hidden = np.tanh(x@w+b)
    logits = hidden@v+c
    p = np.exp(logits-logits.max(axis=-1,keepdims=True))
    return hidden, p/p.sum(axis=-1,keepdims=True)


def train():
    x,y = examples(72,900)
    rng = np.random.default_rng(16)
    params = [rng.normal(0,.08,(256,24)).astype('f'),np.zeros(24,'f'),
              rng.normal(0,.2,(24,4)).astype('f'),np.zeros(4,'f')]
    for epoch in range(32):
        for batch in np.array_split(rng.permutation(len(y)),48):
            a = x[batch]
            z,p = forward(a,*params)
            p[np.arange(len(batch)),y[batch]] -= 1
            g = (p@params[2].T)*(1-z*z)
            for weight,grad in zip(params,(a.T@g,g.sum(0),z.T@p,p.sum(0))):
                weight -= (.09 if epoch<20 else .03)*grad/len(batch)
    x,y = examples(109,250)
    pred = forward(x,*params)[1].argmax(1)
    print("Synthetic validation, rows actual, columns predicted",CLASSES)
    print(np.bincount(y*4+pred,minlength=16).reshape(4,4))
    return params


def replay(folder,params):
    for path in sorted(folder.glob("*.raw")):
        f = extract(np.fromfile(path,np.uint8).reshape(64,64,4))
        if f is not None:
            p = forward(f,*params)[1]
            if p.max()>.95 and p.argmax()!=3:
                print(path.stem, CLASSES[p.argmax()],round(float(p.max()),3))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames",type=Path)
    parser.add_argument("--save",type=Path)
    args = parser.parse_args()
    weights = train()
    if args.save:
        np.savez_compressed(args.save,w=weights[0],b=weights[1],v=weights[2],c=weights[3],reference=reference_masks())
    if args.frames:
        replay(args.frames,weights)
