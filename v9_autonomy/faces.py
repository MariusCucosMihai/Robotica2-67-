"""Native BGRA smiley inference. The uploader embeds the trained weights."""
import base64
import io
from pathlib import Path
import numpy as np
import cv2

MODEL = ""
source = io.BytesIO(base64.b64decode(MODEL)) if MODEL else Path(__file__).with_name("face_weights.npz")
with np.load(source, allow_pickle=False) as data:
    REFERENCE = data["reference"]
    W,B,V,C = (data[name] for name in ("w","b","v","c"))


def rotation_grid():
    # Pixel centres on a unit disk, sampled every five degrees of roll.
    a = np.arange(72)[:,None,None]*(np.pi/36)
    y,x = (np.indices((32,32)) - 15.5)/32
    return (.5+x*np.cos(a)-y*np.sin(a), .5+x*np.sin(a)+y*np.cos(a))


X,Y = rotation_grid()


def upright(crop):
    h,w = crop.shape
    # Zero padding keeps corners outside the disk from wrapping around.
    padded = np.pad(crop,1)
    views = padded[np.clip(np.floor(Y*h).astype(int)+1,0,h+1),
                   np.clip(np.floor(X*w).astype(int)+1,0,w+1)]
    # Select orientation by template agreement, then independently check
    # the normalized face with the trained network.
    distance = np.mean(abs(views[:,None]-REFERENCE),axis=(2,3))
    angle,label = np.unravel_index(distance.argmin(),distance.shape)
    if distance[angle,label] > .20:
        return None,None
    return views[angle].reshape(16,2,16,2).mean(axis=(1,3)).ravel(),label


def looks_like_decoy(mask):
    """Reject the broad, solid strokes of Erebus 3D meshes (rule 3.8.4)."""
    # A printed face has a thin outline even when rotated. Require both
    # high ink coverage and a wide solid region to avoid vetoing clipped rims.
    if cv2.countNonZero(mask) <= .43 * mask.size:
        return False
    padded = cv2.copyMakeBorder(mask,1,1,1,1,cv2.BORDER_CONSTANT,value=0)
    return cv2.distanceTransform(padded,cv2.DIST_L2,5).max() > .10 * max(mask.shape)


def classify(image):
    """Allow a small missing rim on one side of a close face."""
    pixels = np.frombuffer(image,np.uint8).reshape(64,64,4)
    ink = cv2.inRange(pixels,(0,0,0,0),(29,29,29,255))
    if cv2.countNonZero(ink)<60:
        return None
    l,t,w,h = cv2.boundingRect(ink)
    r,b = l+w-1,t+h-1
    rgb = pixels[:,:,:3]
    if (t<1 or min(w,h)<20 or
            max(w,h)>min(w,h)*1.25):
        return None
    patch = rgb[t:b+1,l:r+1]
    mask = ink[t:b+1,l:r+1]
    if looks_like_decoy(mask):
        return None
    crop = mask>0
    if not .11<crop.mean()<.58 or ((np.ptp(patch,axis=2)<12)&(patch.min(2)>90)).mean()<.4:
        return None
    # At close range the chin can fall below the frame. The mouth and
    # both eyes must still fit. Restore only the missing bounding extent.
    if l==0 or r==63:
        if b==63 or (l==0 and r==63) or not w<=h<=w+5:
            return None
        missing = h-w
        crop = np.pad(crop,((0,0),(missing,0) if l==0 else (0,missing)))
        # Mirror only the missing outer rim. The eyes and mouth
        # must come from the captured pixels.
        if l==0:
            if missing:
                crop[:,:missing] = crop[:,-missing:][:,::-1]
            l -= missing
        else:
            if missing:
                crop[:,-missing:] = crop[:,:missing][:,::-1]
            r += missing
        w = h
    if b==63:
        if not h<=w<=h+9 or w<40:
            return None
        crop = np.pad(crop,((0,w-h),(0,0)))
        h = w
    features,label = upright(crop)
    if features is None:
        return None
    logits = np.tanh(features@W+B)@V+C
    best = logits.argmax()
    confidence = 1/np.exp(logits-logits[best]).sum()
    if best!=label or confidence<.95:
        return None
    return "HSU"[best],(l+r)/2,t+(h-1)/2,w,h
