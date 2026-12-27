"""Still pictures of drawn parts, without a screen or a browser: every corner is projected straight onto the page, so equal lengths look equal everywhere.

    rows = [(mesh, colour), ...] with mesh = (points in mm, triangles). shoot(rows, look) gives a picture and a function from mm to pixels.
"""
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont

PAPER = (247, 245, 240)
INK = (38, 40, 44)


def rgb(colour):
    return tuple(int(colour[i:i+2], 16) for i in (1, 3, 5)) if isinstance(colour, str) else tuple(colour)


def axes(azimuth, elevation):
    """Right, up and towards the eye. Azimuth 0 looks at the front of Kibi, 90 at its left side, and elevation counts upwards."""
    a, e = math.radians(azimuth), math.radians(elevation)
    eye = np.array([math.sin(a)*math.cos(e), math.cos(a)*math.cos(e), math.sin(e)])
    right = np.array([-math.cos(a), math.sin(a), 0.])
    return right, np.cross(eye, right), eye


def look(azimuth=0., elevation=0., right=None, up=None):
    if right is not None:
        r, u = np.array(right, float), np.array(up, float)
        return r, u, np.cross(r, u)
    return axes(azimuth, elevation)


def shoot(rows, view, size, scale=None, middle=None, paper=PAPER, lines=True, finer=2, margin=.06):
    """(picture, place). size in pixels, scale in pixels per mm, middle is the point in mm at the centre of the picture. Both are chosen to fit if left out. place(point) gives its pixel."""
    r, u, e = view
    rows = [(np.asarray(p, float), np.asarray(f), rgb(c)) for (p, f), c in rows if len(f)]
    if middle is None or scale is None:
        flat = np.concatenate([np.stack([p@r, p@u], 1) for p, _, _ in rows])
        lo, hi = flat.min(0), flat.max(0)
        scale = scale or min(size[0]*(1-2*margin)/(hi-lo)[0], size[1]*(1-2*margin)/(hi-lo)[1])
        centre = (lo+hi)/2 if middle is None else np.array([np.dot(middle, r), np.dot(middle, u)])
    else:
        centre = np.array([np.dot(middle, r), np.dot(middle, u)])
    w, h = size[0]*finer, size[1]*finer
    k = scale*finer
    depth, shade, ident = np.full((h, w), -np.inf), np.zeros((h, w, 3)), np.full((h, w), -1)
    normal = np.zeros((h, w, 3), np.float32)
    sun = .55*u-.45*r+.75*e
    sun /= np.linalg.norm(sun)
    for i, (p, f, colour) in enumerate(rows):
        x, y, z = (p@r-centre[0])*k+w/2, h/2-(p@u-centre[1])*k, p@e
        n = np.cross(p[f[:, 1]]-p[f[:, 0]], p[f[:, 2]]-p[f[:, 0]])
        long = np.linalg.norm(n, axis=1)
        n = n/np.maximum(long, 1e-12)[:, None]
        X, Y, Z = x[f], y[f], z[f]
        area = (X[:, 1]-X[:, 0])*(Y[:, 2]-Y[:, 0])-(X[:, 2]-X[:, 0])*(Y[:, 1]-Y[:, 0])
        good = (n@e > 1e-6) & (np.abs(area) > 1e-9) & (X.max(1) >= 0) & (X.min(1) < w) & (Y.max(1) >= 0) & (Y.min(1) < h)
        light = np.clip(n@sun, 0, 1)
        half = np.clip(n@((sun+e)/np.linalg.norm(sun+e)), 0, 1)
        for t in np.flatnonzero(good):
            x0, x1 = max(int(X[t].min()-.5), 0), min(int(X[t].max()+.5)+1, w)
            y0, y1 = max(int(Y[t].min()-.5), 0), min(int(Y[t].max()+.5)+1, h)
            if x1 <= x0 or y1 <= y0:
                continue
            gx, gy = np.arange(x0, x1)+.5, (np.arange(y0, y1)+.5)[:, None]
            a = ((X[t, 1]-gx)*(Y[t, 2]-gy)-(X[t, 2]-gx)*(Y[t, 1]-gy))/area[t]
            b = ((X[t, 2]-gx)*(Y[t, 0]-gy)-(X[t, 0]-gx)*(Y[t, 2]-gy))/area[t]
            c = 1-a-b
            inside = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6)
            if not inside.any():
                continue
            zz = a*Z[t, 0]+b*Z[t, 1]+c*Z[t, 2]
            here = depth[y0:y1, x0:x1]
            on = inside & (zz > here)
            here[on] = zz[on]
            shade[y0:y1, x0:x1][on] = np.array(colour)*(.58+.42*light[t])+45*half[t]**24
            ident[y0:y1, x0:x1][on] = i
            normal[y0:y1, x0:x1][on] = n[t]
    seen = ident >= 0
    out = np.where(seen[..., None], np.clip(shade, 0, 255), np.array(rgb(paper), float))
    if lines:
        edge = np.zeros((h, w), bool)
        for axis in (0, 1):
            a, b = (slice(1, None), slice(None)) if axis == 0 else (slice(None), slice(1, None)), (slice(None, -1), slice(None)) if axis == 0 else (slice(None), slice(None, -1))
            with np.errstate(invalid="ignore"):
                jump = np.abs(depth[a]-depth[b]) > max(.6, 2.5/k)
            step = (ident[a] != ident[b]) | seen[a] & seen[b] & jump
            bend = seen[a] & seen[b] & ((normal[a]*normal[b]).sum(-1) < .75)
            edge[a] |= step | bend
            edge[b] |= step
        out[edge] = out[edge]*.25+np.array(INK)*.75
    picture = Image.fromarray(out.astype(np.uint8)).resize(size, Image.LANCZOS)

    def place(q):
        q = np.asarray(q, float)
        return (float((q@r-centre[0])*scale+size[0]/2), float(size[1]/2-(q@u-centre[1])*scale))
    place.scale = scale

    def spot(i):
        """A pixel where row i is really seen, close to the middle of what is seen of it. None if it is hidden."""
        y, x = np.nonzero(ident == i)
        if not len(x):
            return None
        k = np.argmin((x-x.mean())**2+(y-y.mean())**2)
        return float(x[k]/finer), float(y[k]/finer)
    place.spot = spot
    return picture, place


def font(size, bold=False):
    import matplotlib
    from pathlib import Path
    return ImageFont.truetype(str(Path(matplotlib.get_data_path())/"fonts"/"ttf"/("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")), size)


def bar(picture, place, mm, at, size=22):
    """A length to compare with."""
    d, (x, y) = ImageDraw.Draw(picture), at
    w = mm*place.scale
    d.line([(x, y), (x+w, y)], fill=INK, width=3)
    for q in (x, x+w):
        d.line([(q, y-7), (q, y+7)], fill=INK, width=3)
    d.text((x+w/2, y-10), f"{mm:g} mm", fill=INK, font=font(size), anchor="mb")
