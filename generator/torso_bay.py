"""What fits in the torso electronics bay. Uses the built torso (g1_cache) and the G1 outer envelope.
Checks the two boards on their pads, then searches the remaining space for other parts."""
import os, json, itertools
import numpy as np
from scipy import ndimage
import g1
import g1build as gb

ROOT = gb.ROOT


def bay():
    z = np.load(os.path.join(gb.CACHE, "torso_sdf.npz")); vol = z["vol"].astype(np.float32); lo = z["lo"]; h = float(z["h"])
    solid = vol < 0
    V, F = g1.link_mesh("torso", gb.S)
    occ = ndimage.binary_fill_holes(g1.voxelize(V, F, lo, h, np.array(vol.shape)))
    closed = ndimage.binary_closing(occ, iterations=int(round(6.0 / h)))
    lab, n = ndimage.label(~closed)
    border = np.unique(np.concatenate([lab[0].ravel(), lab[-1].ravel(), lab[:, 0].ravel(), lab[:, -1].ravel(), lab[:, :, 0].ravel(), lab[:, :, -1].ravel()]))
    inside = ~np.isin(lab, border[border > 0])
    cav = inside & ~solid
    lab, n = ndimage.label(cav); s = ndimage.sum(cav, lab, range(1, n + 1)); cav = lab == (np.argmax(s) + 1)
    return cav, lo, h, solid


def main():
    cav, lo, h, solid_at = bay()
    idx = lambda p: np.round((np.asarray(p, float) - lo) / h).astype(int)
    def box(a, b):
        a = np.clip(idx(a), 0, np.array(cav.shape) - 1); b = np.clip(idx(b), 0, np.array(cav.shape) - 1)
        return (slice(a[0], b[0] + 1), slice(a[1], b[1] + 1), slice(a[2], b[2] + 1))
    out = {"bay_volume_cm3": round(float(cav.sum() * h ** 3 / 1000), 1)}
    used = np.zeros_like(cav)
    boards = {}
    T = gb.TORSO
    items = {}
    for key, m in T["mounts"].items():      # board + components: 4 mm on the board side of the pad face
        (sy, sz), (cy, cz) = m["size"], m["centre"]; x = m["face"] + m["dir"] * 2.0
        items[key] = ((x, cy, cz), (4.0, sy, sz))
    items.update(T["keep"])
    for key, (c, dd) in items.items():
        c, dd = np.array(c), np.array(dd)
        s = box(c - dd / 2 + 0.1, c + dd / 2 - 0.1)
        boards[key] = dict(centre=c.tolist(), size_xyz=dd.tolist(), blocked_pct=round(100 * float((~cav[s]).mean()), 2))
        used[box(c - dd / 2, c + dd / 2)] = True
    out["layout"] = boards
    free = (cav & ~ndimage.binary_dilation(used, iterations=3)).astype(np.uint8)
    def fits(dims):
        for perm in sorted(set(itertools.permutations(dims))):
            k = [max(1, int(np.ceil(d / h))) for d in perm]; e = free.copy()
            for ax, kk in enumerate(k):
                e = ndimage.minimum_filter1d(e, kk, axis=ax, mode="constant", cval=0)
            if e.any():
                p = np.argwhere(e); q = p[len(p) // 2]
                return dict(orientation_xyz=list(perm), corner=(lo + q * h).round(1).tolist())
        return None
    parts = {"2S 450 mAh LiPo ~60x31x13": (60, 31, 13), "2S 200 mAh LiPo ~40x20x12": (40, 20, 12),
             "1S 500 mAh LiPo ~45x25x6": (45, 25, 6), "second PCA9685 62.5x25.4x8": (62.5, 25.4, 8)}
    out["spare_space_also_fits"] = {n: fits(d) for n, d in parts.items()}
    json.dump(out, open(os.path.join(ROOT, "report", "torso_bay.json"), "w"), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
