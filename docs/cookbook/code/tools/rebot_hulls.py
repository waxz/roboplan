"""Write a copy of the reBot B601-RS URDF whose collision meshes are convex hulls of the shipped ones.

The URDF uses the full CAD meshes (35 MB, about 0.7 M triangles) for collision as well as for rendering; a planner
checks thousands of configurations per query, so we replace each by its convex hull (tens to hundreds of triangles).
Hulls are conservative (they only add volume), which is the safe direction for a planner. Visual meshes keep
their original absolute paths, so the URDF works from any folder.

usage: rebot_hulls.py <ReBot_Arm_RS.urdf> <output folder>
"""
import re
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull


def read_stl(p: Path) -> np.ndarray:
    b = p.read_bytes()
    n = struct.unpack_from("<I", b, 80)[0]
    if 84 + 50 * n == len(b):  # binary
        a = np.frombuffer(b, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n, offset=84)
        return a["v"].reshape(-1, 3).astype(float)
    v = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", b)  # ASCII
    return np.array(v, dtype=float)


def write_stl(p: Path, pts: np.ndarray, tris: np.ndarray) -> None:
    out = bytearray(b"convex hull".ljust(80, b" ") + struct.pack("<I", len(tris)))
    for t in tris:
        a, b, c = pts[t]
        nrm = np.cross(b - a, c - a)
        nrm = nrm / (np.linalg.norm(nrm) + 1e-30)
        out += struct.pack("<12fH", *nrm, *a, *b, *c, 0)
    p.write_bytes(bytes(out))


def write_srdf(out: Path, samples: int = 1000) -> None:
    """Self-collision matrix, as a setup assistant builds it: sample random configurations and compare the CAD
    meshes with the hulls. Skipped pairs: those in contact in every sample (parent-child links overlap at the joint),
    and those that never touch with the CAD meshes but do with the hulls (a hull fills a concave fork that the next
    link swings through). Every other pair stays checked."""
    import pinocchio as pin

    stats = {}
    for name in ("mesh", "hull"):
        f = str(out / f"ReBot_Arm_RS_{name}.urdf")
        m = pin.buildModelFromUrdf(f)
        g = pin.buildGeomFromUrdf(m, f, pin.COLLISION)
        n = len(g.geometryObjects)
        pairs = [(i, j) for i in range(n) for j in range(i + 1, n)]
        for i, j in pairs:
            g.addCollisionPair(pin.CollisionPair(i, j))
        d, gd = m.createData(), pin.GeometryData(g)
        np.random.seed(0)
        hits = np.zeros(len(pairs))
        for _ in range(samples):
            pin.computeCollisions(m, d, g, gd, pin.randomConfiguration(m), False)
            hits += [gd.collisionResults[k].isCollision() for k in range(len(pairs))]
        link = lambda i: m.frames[g.geometryObjects[i].parentFrame].name
        stats[name] = {(link(i), link(j)): h / samples for (i, j), h in zip(pairs, hits)}
    srdf = ['<?xml version="1.0"?>', '<robot name="ReBot_Arm_RS">', '  <group name="arm">']
    srdf += [f'    <joint name="joint{i}"/>' for i in range(1, 7)]
    srdf += ["  </group>"]
    for (a, b), fm in stats["mesh"].items():
        fh = stats["hull"][(a, b)]
        why = "Always" if fm > 0.99 else "Never with CAD meshes; hull artifact" if fm == 0 and fh > 0.01 else None
        if why:
            srdf.append(f'  <disable_collisions link1="{a}" link2="{b}" reason="{why}"/>')
            print(f"  skip {a:12s} {b:13s} mesh {fm:.3f} hull {fh:.3f}  ({why})")
    srdf += ["</robot>", ""]
    (out / "ReBot_Arm_RS.srdf").write_text("\n".join(srdf))


def main(urdf: Path, out: Path) -> None:
    urdf, out = urdf.resolve(), out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "hulls").mkdir(exist_ok=True)
    text = urdf.read_text()
    tri_before = tri_after = 0

    def hull_for(rel: str) -> str:
        nonlocal tri_before, tri_after
        src = (urdf.parent / rel).resolve()
        v = read_stl(src)
        h = ConvexHull(v)
        # orient each face outward (ConvexHull's simplices are not consistently ordered)
        c = v[h.vertices].mean(axis=0)
        tris = []
        for s, eq in zip(h.simplices, h.equations):
            a, b, d = v[s]
            tris.append(s if np.dot(np.cross(b - a, d - a), eq[:3]) > 0 else s[[0, 2, 1]])
        dst = out / "hulls" / src.name
        write_stl(dst, v, np.array(tris))
        tri_before += len(v) // 3
        tri_after += len(tris)
        return str(dst)

    def collision(m: re.Match) -> str:
        block = m.group(0)
        return re.sub(r'filename="([^"]+)"', lambda f: f'filename="{hull_for(f.group(1))}"', block)

    text = re.sub(r"<collision.*?</collision>", collision, text, flags=re.S)
    # remaining (visual) relative mesh paths -> absolute
    text = re.sub(r'filename="(\.\./[^"]+)"', lambda f: f'filename="{(urdf.parent / f.group(1)).resolve()}"', text)
    dst = out / "ReBot_Arm_RS_hull.urdf"
    dst.write_text(text)
    print(f"collision triangles {tri_before} -> {tri_after} (convex hulls); wrote {dst}")
    # Visual meshes with absolute paths, as a reference model for the self-collision matrix below
    mesh = re.sub(r'filename="(\.\./[^"]+)"', lambda f: f'filename="{(urdf.parent / f.group(1)).resolve()}"',
                  urdf.read_text())
    (out / "ReBot_Arm_RS_mesh.urdf").write_text(mesh)
    write_srdf(out)
    print(f"wrote {out / 'ReBot_Arm_RS.srdf'}")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
