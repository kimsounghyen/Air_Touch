import sys, trimesh, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
glb, out = sys.argv[1], sys.argv[2]
sc = trimesh.load(glb, force="scene")
meshes = []
for n in sc.graph.nodes_geometry:
    g = sc.graph[n]
    T, gname = g
    m = sc.geometry[gname].copy(); m.apply_transform(T)
    meshes.append(m)
allv = np.vstack([m.vertices for m in meshes])
# glTF 은 Y-up 으로 저장될 수 있음 -> Z 범위 확인
print(allv.min(0), allv.max(0))
UP = 'y' if (allv.max(0)[1]-allv.min(0)[1]) > 180 and allv.min(0)[1] > -5 else 'z'
print('UP', UP)
views = [(22, -135, "iso"), (0, -90, "side"), (90, -90, "top"), (0, 180, "front_rear")]
fig = plt.figure(figsize=(16, 12), dpi=110)
light = np.array([0.4, -0.6, 0.8]); light /= np.linalg.norm(light)
for i, (el, az, t) in enumerate(views):
    ax = fig.add_subplot(2, 2, i + 1, projection="3d")
    for m in meshes:
        v = m.vertices
        if UP == "y": v = v[:, [0, 2, 1]] * np.array([1, -1, 1])
        tri = v[m.faces]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-9)
        try:
            c = np.array(m.visual.material.baseColorFactor[:3]) / (255.0 if m.visual.material.baseColorFactor.max() > 1 else 1)
        except Exception:
            c = np.array([0.6, 0.6, 0.6])
        shade = 0.45 + 0.55 * np.clip(np.abs(n @ light), 0, 1)
        ax.add_collection3d(Poly3DCollection(tri, facecolors=np.clip(c[None] * shade[:, None], 0, 1), edgecolor="none"))
    ax.set_xlim(-130, 130); ax.set_ylim(-130, 130); ax.set_zlim(0, 260)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.set_axis_off(); ax.set_title(t)
plt.tight_layout(); plt.savefig(out)
