import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cadquery as cq
from xl430_geom import xl430_features
AX = {"x": (1,2), "y": (0,2), "z": (0,1)}
def solid(axis, a0, a1, sh):
    i = "xyz".index(axis); u, v = AX[axis]
    if sh[0] == "r":
        lo = [0,0,0]; hi = [0,0,0]
        lo[i], hi[i] = a0, a1
        lo[u], lo[v], hi[u], hi[v] = min(sh[1],sh[3]), min(sh[2],sh[4]), max(sh[1],sh[3]), max(sh[2],sh[4])
        return cq.Solid.makeBox(hi[0]-lo[0], hi[1]-lo[1], hi[2]-lo[2], cq.Vector(*lo))
    p = [0,0,0]; p[i] = a0; p[u], p[v] = sh[1], sh[2]
    d = [0,0,0]; d[i] = 1
    return cq.Solid.makeCylinder(sh[3]/2, a1-a0, cq.Vector(*p), cq.Vector(*d))
def build():
    bodies = {}
    for op, tgt, name, axis, a0, a1, shapes in xl430_features():
        tool = None
        for sh in shapes:
            s = cq.Workplane().add(solid(axis, a0, a1, sh))
            tool = s if tool is None else tool.union(s)
        if op == "new":
            bodies[tgt] = tool if tgt not in bodies else bodies[tgt].union(tool)
        else:
            for t in tgt.split("+"):
                bodies[t] = bodies[t].union(tool) if op == "join" else bodies[t].cut(tool)
    return bodies
if __name__ == "__main__":
    os.makedirs('xl430_out', exist_ok=True)
    b = build()
    cols = {"case":(0.15,0.15,0.16),"horn":(0.05,0.05,0.05),"idler":(0.05,0.05,0.05),"label":(0.02,0.02,0.02),
            "brass":(0.8,0.62,0.25),"screw":(0.6,0.6,0.62),"conn":(0.95,0.95,0.92),"pins":(0.85,0.7,0.2),"led":(0.8,0.85,0.9)}
    asm = cq.Assembly()
    for k, w in b.items():
        asm.add(w, name=k, color=cq.Color(*cols[k]))
    asm.save('xl430_out/xl430.step')

    for k, w in b.items():
        cq.exporters.export(w, f'xl430_out/{k}.stl', tolerance=0.02, angularTolerance=0.1)
    # interference between bodies
    ks=list(b)
    for i in range(len(ks)):
        for j in range(i+1,len(ks)):
            v=b[ks[i]].intersect(b[ks[j]]).val().Volume() if b[ks[i]].intersect(b[ks[j]]).vals() else 0
            if v>1e-3: print("OVERLAP",ks[i],ks[j],round(v,3))
    print("ok", {k: round(w.val().Volume(),1) for k,w in b.items()})
