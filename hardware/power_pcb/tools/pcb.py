import pcbnew, json, sys
from pcbnew import VECTOR2I, FromMM as M
OUT=sys.argv[1]
ids=json.load(open('/home/user/pcb/gen/uuids.json'))
FP="/usr/share/kicad/footprints/"
b=pcbnew.BOARD()
ds=b.GetDesignSettings()
ds.SetCopperLayerCount(2)
nets={}
for n in ["/VBAT_RAW","/VBAT_F","/VOUT","/GATE","/PWR_SW","GND","Net-(D1-A)"]:
    ni=pcbnew.NETINFO_ITEM(b,n); b.Add(ni); nets[n]=ni
def P(x,y): return VECTOR2I(M(x),M(y))
def place(lib,name,ref,val,x,y,rot,padnets):
    fp=pcbnew.FootprintLoad(("/home/user/pcb/out/power_board.pretty") if lib=="__PRJ__" else FP+lib+".pretty",name)
    if lib=="__PRJ__": lib="power_board"
    fp.SetReference(ref); fp.SetValue(val)
    fp.SetPosition(P(x,y)); fp.SetOrientationDegrees(rot)
    if ref in ids["uuids"]:
        fp.SetPath(pcbnew.KIID_PATH("/"+ids["uuids"][ref]))
    fp.SetFPID(pcbnew.LIB_ID(lib,name))
    for p in fp.Pads():
        if p.GetNumber() in padnets: p.SetNet(nets[padnets[p.GetNumber()]])
    b.Add(fp); return fp
XT=("Connector_AMASS","AMASS_XT60PW-M_1x02_P7.20mm_Horizontal")
X0,Y0,W,H=100,100,95,60
J1=place(*XT,"J1","BATT IN",115.5,136,90,{"1":"GND","2":"/VBAT_RAW"})
J2=place(*XT,"J2","OUT1 JETSON",179.5,112.5,270,{"1":"GND","2":"/VOUT"})
J3=place(*XT,"J3","OUT2 OpenRB",179.5,135.5,270,{"1":"GND","2":"/VOUT"})
F1=place("Fuse","FuseHolder_Blade_ATO_Littelfuse_FLR_178.6165","F1","ATO 15A",127,127.5,0,{"1":"/VBAT_RAW","2":"/VBAT_F"})
Q1=place("Package_TO_SOT_SMD","TO-252-2","Q1","IPD042P03L3",152,128,0,{"1":"/GATE","2":"/VOUT","3":"/VBAT_F"})
R2=place("Resistor_SMD","R_1206_3216Metric","R2","47k",141,118,0,{"1":"/VBAT_F","2":"/GATE"})
ZD1=place("Diode_SMD","D_SOD-123","ZD1","15V",141,114,0,{"1":"/VBAT_F","2":"/GATE"})
R3=place("Resistor_SMD","R_1206_3216Metric","R3","4.7k",146.96,110,90,{"1":"/GATE","2":"/PWR_SW"})
SW1=place("__PRJ__","SW_Slide_SPDT_SS12D00_P2.54mm","SW1","SS-12D00",157.5,104.5,180,{"1":"GND","2":"/PWR_SW"})
J4=place("Connector_JST","JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical","J4","EXT SW",166,105,0,{"1":"/PWR_SW","2":"GND"})
C1=place("Capacitor_THT","CP_Radial_D12.5mm_P5.00mm","C1","1000uF 25V",163,124,0,{"1":"/VOUT","2":"GND"})
R1=place("Resistor_THT","R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal","R1","4.7k",154,151,0,{"1":"/VOUT","2":"Net-(D1-A)"})
D1=place("LED_THT","LED_D3.0mm","D1","GREEN",168,151,180,{"1":"GND","2":"Net-(D1-A)"})
for i,(x,y) in enumerate([(104,104),(191,104),(104,156),(191,156)]):
    place("MountingHole","MountingHole_3.2mm_M3","H%d"%(i+1),"M3",x,y,0,{})
for fp in b.GetFootprints():
    if fp.GetReference().startswith('H') or fp.GetReference()=='J4': fp.Reference().SetVisible(False)
for pd in Q1.Pads():
    if pd.GetNumber() in ('2','3'): pd.SetZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
REFPOS={"J1":(111,143),"J2":(170,116),"J3":(170,139),"F1":(127,135),"Q1":(152,133.5),"C1":(165.5,116),"R1":(157.8,148.3),"D1":(166.7,154.5),"R2":(136.6,118),"ZD1":(136.6,114),"R3":(144,110),"SW1":(157.5,110.2),"J4":(167.25,109.2)}
for fp in b.GetFootprints():
    k=fp.GetReference()
    if k in REFPOS:
        fp.Reference().SetTextAngleDegrees(-fp.GetOrientationDegrees()); fp.Reference().SetPosition(P(*REFPOS[k]))
        if k in ("R2","ZD1","R3"): fp.Reference().SetTextSize(VECTOR2I(M(0.8),M(0.8))); fp.Reference().SetTextThickness(M(0.12))
def trk(pts,net,w,layer=pcbnew.F_Cu):
    for a,c in zip(pts,pts[1:]):
        t=pcbnew.PCB_TRACK(b); t.SetStart(P(*a)); t.SetEnd(P(*c)); t.SetWidth(M(w)); t.SetLayer(layer); t.SetNet(nets[net]); b.Add(t)
def pp(fp,n): v=fp.FindPadByNumber(n).GetPosition(); return (pcbnew.ToMM(v.x),pcbnew.ToMM(v.y))
g=pp(Q1,"1")
trk([g,(g[0],118),pp(R2,"2")],"/GATE",0.5)
trk([(g[0],118),(g[0],114),pp(ZD1,"2")],"/GATE",0.5)
trk([(g[0],114),pp(R3,"1")],"/GATE",0.5)
r3b=pp(R3,"2"); s2=pp(SW1,"2")
trk([r3b,(r3b[0],107.5),(s2[0],107.5),s2],"/PWR_SW",0.5)
j4=pp(J4,"1")
trk([s2,(s2[0],107.5),(j4[0],107.5),j4],"/PWR_SW",0.5,pcbnew.B_Cu)
# outline with rounded corners r=3
def seg(a,c):
    s=pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(M(0.1)); s.SetStart(P(*a)); s.SetEnd(P(*c)); b.Add(s)
def arc(c,st,ang):
    s=pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_ARC); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(M(0.1)); s.SetCenter(P(*c)); s.SetStart(P(*st)); s.SetArcAngleAndEnd(pcbnew.EDA_ANGLE(ang,pcbnew.DEGREES_T)); b.Add(s)
r=3;x1,y1,x2,y2=X0,Y0,X0+W,Y0+H
seg((x1+r,y1),(x2-r,y1)); seg((x2,y1+r),(x2,y2-r)); seg((x2-r,y2),(x1+r,y2)); seg((x1,y2-r),(x1,y1+r))
arc((x2-r,y1+r),(x2-r,y1),90); arc((x2-r,y2-r),(x2,y2-r),90); arc((x1+r,y2-r),(x1+r,y2),90); arc((x1+r,y1+r),(x1,y1+r),90)
# LED trace (top)
trk([pp(R1,"2"),pp(D1,"2")],"Net-(D1-A)",0.5)
def zone(net,layer,pts,prio):
    z=pcbnew.ZONE(b); z.SetLayer(layer); z.SetNet(nets[net]); z.SetAssignedPriority(prio)
    ol=z.Outline(); ol.NewOutline()
    for p in pts: ol.Append(M(p[0]),M(p[1]))
    z.SetLocalClearance(M(0.5)); z.SetMinThickness(M(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(M(0.5)); z.SetThermalReliefSpokeWidth(M(2.0))
    z.SetIsFilled(False); b.Add(z); return z
m=0.5
zone("/VBAT_RAW",pcbnew.F_Cu,[(x1+m,y1+m),(133.2,y1+m),(133.2,y2-m),(x1+m,y2-m)],1)
zone("/VBAT_F",pcbnew.F_Cu,[(134,y1+m),(149.2,y1+m),(149.2,y2-m),(134,y2-m)],1)
zv=zone("/VOUT",pcbnew.F_Cu,[(149.8,y1+m),(x2-m,y1+m),(x2-m,y2-m),(149.8,y2-m)],1)
zg=zone("GND",pcbnew.B_Cu,[(x1+m,y1+m),(x2-m,y1+m),(x2-m,y2-m),(x1+m,y2-m)],0)
# DPAK tab: solid connection for heat
# silkscreen texts
def txt(s,x,y,size=1.5,layer=pcbnew.F_SilkS,rot=0):
    t=pcbnew.PCB_TEXT(b); t.SetText(s); t.SetPosition(P(x,y)); t.SetLayer(layer)
    t.SetTextSize(VECTOR2I(M(size),M(size))); t.SetTextThickness(M(size*0.15)); t.SetTextAngleDegrees(rot)
    if layer==pcbnew.B_SilkS: t.SetMirrored(True)
    b.Add(t)
txt("3S POWER DIST v1.2",165,157.5,1.5)
txt("BATT IN 3S",109,121,1.2)
txt("OUT1 JETSON",180,106,1.0)
txt("OUT2 OpenRB",180,129,1.0)
txt("FUSE ATO 15A",133.4,122,1.2)
txt("ON",172,151,1.0)
txt("POWER",157.5,112.6,1.2)
txt("OFF",154.6,101.4,0.8)
txt("ON",160.4,101.4,0.8)
txt("J4 EXT SW",167.25,110,0.9)
txt("FAB: 2 layer, 1.6mm FR4, 2oz (70um) outer copper, HASL, green mask",142,163,1.2,pcbnew.Cmts_User)
txt("2oz Cu / max 15A",130,157.5,1.0,pcbnew.B_SilkS)
# fill & save
b.Save(OUT+"/power_board.kicad_pcb")
b=pcbnew.LoadBoard(OUT+"/power_board.kicad_pcb")
b.BuildConnectivity()
filler=pcbnew.ZONE_FILLER(b); filler.Fill(b.Zones())
pcbnew.SaveBoard(OUT+"/power_board.kicad_pcb",b)
print("saved")
