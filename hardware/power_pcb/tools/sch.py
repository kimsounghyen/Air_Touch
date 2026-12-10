import uuid, json, sys
SYM="/usr/share/kicad/symbols/"
OUT=sys.argv[1]
def U(): return str(uuid.uuid4())
def getsym(lib,name):
    t=open(SYM+lib+".kicad_sym").read()
    i=t.find('\n  (symbol "%s"'%name)+1
    d=0;j=i
    while True:
        c=t[j]
        if c=='(':d+=1
        elif c==')':
            d-=1
            if d==0:break
        j+=1
    s=t[i:j+1]
    return s.replace('(symbol "%s"'%name,'(symbol "%s:%s"'%(lib,name),1)
ROOT=U()
libs=[("Connector_Generic","Conn_01x02"),("Device","Fuse"),("Device","C_Polarized"),("Device","LED"),("Device","R"),("Device","Q_PMOS_GDS"),("Device","D_Zener"),("Switch","SW_SPDT"),("power","GND"),("power","PWR_FLAG"),("Mechanical","MountingHole")]
items=[]
uuids={}
pwr=[0]
def eff(j="",hide=False):
    return '(effects (font (size 1.27 1.27))%s%s)'%((' (justify %s)'%j) if j else '',' hide' if hide else '')
def sym(lib_id,ref,val,fp,x,y,rot=0,mirror=None,refpos=None,valpos=None,pins=("1","2"),ds="~",extra=None):
    u=U(); uuids[ref]=u
    if ref.startswith("#"):
        pwr[0]+=1
    m=' (mirror %s)'%mirror if mirror else ''
    rp=refpos or (x,y-5); vp=valpos or (x,y+5)
    props=[('Reference',ref,rp,ref.startswith('#')),('Value',val,vp,False),('Footprint',fp,(x,y),True),('Datasheet',ds,(x,y),True)]
    if extra:
        for k,v in extra: props.append((k,v,(x,y),True))
    s='  (symbol (lib_id "%s") (at %.2f %.2f %d)%s (unit 1)\n    (in_bom %s) (on_board %s) (dnp no) (uuid %s)\n'%(lib_id,x,y,rot,m,'no' if ref.startswith('#') else 'yes','no' if ref.startswith('#PWR') or ref.startswith('#FLG') else 'yes',u)
    for k,v,(px,py),h in props:
        s+='    (property "%s" "%s" (at %.2f %.2f %d) %s)\n'%(k,v,px,py,(90 if rot in (90,270) else 0),eff('',h))
    for p in pins: s+='    (pin "%s" (uuid %s))\n'%(p,U())
    s+='    (instances (project "power_board" (path "/%s" (reference "%s") (unit 1))))\n  )\n'%(ROOT,ref)
    items.append(s)
def wire(*pts):
    for a,b in zip(pts,pts[1:]):
        items.append('  (wire (pts (xy %.2f %.2f) (xy %.2f %.2f)) (stroke (width 0) (type default)) (uuid %s))\n'%(a[0],a[1],b[0],b[1],U()))
def junc(x,y): items.append('  (junction (at %.2f %.2f) (diameter 0) (color 0 0 0 0) (uuid %s))\n'%(x,y,U()))
def label(t,x,y): items.append('  (label "%s" (at %.2f %.2f 0) (fields_autoplaced) %s (uuid %s))\n'%(t,x,y,eff('left bottom'),U()))
def text(t,x,y,size=1.27):
    items.append('  (text "%s" (at %.2f %.2f 0) (effects (font (size %s %s)) (justify left top)) (uuid %s))\n'%(t,x,y,size,size,U()))
n=[0]
def gnd(x,y):
    n[0]+=1; sym("power:GND","#PWR0%d"%n[0],"GND","",x,y,pins=("1",),refpos=(x,y+6.35),valpos=(x,y+3.81))
f=[0]
def flag(x,y,rot=0):
    f[0]+=1
    if rot: sym("power:PWR_FLAG","#FLG0%d"%f[0],"PWR_FLAG","",x,y,rot=rot,pins=("1",),refpos=(x+8,y+2),valpos=(x+8,y))
    else: sym("power:PWR_FLAG","#FLG0%d"%f[0],"PWR_FLAG","",x,y,pins=("1",),refpos=(x,y-1.9),valpos=(x,y-4.4))

XT="Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal"
sym("Connector_Generic:Conn_01x02","J1","XT60PW-M (BATT IN)",XT,50.8,91.44,rot=180,refpos=(48.26,83.82),valpos=(48.26,80.01),extra=[("Note","pin1=-, pin2=+")])
sym("Device:Fuse","F1","ATO blade 15A",'Fuse:FuseHolder_Blade_ATO_Littelfuse_FLR_178.6165',87.63,88.9,rot=90,refpos=(87.63,83.82),valpos=(87.63,80.01),extra=[("Holder","Littelfuse 178.6165.0002")])
sym("Device:Q_PMOS_GDS","Q1","IPD042P03L3 G",'Package_TO_SOT_SMD:TO-252-2',121.92,91.44,rot=90,mirror="y",refpos=(121.92,80.01),valpos=(121.92,83.82),pins=("1","2","3"),extra=[("Spec","P-ch 30V 70A 4.2mOhm DPAK")])
sym("Device:R","R2","47k",'Resistor_SMD:R_1206_3216Metric',111.76,97.79,refpos=(116.84,96.52),valpos=(116.84,99.06))
sym("Device:D_Zener","ZD1","15V",'Diode_SMD:D_SOD-123',106.68,97.79,rot=270,refpos=(100.33,96.52),valpos=(100.33,99.06),extra=[("Part","MMSZ5245B")])
sym("Device:R","R3","4.7k",'Resistor_SMD:R_1206_3216Metric',121.92,105.41,refpos=(127,104.14),valpos=(127,106.68))
sym("Switch:SW_SPDT","SW1","Slide SPDT (SS-12D00)",'power_board:SW_Slide_SPDT_SS12D00_P2.54mm',127,114.3,refpos=(133.35,108.585),valpos=(150.495,119.38),pins=("1","2","3"),extra=[("LCSC","C2998803")])
items.append('  (no_connect (at 132.08 116.84) (uuid %s))\n'%U())
sym("Connector_Generic:Conn_01x02","J4","EXT PWR SW (XH 2P)",'Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical',127,127,refpos=(129.54,125.73),valpos=(140.97,129.54))
sym("Device:C_Polarized","C1","1000uF 25V",'Capacitor_THT:CP_Radial_D12.5mm_P5.00mm',142.24,100.33,refpos=(149.86,99.06),valpos=(149.86,101.6))
sym("Device:R","R1","4.7k",'Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal',162.56,100.33,refpos=(167.64,99.06),valpos=(167.64,101.6))
sym("Device:LED","D1","GREEN (ON)",'LED_THT:LED_D3.0mm',162.56,113.03,rot=90,refpos=(170.18,111.76),valpos=(170.18,114.3))
sym("Connector_Generic:Conn_01x02","J2","XT60PW-M (OUT1 Jetson)",XT,213.36,91.44,mirror="x",refpos=(215.9,88.9),valpos=(228.6,85.09))
sym("Connector_Generic:Conn_01x02","J3","XT60PW-M (OUT2 OpenRB-150)",XT,213.36,124.46,mirror="x",refpos=(215.9,121.92),valpos=(228.6,118.11))
for i,x in enumerate([50.8,66.04,81.28,96.52]):
    sym("Mechanical:MountingHole","H%d"%(i+1),"M3",'MountingHole:MountingHole_3.2mm_M3',x,152.4,pins=(),refpos=(x,147.32),valpos=(x,157.48))
wire((55.88,88.9),(63.5,88.9),(76.2,88.9),(83.82,88.9))
label("VBAT_RAW",63.5,88.9); flag(76.2,88.9); junc(76.2,88.9)
wire((91.44,88.9),(93.98,88.9),(99.06,88.9),(106.68,88.9),(111.76,88.9),(116.84,88.9))
label("VBAT_F",93.98,88.9); flag(99.06,88.9); junc(99.06,88.9); junc(106.68,88.9); junc(111.76,88.9)
wire((106.68,88.9),(106.68,93.98)); wire((111.76,88.9),(111.76,93.98))
wire((106.68,101.6),(111.76,101.6),(116.84,101.6),(121.92,101.6)); junc(111.76,101.6); junc(121.92,101.6)
label("GATE",114.3,101.6) if False else label("GATE",116.84,101.6)
wire((121.92,96.52),(121.92,101.6))
wire((121.92,109.22),(121.92,114.3),(121.92,121.92),(121.92,127)); junc(121.92,114.3)
label("PWR_SW",121.92,121.92)
wire((132.08,111.76),(137.16,111.76),(137.16,121.92)); gnd(137.16,121.92)
wire((121.92,129.54),(119.38,129.54),(119.38,134.62)); gnd(119.38,134.62)
wire((127,88.9),(132.08,88.9),(142.24,88.9),(162.56,88.9),(185.42,88.9),(208.28,88.9))
label("VOUT",132.08,88.9); junc(142.24,88.9); junc(162.56,88.9); junc(185.42,88.9)
wire((142.24,88.9),(142.24,96.52))
wire((162.56,88.9),(162.56,96.52))
wire((185.42,88.9),(185.42,121.92),(208.28,121.92))
wire((162.56,104.14),(162.56,109.22))
wire((162.56,116.84),(162.56,121.92)); gnd(162.56,121.92)
wire((142.24,104.14),(142.24,109.22)); gnd(142.24,109.22)
wire((55.88,91.44),(60.96,91.44),(60.96,96.52),(60.96,101.6)); gnd(60.96,101.6); flag(60.96,96.52,270); junc(60.96,96.52)
wire((208.28,91.44),(198.12,91.44),(198.12,101.6)); gnd(198.12,101.6)
wire((208.28,124.46),(198.12,124.46),(198.12,134.62)); gnd(198.12,134.62)

text("3S LiPo (11.1V nom / 12.6V max) power distribution board\\nBATT(XT60 F) -> J1 -> F1 blade fuse -> Q1 power switch -> J2 / J3 in parallel\\nWorst case load ~7-8A (Jetson ~4A + 2x XL430 stall 1.3A + OpenRB)\\nPCB: 2 layer, 2oz Cu, VBAT pours on Top, GND pour on Bottom",25.4,25.4,1.5)
text("Power switch: Q1 P-MOSFET high-side load switch after fuse.\\nSW1 or J4 closed -> GATE pulled low via R3 -> Vgs = -12.6*47k/51.7k = -11.5V -> ON (Rds 4.2mOhm, 0.3W @ 8A)\\nSW open -> R2 pulls GATE to source -> OFF. ZD1 clamps Vgs < 15V. SW only carries ~2.5mA.",120.65,142.24)
text("XT60 pin map (AMASS footprint): pad1 = -, pad2 = +\\nVerify against molded +/- marks on housing before soldering.",25.4,50.8)
text("C1: bulk cap, rides out motor-induced dips for Jetson.\\nD1/R1: ON LED (~2mA). C1, D1, R1 optional (DNP ok).",25.4,165.1)
text("J2 -> XT60(F)-DC5525(M) adapter -> Jetson Orin NX carrier (9-20V in)\\nJ3 -> OpenRB-150 VIN terminal (3.7-12.6V) -> 2x XL430-W250-T (6.5-12V)",25.4,175.26)

out='(kicad_sch (version 20230121) (generator eeschema)\n  (uuid %s)\n  (paper "A4")\n'%ROOT
out+='  (title_block (title "3S Power Distribution Board") (date "2026-12-10") (rev "1.2") (company "Autonomous Car Project") (comment 1 "Battery XT60 -> 15A ATO fuse -> P-MOSFET power switch -> 2x XT60 out"))\n'
out+='  (lib_symbols\n'+'\n'.join(getsym(l,nm) for l,nm in libs)+'\n  )\n'
out+=''.join(items)
out+='  (sheet_instances (path "/" (page "1")))\n)\n'
open(OUT+"/power_board.kicad_sch","w").write(out)
json.dump({"root":ROOT,"uuids":uuids},open(OUT+"/../gen/uuids.json","w"),indent=1)
print("ok",len(out))
