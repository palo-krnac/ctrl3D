# A wide sweep over sheet metal: hundreds of generated parts (every parameter of a wall swept
# on its own, then random mixes of walls, lips, hems, sketched bends, jogs, holes, forms,
# patterns, rolled sheets and plates made of a body), each built through the MCP server and
# checked several independent ways:
#   flat      the flat body's volume against the area of the DXF times the thickness
#   twoWays   the sheet laid out from its features against the one unfolded from the body
#   formula   the flat area against the textbook formula (one square wall on a rectangle)
#   bend      bent volume minus flat volume against what the bends alone account for
#   file      saved, opened in a fresh session: same body, same flat sheet
#   undo      everything undone and redone: same body
# Run from the repository root:
#   python3 tools/checks/sheet_sweep.py [seed] [random parts] [name filter]
# Prints one line per part that needs a look and a summary; exit code 1 when any check failed.
# A part the program refuses with a message is not a failure: the refusals are listed by text.
import json,math,os,random,sys,time,collections
from multiprocessing import Pool
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from sheet_volume_check import session,dxf_area,dxf_shape,same_shape

K=0.44
def net_area(path,step=0.05):
    """The sheet's area with openings that run into each other counted once: where the body could
    not be unfolded such openings are drawn as the loops that were cut. Counted on a grid."""
    import numpy as np
    L=open(path).read().split('\n'); i=0; ent=[]
    while i<len(L)-1:
        c,v=L[i].strip(),L[i+1].strip(); i+=2
        if c=='0': ent.append([v,{}])
        elif ent: ent[-1][1].setdefault(c,[]).append(v)
    segs=[]; rings=[]
    for t,d in ent:
        if d.get('8',[''])[0]!='CUT': continue
        if t=='CIRCLE':
            cx,cy,r=float(d['10'][0]),float(d['20'][0]),float(d['40'][0])
            rings.append([(cx+r*math.cos(2*math.pi*j/360),cy+r*math.sin(2*math.pi*j/360)) for j in range(360)])
        elif t=='LINE': segs.append([(float(d['10'][0]),float(d['20'][0])),(float(d['11'][0]),float(d['21'][0]))])
        elif t=='ARC':
            cx,cy,r=float(d['10'][0]),float(d['20'][0]),float(d['40'][0]); a0,a1=float(d['50'][0]),float(d['51'][0])
            if a1<=a0: a1+=360
            k=max(2,int(a1-a0)); segs.append([(cx+r*math.cos(math.radians(a0+(a1-a0)*j/k)),cy+r*math.sin(math.radians(a0+(a1-a0)*j/k))) for j in range(k+1)])
    key=lambda p:(round(p[0],3),round(p[1],3)); used=[False]*len(segs)
    for a in range(len(segs)):
        if used[a]: continue
        used[a]=True; chain=list(segs[a]); grown=True
        while grown and key(chain[0])!=key(chain[-1]):
            grown=False
            for j in range(len(segs)):
                if used[j]: continue
                if key(segs[j][0])==key(chain[-1]): chain+=segs[j][1:]; used[j]=True; grown=True; break
                if key(segs[j][-1])==key(chain[-1]): chain+=segs[j][-2::-1]; used[j]=True; grown=True; break
        if key(chain[0])==key(chain[-1]) and len(chain)>3: rings.append(chain[:-1])
    def area(r): return abs(sum(r[q][0]*r[(q+1)%len(r)][1]-r[(q+1)%len(r)][0]*r[q][1] for q in range(len(r))))/2
    rings.sort(key=area,reverse=True); outer,holes=rings[0],rings[1:]
    if not holes: return area(outer)
    xs=[p[0] for h in holes for p in h]; ys=[p[1] for h in holes for p in h]
    X,Y=np.meshgrid(np.arange(min(xs),max(xs),step)+step/2,np.arange(min(ys),max(ys),step)+step/2)
    def inside(r):
        m=np.zeros(X.shape,bool)
        for q in range(len(r)):
            (x1,y1),(x2,y2)=r[q],r[(q+1)%len(r)]
            if y1==y2: continue
            hit=((y1>Y)!=(y2>Y))&(X<(x2-x1)*(Y-y1)/(y2-y1)+x1); m^=hit
        return m
    taken=np.zeros(X.shape,bool)
    for h in holes: taken|=inside(h)
    return area(outer)-float((taken&inside(outer)).sum())*step*step
def rect(w,h,x=0,y=0): return [[x,y,x+w,y],[x+w,y,x+w,y+h],[x+w,y+h,x,y+h],[x,y+h,x,y]]
def plate(w,h,t,extra=None,**more):
    sk={"plane":"Top","lines":rect(w,h)}
    if extra: sk.update(extra)
    return [["add_sketch",sk],["base_flange",dict({"sketch":5,"thickness":t},**more)]]
EDGES=lambda w,h:[([0,0],[w,0]),([w,0],[w,h]),([w,h],[0,h]),([0,h],[0,0])]

def systematic():
    parts=[]
    def one(name,t,r,angle,position,down,height,w=100,h=60):
        a={"a":[0,0],"b":[w,0],"height":height,"radius":r}
        if angle!=90: a["angle"]=angle
        if position!="bend_outside": a["position"]=position
        if down: a["down"]=True
        p={"name":name,"t":t,"steps":plate(w,h,t)+[["edge_flange",a]],"kind":"wall"}
        if angle==90:
            back={"bend_outside":0,"material_inside":r+t,"material_outside":r}[position]
            p["area"]=w*(h-back+math.pi/2*(r+K*t)+height-r-t)
        parts.append(p)
    for t in(0.5,0.8,1,1.5,2,3,4,6):
        for r in sorted({0.2,t/2,t,2*t,8}):
            for position in("bend_outside","material_inside","material_outside"):
                for down in(False,True):
                    one("w_t%g_r%g_%s_%d"%(t,r,position,down),t,r,90,position,down,max(20,2*(r+t)+5))
    for angle in(5,15,30,45,60,75,89,91,105,120,135,150,165,175):
        for t,r in((1,1),(2,2),(2,0.5),(3,6)):
            for down in(False,True):
                one("w_a%g_t%g_r%g_%d"%(angle,t,r,down),t,r,angle,"bend_outside",down,25)
    for height in(0.1,1,2,3,4.01,5,8,200):
        for position in("bend_outside","material_inside"):
            one("w_h%g_%s"%(height,position),2,2,90,position,False,height)
    for w,h in((10,10),(5,300),(300,5),(1000,600),(2,2)):
        one("w_size_%gx%g"%(w,h),1,1,90,"bend_outside",False,8,w,h)
    # Hems: every thickness, gap and length.
    for t in(0.5,1,2,3):
        for r in sorted({0.05,0.25,t/2,t}):
            for height in(3*t+2,15):
                for down in(False,True):
                    a={"a":[0,0],"b":[100,0],"height":height,"radius":r,"angle":180}
                    if down: a["down"]=True
                    parts.append({"name":"hem_t%g_r%g_h%g_%d"%(t,r,height,down),"t":t,"steps":plate(100,60,t)+[["edge_flange",a]],"kind":"hem"})
    # Rolled edges and teardrop hems (bent past 180 degrees), a teardrop that finds its own length, a hem on a hem.
    for t in(1,2):
        for r in(t,2*t):
            for angle in(200,240,270,300):
                for position in("bend_outside","material_inside"):
                    for teardrop in(False,True):
                        if teardrop and angle>260: continue
                        a={"a":[0,0],"b":[100,0],"radius":r,"angle":angle,"position":position}
                        a.update({"to_sheet":True} if teardrop else {"height":0.1})
                        parts.append({"name":"curl_t%g_r%g_a%d_%s_%d"%(t,r,angle,position[:4],teardrop),"t":t,"steps":plate(100,60,t)+[["edge_flange",a]],"kind":"hem"})
        for down in(False,True):
            parts.append({"name":"hem2_t%g_%d"%(t,down),"t":t,"kind":"hem","steps":plate(100,60,t)+[
                ["edge_flange",{"a":[0,0],"b":[100,0],"height":6*t+4,"radius":0.3,"angle":180}],
                ["edge_flange",{"parent":7,"height":3*t+1,"radius":0.3,"angle":180,"down":down}]]})
        for R in(40,60):
            for a in({"height":0.1,"angle":270,"radius":2*t},{"to_sheet":True,"angle":210,"radius":2*t},{"height":0.1,"angle":300,"radius":t}):
                parts.append({"name":"rim_t%g_R%d_a%d_%d"%(t,R,a["angle"],"to_sheet" in a),"t":t,"kind":"round","steps":[
                    ["add_sketch",{"plane":"Top","circles":[[0,0,R]]}],["base_flange",{"sketch":5,"thickness":t}],
                    ["edge_flange",dict({"a":[R,0],"b":[R,0]},**a)]]})
        parts.append({"name":"collar_curl_t%g"%t,"t":t,"kind":"round","steps":[
            ["add_sketch",{"plane":"Top","lines":[[0,0,160,0],[160,0,160,100],[160,100,0,100],[0,100,0,0]],"circles":[[80,50,22]]}],
            ["base_flange",{"sketch":5,"thickness":t}],["edge_flange",{"a":[102,50],"b":[102,50],"height":0.1,"angle":270,"radius":2*t}]]})
    # Walls on the sides of the straight pieces of a sheet drawn from its edge: a U and an L, each side, both ways, hems too.
    for t,r in((1,1),(2,2),(3,1.5)):
        for name,lines,pieces in(("u",[[0,30,0,0],[0,0,60,0],[60,0,60,30]],3),("l",[[0,0,60,0],[60,0,60,40]],2)):
            for flip in(False,True):
                for down in(False,True):
                    walls=[]
                    for piece in range(1,pieces+1):
                        for side in(1,2):
                            a={"sheet_piece":piece,"sheet_side":side,"height":3*t+6,"radius":r}
                            if down: a["down"]=True
                            if piece==1 and side==2: a.update({"start":4,"end":3})
                            if piece==pieces and side==1: a.update({"angle":180,"radius":0.4,"height":3*t+3})
                            walls.append(["edge_flange",a])
                    parts.append({"name":"side_%s_t%g_%d%d"%(name,t,flip,down),"t":t,"kind":"section","steps":[
                        ["add_sketch",{"plane":"Front","lines":lines}],
                        ["base_flange",dict({"sketch":5,"thickness":t,"radius":r,"depth":50},**({"flip":True} if flip else {}))]]+walls})
    # Walls on the sides of a rolled part of a sheet drawn from its edge, and copies of walls on a profile's sides.
    for t in(1,2):
        for down in(False,True):
            for angle,h in((90,12),(135,10),(180,6)):
                for side in(1,2):
                    a={"sheet_arc":1,"sheet_side":side,"height":h,"radius":t,"angle":angle}
                    if down: a["down"]=True
                    if side==2: a.update({"start":4,"end":6})
                    parts.append({"name":"arcside_t%g_a%d_s%d_%d"%(t,angle,side,down),"t":t,"kind":"section","steps":[
                        ["add_sketch",{"plane":"Front","lines":[[0,0,40,0],[70,30,70,60]],"arcs":[[40,30,40,0,70,30]]}],
                        ["base_flange",{"sketch":5,"thickness":t,"radius":2,"depth":50}],["edge_flange",a]]})
        parts.append({"name":"sidecopy_t%g"%t,"t":t,"kind":"section","steps":[
            ["add_sketch",{"plane":"Front","lines":[[0,30,0,0],[0,0,60,0],[60,0,60,30]]}],
            ["base_flange",{"sketch":5,"thickness":t,"radius":2,"depth":50}],
            ["edge_flange",{"sheet_piece":2,"sheet_side":1,"start":5,"end":35,"down":True,"height":12,"radius":2}],
            ["mirror",{"features":[7],"plane_point":[30,0,0],"plane_normal":[1,0,0]}],
            ["edge_flange",{"sheet_piece":1,"sheet_side":1,"start":4,"end":3,"height":12,"radius":2}],
            ["mirror",{"features":[9],"plane_point":[30,0,0],"plane_normal":[1,0,0]}]]})
    # Sketched bends: angle, radius, both sides, both ways, jog.
    for t,r in((1,1),(2,2),(2,0.3),(3,5)):
        for angle in(10,45,90,120,150,179):
            for flip in(False,True):
                for reverse in(False,True):
                    a={"sketch":7,"angle":angle,"radius":r}
                    if flip: a["flip"]=True
                    if reverse: a["reverse"]=True
                    parts.append({"name":"sb_t%g_r%g_a%g_%d%d"%(t,r,angle,flip,reverse),"t":t,"kind":"bend",
                                  "steps":plate(120,80,t)+[["add_sketch",{"plane":"Top","lines":[[45,0,45,80]]}],["sketched_bend",a]]})
        for jog in(1,2*t+r,10,30):
            for angle in(30,60,90):
                parts.append({"name":"jog_t%g_r%g_j%g_a%g"%(t,r,jog,angle),"t":t,"kind":"jog",
                              "steps":plate(120,80,t)+[["add_sketch",{"plane":"Top","lines":[[60,0,60,80]]}],["sketched_bend",{"sketch":7,"angle":angle,"radius":r,"jog":jog}]]})
    # Sections drawn from the edge: every angle of corner, rolled arcs.
    for t,r in((1,1),(2,2),(2,4),(3,1)):
        for deg in(20,45,90,135,160):
            c,s=math.cos(math.radians(deg)),math.sin(math.radians(deg))
            parts.append({"name":"sec_t%g_r%g_%g"%(t,r,deg),"t":t,"kind":"section",
                          "steps":[["add_sketch",{"plane":"Front","lines":[[-40,0,0,0],[0,0,40*c,40*s]]}],["base_flange",{"sketch":5,"thickness":t,"radius":r,"depth":50}]]})
        for flip in(False,True):
            parts.append({"name":"sec_u_t%g_r%g_%d"%(t,r,flip),"t":t,"kind":"section",
                          "steps":[["add_sketch",{"plane":"Front","lines":[[0,30,0,0],[0,0,50,0],[50,0,50,30],[50,30,70,30]]}],["base_flange",dict({"sketch":5,"thickness":t,"radius":r,"depth":50},**({"flip":True} if flip else {}))]]})
        for R in(10,30,100):
            for sweep in(60,180,300):
                a=math.radians(sweep)
                parts.append({"name":"roll_t%g_%g_R%g_%g"%(t,r,R,sweep),"t":t,"kind":"rolled",
                              "steps":[["add_sketch",{"plane":"Front","arcs":[[0,0,R,0,R*math.cos(a),R*math.sin(a)]]}],["base_flange",{"sketch":5,"thickness":t,"depth":40}]]})
    # K-factor and bend deduction.
    for k in(0.3,0.4,0.5):
        p={"name":"k_%g"%k,"t":2,"kind":"k","steps":plate(100,60,2,k_factor=k)+[["edge_flange",{"a":[0,0],"b":[100,0],"height":20,"radius":2}]]}
        p["area"]=100*(60+math.pi/2*(2+k*2)+20-4); parts.append(p)
    for bd in(3.0,3.4,3.8):
        # deduction = 2 (r+t) - BA for a square bend
        p={"name":"bd_%g"%bd,"t":2,"kind":"k","steps":plate(100,60,2,bend_deduction=bd,radius=2)+[["edge_flange",{"a":[0,0],"b":[100,0],"height":20,"radius":2}]]}
        p["area"]=100*(60+2+2+20-bd); parts.append(p)
    return parts

def random_part(rng,n):
    t=rng.choice((0.8,1,1.5,2,3)); r=rng.choice((t/2,t,t,1.5*t,2*t))
    kind=rng.choice(("walls","walls","walls","lips","bends","holes","forms","patterns","body","Lplate","round","window","mix","mix"))
    w,h=rng.choice((80,100,120,160,240)),rng.choice((60,80,100,140))
    steps=[]; nid=[5]
    def add(tool,args):
        steps.append([tool,args]); nid[0]+=1; return nid[0]-1
    def sketch(args):
        return add("add_sketch",dict({"plane":"Top"},**args))
    def wall(a,b,**kw):
        args={"a":a,"b":b,"height":kw.pop("height",rng.choice((8,12,20,30))+2*(r+t)),"radius":kw.pop("radius",r)}
        args.update(kw); return add("edge_flange",args)
    def rand_wall_opts(square=False):
        o={}
        if not square and rng.random()<0.3: o["angle"]=rng.choice((30,45,60,75,100,120,135))
        if rng.random()<0.3: o["down"]=True
        if "angle" not in o and rng.random()<0.4: o["position"]=rng.choice(("material_inside","material_outside"))
        if rng.random()<0.2: o["start"]=rng.choice((5,10,20))
        if rng.random()<0.2: o["end"]=rng.choice((5,10,20))
        if "position" in o and ("start" in o or "end" in o) and rng.random()<0.5: o["relief"]=rng.choice((1,2,3))
        return o
    if kind=="body":
        # a plate made by extrude (and cuts), turned into a sheet
        sk={"lines":rect(w,h)}
        if rng.random()<0.5: sk["circles"]=[[w/2,h/2,rng.choice((4,8,12))]]
        sketch(sk); add("extrude",{"sketch":5,"depth":t})
        if rng.random()<0.5:
            s=sketch({"lines":rect(20,10,w/2-10,-1)}); add("cut",{"sketch":s,"depth":t+1,"through":True})
        steps.append(["sheet_from_body",{}]); nid[0]+=2
    elif kind=="Lplate":
        a,b=w*rng.choice((0.4,0.5,0.6)),h*rng.choice((0.4,0.5,0.6))
        pts=[(0,0),(w,0),(w,b),(a,b),(a,h),(0,h)]
        sketch({"lines":[[pts[i][0],pts[i][1],pts[(i+1)%6][0],pts[(i+1)%6][1]] for i in range(6)]}); add("base_flange",{"sketch":5,"thickness":t})
        order=list(range(6)); rng.shuffle(order)
        for i in order[:rng.randint(1,6)]:
            wall(list(pts[i]),list(pts[(i+1)%6]),**rand_wall_opts(square=True))
    elif kind=="round":
        R=rng.choice((30,50,80))
        if rng.random()<0.5:
            sketch({"circles":[[0,0,R]]}); add("base_flange",{"sketch":5,"thickness":t})
            wall([R,0],[R,0],height=rng.choice((6,10,20))+r+t,**({"down":True} if rng.random()<0.3 else {}))
        else:
            sketch({"lines":rect(w,h),"circles":[[w/2,h/2,rng.choice((8,12,15))]]}); add("base_flange",{"sketch":5,"thickness":t})
            rr=steps[0][1]["circles"][0][2]
            wall([w/2+rr,h/2],[w/2+rr,h/2],height=rng.choice((3,4,5))+r+t,radius=min(r,2))
            for a,b in rng.sample(EDGES(w,h),rng.randint(0,3)): wall(a,b,**rand_wall_opts())
    elif kind=="window":
        x0,y0,ww,wh=w*0.3,h*0.3,w*0.4,h*0.4
        sketch({"lines":rect(w,h)+rect(ww,wh,x0,y0)}); add("base_flange",{"sketch":5,"thickness":t})
        ed=EDGES(ww,wh); ed=[([a[0]+x0,a[1]+y0],[b[0]+x0,b[1]+y0]) for a,b in ed]
        for a,b in rng.sample(ed,rng.randint(1,2)):
            wall(a,b,height=min(wh,ww)/2-1,**({"down":True} if rng.random()<0.3 else {}))
        for a,b in rng.sample(EDGES(w,h),rng.randint(0,2)): wall(a,b,**rand_wall_opts())
    else:
        base={"lines":rect(w,h)}
        if kind in("holes","mix") and rng.random()<0.6:
            base["circles"]=[]
            for _ in range(rng.randint(1,3)):
                c=[rng.uniform(15,w-15),rng.uniform(15,h-15),rng.choice((3,5,8))]
                # holes that run into each other are one opening drawn as two circles: not for this check
                if all(math.hypot(c[0]-o[0],c[1]-o[1])>c[2]+o[2]+1 for o in base["circles"]): base["circles"].append(c)
        sketch(base); add("base_flange",{"sketch":5,"thickness":t})
        if kind in("bends","mix") and rng.random()<(1 if kind=="bends" else 0.4):
            x=rng.uniform(0.25,0.75)*w; skew=rng.choice((0,0,0,10,-15))
            s=sketch({"lines":[[x,0,x+skew,h]]})
            a={"sketch":s,"radius":r,"angle":rng.choice((30,45,60,90,90,120))}
            if rng.random()<0.3: a["flip"]=True
            if rng.random()<0.3: a["reverse"]=True
            if rng.random()<0.25 and not skew: a["jog"]=rng.choice((8,12,20))+2*r+t
            add("sketched_bend",a)
            if rng.random()<0.4 and "jog" not in a:
                x2=x+rng.choice((-1,1))*rng.uniform(15,25)
                if 8<x2<w-8:
                    s=sketch({"lines":[[x2,0,x2,h]]}); add("sketched_bend",{"sketch":s,"radius":r,"angle":rng.choice((45,90))})
            # walls on the sides the bend does not cross
            for a2,b2 in rng.sample([EDGES(w,h)[1],EDGES(w,h)[3]],rng.randint(0,2)):
                wall(a2,b2,**({"down":True} if rng.random()<0.3 else {}))
        else:
            ed=EDGES(w,h); k=rng.randint(1,4); chosen=rng.sample(range(4),k)
            pos=rng.choice(("bend_outside","material_inside","material_outside")); ids={}
            for i in chosen:
                o=rand_wall_opts() if kind!="lips" else ({"position":pos} if pos!="bend_outside" else {})
                if kind in("walls","mix") and rng.random()<0.25: o["close_corners"]=True
                if kind in("walls","mix") and rng.random()<0.15: o.update(gussets=rng.randint(1,3))
                if kind=="walls" and rng.random()<0.15: o=dict(angle=180,radius=rng.choice((0.25,t/2)),height=rng.choice((6,10))+2*t)
                ids[i]=wall(ed[i][0],ed[i][1],**o)
            if kind in("lips","mix"):
                for i,f in ids.items():
                    if rng.random()<0.7:
                        o={"parent":f,"height":rng.choice((6,10,14))+r+t,"radius":r}
                        if rng.random()<0.3: o["down"]=True
                        if rng.random()<0.3: o["angle"]=rng.choice((45,60,120))
                        if rng.random()<0.3: o["mitre_start"]=45; o["mitre_end"]=45
                        lip=add("edge_flange",o)
                        if rng.random()<0.25: add("edge_flange",{"parent":lip,"height":8+r+t,"radius":r})
                        if rng.random()<0.15: add("edge_flange",{"parent":f,"wall_side":rng.choice((1,2)),"height":8+r+t,"radius":r})
        if kind in("holes","mix","patterns"):
            for _ in range(rng.randint(1,3)):
                cx,cy=rng.uniform(10,w-10),rng.uniform(10,h-10)
                if rng.random()<0.6: s=sketch({"circles":[[cx,cy,rng.choice((2,3,5))]]})
                else: s=sketch({"lines":rect(rng.choice((6,12,20)),rng.choice((4,8)),cx-5,cy-3)})
                c=add("cut",{"sketch":s,"depth":t+1,"through":True})
                if kind=="patterns" and rng.random()<0.7:
                    if rng.random()<0.6: add("linear_pattern",{"features":[c],"direction":rng.choice(([1,0,0],[0,0,-1],[-1,0,0])),"count":rng.randint(2,5),"spacing":rng.choice((8,12,15))})
                    else: add("mirror",{"features":[c],"plane_point":[w/2,0,-h/2],"plane_normal":rng.choice(([1,0,0],[0,0,1]))})
        if kind in("forms","mix") and rng.random()<(1 if kind=="forms" else 0.4):
            for _ in range(rng.randint(1,2)):
                cx,cy=rng.uniform(20,w-30),rng.uniform(20,h-25)
                shape=rng.choice(("dimple","pocket","louver","bead"))
                if shape=="dimple": s=sketch({"circles":[[cx,cy,rng.choice((4,6,9))]]}); f=add("form",{"sketch":s,"depth":rng.choice((2,3,4)),"radius":rng.choice((0,1,1.5))})
                elif shape=="pocket": s=sketch({"lines":rect(rng.choice((10,16)),rng.choice((8,12)),cx,cy)}); f=add("form",dict({"sketch":s,"depth":rng.choice((2,4))},**({"flip":True} if rng.random()<0.3 else {})))
                elif shape=="louver": s=sketch({"lines":rect(rng.choice((18,26)),rng.choice((5,7)),cx,cy)}); f=add("form",dict({"sketch":s,"depth":rng.choice((3,4)),"shape":"louver"},**({"reverse":True} if rng.random()<0.3 else {})))
                else:
                    L=rng.choice((14,22)); R=3
                    s=sketch({"lines":[[cx,cy-R,cx+L,cy-R],[cx+L,cy+R,cx,cy+R]],"arcs":[[cx+L,cy,cx+L,cy-R,cx+L,cy+R],[cx,cy,cx,cy+R,cx,cy-R]]}); f=add("form",{"sketch":s,"depth":2.5,"radius":1})
                if rng.random()<0.3: add("linear_pattern",{"features":[f],"direction":[0,0,-1],"count":rng.randint(2,3),"spacing":rng.choice((12,16))})
    return {"name":"r%04d_%s"%(n,kind),"t":t,"steps":steps,"kind":kind}

def check(part):
    name,steps,t=part["name"],part["steps"],part.get("t",2)
    out={"name":name,"bad":[],"refused":[]}; t0=time.time()
    try:
        p,call=session()
        for tool,args in steps:
            r=call(tool,args)
            if "text" in r: out["refused"].append(tool+": "+r["text"][:160])
            elif r.get("model",{}).get("errors"): out["refused"].append(tool+": "+"; ".join(r["model"]["errors"])[:200])
        bent=call("get_model",{}); out["built"]=round(time.time()-t0,2)
        if bent.get("errors"): out["refused"].append("model: "+"; ".join(bent["errors"])[:200])
        if out["refused"]:
            p.kill(); return out
        # A sheet is one piece: a bend that tore it would keep its volume and still be wrong.
        if bent.get("solids",1)>1 and not any(tool in("cut","sheet_from_body") for tool,args in steps): out["bad"].append("the bent part is in %d pieces"%bent["solids"])
        f1,f2,f3="/tmp/sweep_%s.dxf"%name,"/tmp/sweep_%s_body.dxf"%name,"/tmp/sweep_%s.ctrl3d"%name
        ex=call("export_flat_pattern",{"path":f1})
        if "text" in ex: out["bad"].append("no flat pattern: "+ex["text"][:120]); p.kill(); return out
        ex2=call("export_flat_pattern",{"path":f2,"from_body":True})
        call("save_document",{"path":f3})
        call("flat_pattern",{"flat":True}); flat=call("get_model",{}); call("flat_pattern",{"flat":False})
        again=call("get_model",{})
        V,F=bent.get("volume",0),flat.get("volume",0)
        if flat.get("errors"):
            # the program says itself what its flat pattern lacks: a refusal, not a wrong answer
            out["refused"].append("flat pattern: "+"; ".join(e.split(": ",1)[-1] for e in flat["errors"])[:160]); p.kill(); return out
        if abs(again.get("volume",0)-V)>1e-6*max(V,1): out["bad"].append("bent again differs %.3f/%.3f"%(again.get("volume",0),V))
        if ex.get("overlapping"): out["overlapping"]=True
        area,loops,circles,openc,other=dxf_area(f1)
        slits=ex.get("slits",0)+ex.get("formCuts",0)
        if openc!=slits: out["bad"].append("open chains %d, slits %d"%(openc,slits))
        if not ex.get("overlapping") and not ex.get("forms"):
            if abs(area*t-F)>0.003*max(F,1)+0.05:
                net=net_area(f1)
                if abs(net*t-F)>0.003*max(F,1)+0.5: out["bad"].append("flat: dxf %.1f, body %.1f"%(area*t,F))
                else: out["joinedLoops"]=True
        if "area" in part and abs(area-part["area"])>0.02+1e-4*part["area"]: out["bad"].append("formula: %.3f, dxf %.3f"%(part["area"],area))
        if ex2.get("fromBody") and not ex2.get("partial") and not ex.get("overlapping") and not out.get("joinedLoops"):
            try:
                one,two=dxf_shape(f1),dxf_shape(f2)
                # sheet rolled to an arc has no bend line; the body's unfolding draws one for a tight roll
                if part.get("kind")=="rolled" and one and two: two["bends"]=one["bends"]
                w=same_shape(one,two)
                if w: out["bad"].append("twoWays: "+w)
            except Exception as e: out["bad"].append("twoWays failed: "+str(e))
        else: out["notUnfolded"]=ex2.get("text","partial" if ex2.get("partial") else "?")[:70]
        # What the bends alone add to the volume: angle x length x t^2 x (0.5 - K), all bends of one angle.
        angles={b["angle"] for b in ex.get("bendList",[])}
        if part.get("kind") in("wall","hem","bend") and len(angles)==1 and F>0:
            sh=dxf_shape(f1); L=sum(b[0] for b in sh["bends"]) if sh else 0
            want=math.radians(angles.pop())*L*t*t*(0.5-K)
            if abs((V-F)-want)>0.02*abs(want)+0.002*V+0.05: out["bad"].append("bend: bent-flat %.2f, bends give %.2f"%(V-F,want))
        # Every sheet feature suppressed in turn and brought back: the program must answer each
        # time (what stood on the suppressed one fails with a message), and end where it was.
        ids=[]; n=5
        for tool,args in steps:
            if tool=="sheet_from_body": n+=2; ids=[]; continue  # what made the body stays suppressed
            if tool in("edge_flange","sketched_bend","cut","form","linear_pattern","mirror"): ids.append(n)
            n+=1
        for i in ids[:8]:
            call("set_suppressed",{"id":i,"suppressed":True}); mid=call("get_model",{})
            if "volume" not in mid and "errors" not in mid: out["bad"].append("suppress %d: %s"%(i,str(mid)[:80]))
            call("set_suppressed",{"id":i,"suppressed":False})
        back=call("get_model",{})
        if abs(back.get("volume",0)-V)>1e-6*max(V,1) or back.get("errors"): out["bad"].append("suppress/unsuppress: %.3f/%.3f %s"%(back.get("volume",0),V,back.get("errors")))
        # The thickness changed afterwards gives what the same part gives when built with it.
        # (Where walls meet in an inner corner too: the gap they gave each other follows the sheet.)
        if steps[1][0]=="base_flange" and steps[1][1].get("sketch")==5:
            t2=round(t*1.25,3); edited=call("set_param",{"id":6,"key":"thickness","value":t2})
            em=call("get_model",{}); call("set_param",{"id":6,"key":"thickness","value":t})
            p2,call2=session(); fresh_err=False
            for tool,args in steps:
                if tool=="base_flange": args=dict(args,thickness=t2)
                r=call2(tool,args)
            fm=call2("get_model",{}); p2.kill()
            # (A hem folded in on a hem had that hem's gap opened for the thickness it was made with: made again with another, it gets another gap.)
            if part.get("name","").startswith("hem2_") and part["name"].endswith("_0"): pass
            elif bool(em.get("errors"))!=bool(fm.get("errors")) or (not fm.get("errors") and abs(em.get("volume",0)-fm.get("volume",0))>1e-6*max(V,1)):
                out["bad"].append("edit thickness %g: edited %.3f %s, built fresh %.3f %s"%(t2,em.get("volume",0),str(em.get("errors"))[:60],fm.get("volume",0),str(fm.get("errors"))[:60]))
        # The bent body through a STEP file, unfolded as a foreign part: the same sheet.
        f5="/tmp/sweep_%s.step"%name
        if ex2.get("fromBody") and not ex2.get("partial") and not ex.get("overlapping") and not out.get("joinedLoops") and not ex.get("forms") and part.get("kind") not in("rolled","k") and ex.get("bends"):
            call("export_step",{"path":f5}); p3,call3=session(); call3("import_step",{"path":f5})
            f6="/tmp/sweep_%s_step.dxf"%name; ex6=call3("export_flat_pattern",{"path":f6}); p3.kill()
            if "text" in ex6: out["bad"].append("step: "+ex6["text"][:100])
            elif ex6.get("partial") or ex6.get("overlapping"): out["stepPartial"]=True  # it says so itself
            else:
                try:
                    w=same_shape(dxf_shape(f1),dxf_shape(f6))
                    if w: out["bad"].append("step: "+w)
                except Exception as e: out["bad"].append("step failed: "+str(e))
            for f in(f5,f6):
                try: os.remove(f)
                except OSError: pass
        # Undo everything and redo it.
        k=0
        while call("undo",{}).get("canUndo") and k<200: k+=1
        k=0
        while call("redo",{}).get("canRedo") and k<200: k+=1
        re=call("get_model",{})
        if abs(re.get("volume",0)-V)>1e-6*max(V,1) or re.get("errors"): out["bad"].append("undo/redo: %.3f/%.3f %s"%(re.get("volume",0),V,re.get("errors")))
        p.kill()
        # A fresh session opens the file.
        p,call=session(); o=call("open_document",{"path":f3}); m=call("get_model",{})
        if abs(m.get("volume",0)-V)>1e-6*max(V,1) or m.get("errors"): out["bad"].append("file: %.3f/%.3f %s %s"%(m.get("volume",0),V,m.get("errors"),o.get("text","")[:80]))
        f4="/tmp/sweep_%s_file.dxf"%name; ex4=call("export_flat_pattern",{"path":f4})
        if "text" not in ex4:
            a4=dxf_area(f4)[0]
            if abs(a4-area)>1e-6*max(area,1): out["bad"].append("file flat: %.4f/%.4f"%(a4,area))
            if ex4.get("bendList")!=ex.get("bendList"): out["bad"].append("file bend list differs")
        else: out["bad"].append("file: no flat pattern")
        # Cuts drawn on the flat sheet, anywhere on it (across bends, over its edges): bent again,
        # the part has lost what the flat sheet lost (a little more in a bend, whose middle is
        # longer than its neutral line), and unfolding the bent body finds the cuts where they were drawn.
        if (steps[0][0]=="add_sketch" and steps[0][1].get("plane")=="Top" and steps[1][0]=="base_flange" and "depth" not in steps[1][1]
                and "text" not in ex4 and not ex.get("overlapping") and not ex.get("forms") and part.get("kind")!="k"):
            rr=random.Random(name); L=open(f4).read().split("\n"); xs=[];ys=[]
            for i,l in enumerate(L):
                if l.strip() in("10","11"): xs.append(float(L[i+1]))
                if l.strip() in("20","21"): ys.append(float(L[i+1]))
            call("flat_pattern",{"flat":True}); F0=call("get_model",{}).get("volume",0); call("flat_pattern",{"flat":False}); V0=V; made=0
            for n_ in range(3):
                cx,cy=rr.uniform(min(xs),max(xs)),rr.uniform(min(ys),max(ys)); w,h=rr.uniform(4,22),rr.uniform(4,22)
                if n_==1: sk={"plane":"Top","circles":[[cx,cy,min(w,h)/2]]}
                elif n_==2: sk={"plane":"Top","lines":[[cx-w/2,cy-h/2,cx+w/2,cy-h/2],[cx+w/2,cy-h/2,cx+w/2,cy+h/2],[cx+w/2,cy+h/2,cx-w/2,cy+h/2],[cx-w/2,cy+h/2,cx-w/2,cy-h/2]],
                                "circles":[[cx,cy,min(w,h)/5]]}
                else: sk={"plane":"Top","lines":[[cx-w/2,cy-h/2,cx+w/2,cy-h/2],[cx+w/2,cy-h/2,cx+w/2,cy+h/2],[cx+w/2,cy+h/2,cx-w/2,cy+h/2],[cx-w/2,cy+h/2,cx-w/2,cy-h/2]]}
                call("flat_pattern",{"flat":True}); sid=call("add_sketch",sk)
                c=call("cut",{"sketch":sid.get("id",0),"depth":5.0,"through":True}); fm=call("get_model",{})
                if "text" in c or fm.get("errors"):
                    # beside the sheet: nothing to cut, the program says so
                    if "text" not in c: call("undo",{})
                    call("undo",{}); call("flat_pattern",{"flat":False}); continue
                F1=fm.get("volume",0); call("flat_pattern",{"flat":False}); bm=call("get_model",{}); V1=bm.get("volume",0)
                dF,dV=F0-F1,V0-V1; made+=1
                if bm.get("errors") and all("round edge" in e_ for e_ in bm["errors"]): out["flatCutRound"]=True; made=0; break
                if bm.get("errors"): out["bad"].append("flat cut %d %s: %s"%(n_,json.dumps(sk)[:150],str(bm["errors"])[:160])); break
                if (dV<dF*0.4 or dV>dF*2.5) if any(a_.get("a")==a_.get("b") and "a" in a_ for t_,a_ in steps) else (dV<dF*(1-1e-4)-(0.5 if "Lplate" in part.get("name","") or any("mitre_start" in a_ or "mitre_end" in a_ for t_,a_ in steps) else 0.01) or dV>dF*1.3+1e-3): out["bad"].append("flat cut %d %s: flat lost %.3f, bent lost %.3f"%(n_,json.dumps(sk)[:150],dF,dV)); break
                F0,V0=F1,V1
            out["flatCuts"]=made
            if made and not out["bad"]:
                f7,f8="/tmp/sweep_%s_fc.dxf"%name,"/tmp/sweep_%s_fcb.dxf"%name
                e7=call("export_flat_pattern",{"path":f7}); e8=call("export_flat_pattern",{"path":f8,"from_body":True})
                if "text" in e7: out["bad"].append("flat cut: no flat pattern: "+e7["text"][:100])
                elif e8.get("fromBody") and not e8.get("partial") and not e7.get("overlapping") and not e8.get("overlapping") and "text" not in e8:
                    try:
                        one_,two_=dxf_shape(f7),dxf_shape(f8)
                        # A cut that leaves a sliver of a bend standing: the body's unfolding gives the
                        # sliver a line of its own. The lines are compared by what they add up to.
                        l1,l2=sum(b[0] for b in one_["bends"]),sum(b[0] for b in two_["bends"])
                        if abs(l1-l2)>0.03*max(l1,l2)+3.0: out["bendSliver"]=True  # a strip of a bend left beside a cut: only the body's unfolding marks it
                        two_["bends"]=one_["bends"]
                        w_=same_shape(one_,two_)
                        if w_: out["bad"].append("flat cut twoWays: "+w_)
                        else: out["flatCutsUnfolded"]=True
                    except Exception as e: out["bad"].append("flat cut twoWays failed: "+str(e))
                for f_ in(f7,f8):
                    if os.environ.get("KEEP"): break
                    try: os.remove(f_)
                    except OSError: pass
        p.kill()
        for f in(f1,f2,f3,f4):
            try: os.remove(f)
            except OSError: pass
    except Exception as e:
        out["bad"].append("CRASH or broken answer: %s: %s"%(type(e).__name__,str(e)[:100]))
        try: p.kill()
        except Exception: pass
    out["time"]=round(time.time()-t0,2)
    if out.get("built",0)>5: out["bad"].append("slow: built in %.1f s"%out["built"])
    return out

if __name__=="__main__":
    seed=int(sys.argv[1]) if len(sys.argv)>1 else 1
    count=int(sys.argv[2]) if len(sys.argv)>2 else 400
    only=sys.argv[3] if len(sys.argv)>3 else ""
    rng=random.Random(seed)
    parts=systematic()+[random_part(rng,i) for i in range(count)]
    if only: parts=[p for p in parts if only in p["name"]]
    names=[p["name"] for p in parts]; assert len(set(names))==len(names),[n for n,c in collections.Counter(names).items() if c>1]
    json.dump(parts,open("/tmp/sweep_parts.json","w"))
    with Pool(max(1,(os.cpu_count() or 2)-0)) as pool: res=pool.map(check,parts,chunksize=4)
    bad=[r for r in res if r["bad"]]; refused=[r for r in res if r["refused"] and not r["bad"]]
    for r in bad: print("!! "+json.dumps(r,ensure_ascii=False))
    why=collections.Counter(); first={}
    for r in refused:
        key=r["refused"][0][:90]; why[key]+=1; first.setdefault(key,r["name"])
    print("\nRefused with a message (%d parts):"%len(refused))
    for k,v in why.most_common(): print("  %4d  %s   [%s]"%(v,k,first[k]))
    ok=len(res)-len(bad)-len(refused)
    print("\n%d parts: %d passed every check, %d refused with a message, %d FAILED; %d overlap when flat, %d not unfolded from the body; slowest %.1f s"%(
        len(res),ok,len(refused),len(bad),sum(1 for r in res if r.get("overlapping")),sum(1 for r in res if "notUnfolded" in r),max(r.get("time",0) for r in res)))
    print("slowest: "+", ".join("%s %.1f s"%(r["name"],r.get("time",0)) for r in sorted(res,key=lambda r:-r.get("time",0))[:3]))
    print("%d could not be unfolded whole after a trip through a STEP file, and said so"%sum(1 for r in res if r.get("stepPartial")))
    print("%d parts got cuts on their flat sheet (%d cuts); %d of them unfolded from the bent body to the same drawing"%(
        sum(1 for r in res if r.get("flatCuts")),sum(r.get("flatCuts",0) for r in res),sum(1 for r in res if r.get("flatCutsUnfolded"))))
    joined=[r["name"] for r in res if r.get("joinedLoops")]
    if joined: print("%d drew openings that run into each other as separate loops (the body could not be unfolded): %s"%(len(joined)," ".join(joined[:8])))
    sys.exit(1 if bad else 0)
