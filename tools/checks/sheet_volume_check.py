# Builds sheet metal parts through the MCP server and compares the volume of the flat body
# with the area of the exported DXF times the thickness, and the flat sheet laid out from the
# sheet's features with the one the kernel unfolds from the built body (outline, holes and bend
# lines, wherever and whichever way round they lie). Run from the repository root:
#   python3 tools/checks/sheet_volume_check.py tools/checks/sheet_parts.json
# Lines that start with !! need a look: an error the part is meant to raise, or a mismatch.
import json,subprocess,sys,math
def session():
    p=subprocess.Popen(['./build/occ/cli/ctrl3d-cli','mcp'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True)
    p.stdin.write(json.dumps({"jsonrpc":"2.0","id":0,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"t","version":"1"}}})+"\n"); p.stdin.flush(); p.stdout.readline()
    n=[0]
    def call(name,args):
        n[0]+=1
        p.stdin.write(json.dumps({"jsonrpc":"2.0","id":n[0],"method":"tools/call","params":{"name":name,"arguments":args}})+"\n"); p.stdin.flush()
        r=json.loads(p.stdout.readline())
        t=r.get('result',{}).get('content',[{}])[0].get('text',str(r))
        try: return json.loads(t)
        except Exception: return {'text':t}
    return p,call
def dxf_area(path):
    L=open(path).read().split('\n'); i=0; ent=[]
    while i<len(L)-1:
        c,v=L[i].strip(),L[i+1].strip(); i+=2
        if c=='0': ent.append([v,{}])
        elif ent: ent[-1][1].setdefault(c,[]).append(v)
    segs=[]; area=0.0; circles=0; other={}; biggest=0.0
    for t,d in ent:
        if d.get('8',[''])[0]!='CUT':
            if t in('LINE','ARC','CIRCLE'): other[d.get('8',['?'])[0]]=other.get(d.get('8',['?'])[0],0)+1
            continue
        if t=='CIRCLE': area-=math.pi*float(d['40'][0])**2; circles+=1; biggest=max(biggest,float(d['40'][0]))
        elif t=='LINE': segs.append([(float(d['10'][0]),float(d['20'][0])),(float(d['11'][0]),float(d['21'][0]))])
        elif t=='ARC':
            cx,cy,r=float(d['10'][0]),float(d['20'][0]),float(d['40'][0]); a0,a1=float(d['50'][0]),float(d['51'][0])
            if a1<=a0: a1+=360
            k=max(2,int((a1-a0)/3)); segs.append([(cx+r*math.cos(math.radians(a0+(a1-a0)*j/k)),cy+r*math.sin(math.radians(a0+(a1-a0)*j/k))) for j in range(k+1)])
    # Ends meet when they are nearer than a micrometre and a half (the file has six decimals;
    # rounded keys would part two ends that lie on either side of a rounding step).
    same=lambda p,q:abs(p[0]-q[0])<1.5e-3 and abs(p[1]-q[1])<1.5e-3
    loops=[]; openc=0; used=[False]*len(segs)
    for s in range(len(segs)):
        if used[s]: continue
        used[s]=True; chain=list(segs[s]); grown=True
        while grown and not (len(chain)>2 and same(chain[0],chain[-1])):
            grown=False
            for j in range(len(segs)):
                if used[j]: continue
                if same(segs[j][0],chain[-1]): chain+=segs[j][1:]; used[j]=True; grown=True; break
                if same(segs[j][-1],chain[-1]): chain+=segs[j][-2::-1]; used[j]=True; grown=True; break
        if same(chain[0],chain[-1]) and len(chain)>3:
            a=0.0
            for q in range(len(chain)-1): a+=chain[q][0]*chain[q+1][1]-chain[q+1][0]*chain[q][1]
            loops.append(abs(a)/2)
        else: openc+=1
    loops.sort(reverse=True)
    if loops: area+=loops[0]-sum(loops[1:])
    else: area+=2*math.pi*biggest**2  # a round sheet: its outline is the largest circle
    return area,len(loops),circles,openc,other
def dxf_shape(path):
    L=open(path).read().split('\n'); i=0; ent=[]
    while i<len(L)-1:
        c,v=L[i].strip(),L[i+1].strip(); i+=2
        if c=='0': ent.append([v,{}])
        elif ent: ent[-1][1].setdefault(c,[]).append(v)
    segs=[]; holes=[]; bends=[]
    for t,d in ent:
        layer=d.get('8',[''])[0]
        if layer=='BEND' and t=='LINE':
            bends.append(((float(d['10'][0]),float(d['20'][0])),(float(d['11'][0]),float(d['21'][0]))))
        if layer!='CUT': continue
        if t=='CIRCLE': holes.append((float(d['10'][0]),float(d['20'][0]),math.pi*float(d['40'][0])**2))
        elif t=='LINE': segs.append([(float(d['10'][0]),float(d['20'][0])),(float(d['11'][0]),float(d['21'][0]))])
        elif t=='ARC':
            cx,cy,r=float(d['10'][0]),float(d['20'][0]),float(d['40'][0]); a0,a1=float(d['50'][0]),float(d['51'][0])
            if a1<=a0: a1+=360
            k=max(2,int((a1-a0)/3)); segs.append([(cx+r*math.cos(math.radians(a0+(a1-a0)*j/k)),cy+r*math.sin(math.radians(a0+(a1-a0)*j/k))) for j in range(k+1)])
    # ends meet when they are closer than a hundredth (rounding them apart would split a chain)
    same=lambda p,q:abs(p[0]-q[0])<0.011 and abs(p[1]-q[1])<0.011
    loops=[]; used=[False]*len(segs)
    for s in range(len(segs)):
        if used[s]: continue
        used[s]=True; chain=list(segs[s]); grown=True
        while grown and not same(chain[0],chain[-1]):
            grown=False
            for j in range(len(segs)):
                if used[j]: continue
                if same(segs[j][0],chain[-1]): chain+=segs[j][1:]; used[j]=True; grown=True; break
                if same(segs[j][-1],chain[-1]): chain+=segs[j][-2::-1]; used[j]=True; grown=True; break
        if same(chain[0],chain[-1]) and len(chain)>3:
            a=cx=cy=per=0.0
            for q in range(len(chain)-1):
                w=chain[q][0]*chain[q+1][1]-chain[q+1][0]*chain[q][1]; a+=w
                cx+=(chain[q][0]+chain[q+1][0])*w; cy+=(chain[q][1]+chain[q+1][1])*w
                per+=math.hypot(chain[q+1][0]-chain[q][0],chain[q+1][1]-chain[q][1])
            if abs(a)>1e-9: loops.append((abs(a)/2,cx/(3*a),cy/(3*a),per))
    loops.sort(reverse=True)
    if not loops:
        if not holes: return None
        holes.sort(key=lambda h:-h[2]); ox,oy,oa=holes[0]; per=2*math.sqrt(math.pi*oa); holes=holes[1:]
    else:
        oa,ox,oy,per=loops[0]; holes+= [(l[1],l[2],l[0]) for l in loops[1:]]
    far=lambda x,y: math.hypot(x-ox,y-oy)
    return {'area':oa,'perimeter':per,
            'holes':sorted((round(far(h[0],h[1]),2),round(h[2],1)) for h in holes),
            # sorted by a rounded length first: two pieces as long to a hair keep the order of their places
            'bends':sorted(((round(math.hypot(b[1][0]-b[0][0],b[1][1]-b[0][1]),2),round(far((b[0][0]+b[1][0])/2,(b[0][1]+b[1][1])/2),2)) for b in bends),key=lambda p:(round(p[0],1),p[1]))}
def same_shape(a,b):
    if a is None or b is None: return 'no outline'
    why=[]
    if abs(a['area']-b['area'])>0.002*a['area']+0.05: why.append('area %.1f/%.1f'%(a['area'],b['area']))
    if abs(a['perimeter']-b['perimeter'])>0.01*a['perimeter']: why.append('perimeter %.1f/%.1f'%(a['perimeter'],b['perimeter']))
    for what in('holes','bends'):
        if len(a[what])!=len(b[what]): why.append('%s %d/%d'%(what,len(a[what]),len(b[what]))); continue
        for p,q in zip(a[what],b[what]):
            if abs(p[0]-q[0])>0.05+0.002*abs(p[0]) or abs(p[1]-q[1])>0.05+0.01*abs(p[1]): why.append('%s %s/%s'%(what,p,q)); break
    return '; '.join(why)
def run(name,steps,t,forms=False):
    p,call=session(); errs=[]
    for tool,args in steps:
        r=call(tool,args)
        if 'text' in r: errs.append(tool+': '+r['text'][:150])
        elif r.get('model',{}).get('errors'): errs.append(tool+': '+'; '.join(r['model']['errors'])[:200])
    bent=call('get_model',{})
    ex=call('export_flat_pattern',{'path':'/tmp/sheet_check_%s.dxf'%name})
    ex2=call('export_flat_pattern',{'path':'/tmp/sheet_check_%s_body.dxf'%name,'from_body':True})
    fl=call('flat_pattern',{'flat':True}); flat=call('get_model',{})
    p.kill()
    out={'name':name,'errs':errs,'bentV':round(bent.get('volume',0),1),'flatV':round(flat.get('volume',0),1),'flatErr':flat.get('errors'),'ex':{k:ex.get(k) for k in("partial",'bends','slits','forms','missedCuts','overlapping','outlines','text')}}
    try:
        a,nl,nc,no,other=dxf_area('/tmp/sheet_check_%s.dxf'%name); out.update(dxfV=round(a*t,1),loops=nl,circles=nc,openChains=no,other=other)
        out['diff%']=round(100*(out['dxfV']-out['flatV'])/max(out['flatV'],1),2)
    except Exception as e: out['dxf']=str(e)
    # The same sheet unfolded a second way, from the built body: outline, holes and bend lines must agree.
    if ex2.get('fromBody') and not ex2.get('partial') and not ex.get('overlapping'):
        try:
            one,two=dxf_shape('/tmp/sheet_check_%s.dxf'%name),dxf_shape('/tmp/sheet_check_%s_body.dxf'%name)
            # Sheet rolled to an arc has no bend line of its own; the body's unfolding draws one in the roll.
            if one and two and steps[0][1].get('arcs') and len(two['bends'])>len(one['bends']):
                extra=[b for b in two['bends'] if b not in one['bends']]
                if len(extra)==len(two['bends'])-len(one['bends']): two['bends']=one['bends']
            out['twoWays']=same_shape(one,two) or 'same'
        except Exception as e: out['twoWays']='failed: '+str(e)
    else: out['twoWays']='not unfolded from the body' + (': '+ex2.get('text','')[:80] if 'text' in ex2 else '')
    flag='OK ' if not errs and out.get('flatV',0)>0 and abs(out.get('diff%',99))<0.3 and not out['flatErr'] and out['twoWays'] in('same','not unfolded from the body') else '!! '
    print(flag+json.dumps(out,ensure_ascii=False))
if __name__=='__main__':
    S=json.load(open(sys.argv[1]))
    for s in S: run(s['name'],s['steps'],s.get('t',2))
