# Builds sheet metal parts through the MCP server and compares the volume of the flat body
# with the area of the exported DXF times the thickness. Run from the repository root:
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
    key=lambda p:(round(p[0],3),round(p[1],3))
    loops=[]; openc=0; used=[False]*len(segs)
    for s in range(len(segs)):
        if used[s]: continue
        used[s]=True; chain=list(segs[s]); grown=True
        while grown and key(chain[0])!=key(chain[-1]):
            grown=False
            for j in range(len(segs)):
                if used[j]: continue
                if key(segs[j][0])==key(chain[-1]): chain+=segs[j][1:]; used[j]=True; grown=True; break
                if key(segs[j][-1])==key(chain[-1]): chain+=segs[j][-2::-1]; used[j]=True; grown=True; break
        if key(chain[0])==key(chain[-1]) and len(chain)>3:
            a=0.0
            for q in range(len(chain)-1): a+=chain[q][0]*chain[q+1][1]-chain[q+1][0]*chain[q][1]
            loops.append(abs(a)/2)
        else: openc+=1
    loops.sort(reverse=True)
    if loops: area+=loops[0]-sum(loops[1:])
    else: area+=2*math.pi*biggest**2  # a round sheet: its outline is the largest circle
    return area,len(loops),circles,openc,other
def run(name,steps,t,forms=False):
    p,call=session(); errs=[]
    for tool,args in steps:
        r=call(tool,args)
        if 'text' in r: errs.append(tool+': '+r['text'][:150])
        elif r.get('model',{}).get('errors'): errs.append(tool+': '+'; '.join(r['model']['errors'])[:200])
    bent=call('get_model',{})
    ex=call('export_flat_pattern',{'path':'/tmp/sheet_check_%s.dxf'%name})
    fl=call('flat_pattern',{'flat':True}); flat=call('get_model',{})
    p.kill()
    out={'name':name,'errs':errs,'bentV':round(bent.get('volume',0),1),'flatV':round(flat.get('volume',0),1),'flatErr':flat.get('errors'),'ex':{k:ex.get(k) for k in("partial",'bends','slits','forms','missedCuts','overlapping','outlines','text')}}
    try:
        a,nl,nc,no,other=dxf_area('/tmp/sheet_check_%s.dxf'%name); out.update(dxfV=round(a*t,1),loops=nl,circles=nc,openChains=no,other=other)
        out['diff%']=round(100*(out['dxfV']-out['flatV'])/max(out['flatV'],1),2)
    except Exception as e: out['dxf']=str(e)
    flag='OK ' if not errs and out.get('flatV',0)>0 and abs(out.get('diff%',99))<0.3 and not out['flatErr'] else '!! '
    print(flag+json.dumps(out,ensure_ascii=False))
if __name__=='__main__':
    S=json.load(open(sys.argv[1]))
    for s in S: run(s['name'],s['steps'],s.get('t',2))
