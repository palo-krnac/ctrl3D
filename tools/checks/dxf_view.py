# Draws exported flat patterns for a look: cut lines black, bend lines dashed, pressed shapes
# green, bend notes red. Needs matplotlib.
#   python3 tools/checks/dxf_view.py out.png a.dxf b.dxf ...
import sys,math,matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
names=sys.argv[2:]; n=len(names)
fig,axs=plt.subplots(2,(n+1)//2,figsize=(7*((n+1)//2),10)); axs=axs.flatten()
col={'CUT':'black','BEND':'tab:blue','FORM':'tab:green','BEND_TEXT':'tab:red'}
for ax,name in zip(axs,names):
    L=open(name).read().split('\n'); i=0; ent=[]
    while i<len(L)-1:
        c,v=L[i].strip(),L[i+1].strip(); i+=2
        if c=='0': ent.append([v,{}])
        elif ent: ent[-1][1].setdefault(c,[]).append(v)
    kinds={}
    for t,d in ent:
        lay=d.get('8',[''])[0]; f=lambda k:float(d[k][0])
        if t in('LINE','ARC','CIRCLE','TEXT'): kinds[(t,lay)]=kinds.get((t,lay),0)+1
        c=col.get(lay,'gray'); ls='--' if lay=='BEND' else '-'
        if t=='LINE': ax.plot([f('10'),f('11')],[f('20'),f('21')],color=c,ls=ls,lw=1)
        elif t=='CIRCLE': ax.add_patch(plt.Circle((f('10'),f('20')),f('40'),fill=False,color=c))
        elif t=='ARC':
            a0,a1=f('50'),f('51'); a1+=360 if a1<=a0 else 0
            xs=[f('10')+f('40')*math.cos(math.radians(a0+(a1-a0)*j/20)) for j in range(21)]; ys=[f('20')+f('40')*math.sin(math.radians(a0+(a1-a0)*j/20)) for j in range(21)]
            ax.plot(xs,ys,color=c,lw=1)
        elif t=='TEXT': ax.text(f('10'),f('20'),d['1'][0],fontsize=6,color=c,rotation=float(d.get('50',['0'])[0]))
    print(name,kinds)
    ax.set_aspect('equal'); ax.set_title(name)
fig.tight_layout(); fig.savefig(sys.argv[1],dpi=60,facecolor='white')
