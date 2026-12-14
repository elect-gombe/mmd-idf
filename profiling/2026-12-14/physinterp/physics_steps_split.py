import json,sys
import statistics as st
def p90(v):
    v=sorted(v); return v[min(len(v)-1,int(0.9*(len(v)-1)+0.5))]
for path in sys.argv[1:]:
    d=json.load(open(path)); F=d['frames']
    rows=[]
    for f in F:
        n=sum(1 for a,b,l in f['core1_jobs'] if l.startswith('animation') and b-a>=1000)
        w=sum(b-a for a,b,l,_ in f['core0'] if l=='buffer wait')/1000
        busy=sum(x['dma']['wire_busy_us'] for x in f['bands'] if 'dma' in x)/1000
        ms=f['ms']; rows.append((f['frame'],n,ms,ms-w,w,busy,ms-busy))
    print(path,d['meta'],'frames',len(rows))
    for n in sorted(set(r[1] for r in rows)):
        R=[r for r in rows if r[1]==n]
        print(f' {n} steps: {len(R)} frames')
        for i,name in [(2,'frame'),(3,'compute'),(4,'wait'),(5,'wire'),(6,'idle')]:
            v=[r[i] for r in R]; print(f'   {name:8s} mean {st.mean(v):6.2f} p90 {p90(v):6.2f} max {max(v):6.2f}')
    print(' worst idle:')
    for r in sorted(rows,key=lambda r:-r[6])[:5]: print('  frame %d steps %d frame %.2f wait %.2f idle %.2f wire %.2f'%(r[0],r[1],r[2],r[4],r[6],r[5]))
