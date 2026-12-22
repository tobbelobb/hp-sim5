import sys
e=peak=pos=neg=zp=0;n=ret=0;last=0;rel=False
for l in open(sys.argv[1],errors='ignore'):
    w=l.split(';')[0].split()
    if not w: continue
    c=w[0].upper()
    if c=='M83':rel=True
    elif c=='M82':rel=False
    elif c=='G92':
        for t in w[1:]:
            if t[0]=='E': last=float(t[1:])
    elif c in('G0','G1'):
        d=0;moved=False
        for t in w[1:]:
            if t[0]=='E':
                v=float(t[1:]); d=v if rel else v-last; last=0 if rel else v
            if t[0] in 'XYZ': moved=True
        e+=d; peak=max(peak,e)
        if d>0:
            pos+=d
            if not moved: zp+=d;n+=1
        if d<0: neg-=d;ret+=1
print(dict(positive=pos,net_peak=peak,final=e,excess=pos-peak,pct=100*(pos-peak)/peak,retract_mm=neg,retracts=ret,stationary_prime_mm=zp,primes=n))
