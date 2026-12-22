import numpy as np
import sys
a,b=[np.fromfile(f"/tmp/review1/{x}.bin").reshape(-1,3) for x in sys.argv[1]]
d=(a-b)*1e3
w=500; c=np.cumsum(np.vstack([np.zeros(3),d]),0); m=(c[w:]-c[:-w])/w
e=np.linalg.norm(m,axis=1); r=np.linalg.norm(d,axis=1)
print("raw difference mm: median %.3f p95 %.3f max %.3f"%(np.median(r),np.percentile(r,95),r.max()))
print("1 s mean difference mm: median %.3f p95 %.3f max %.3f; |z| max %.3f"%(np.median(e),np.percentile(e,95),e.max(),np.abs(m[:,2]).max()))
print("1 s mean, max per tenth:",[round(float(x.max()),2) for x in np.array_split(e,10)])
j=np.linalg.norm(m[w:]-m[:-w],axis=1); print("largest change of the 1 s mean between adjacent seconds mm: %.2f at %.0f s"%(j.max(),j.argmax()*.002))
