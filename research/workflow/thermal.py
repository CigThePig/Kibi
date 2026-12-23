"""Heat conduction benchmark. No claim about actual motor temperatures."""
from pathlib import Path
import numpy as np,skfem as sk,json
from skfem.models.poisson import laplace
out=Path("out");out.mkdir(exist_ok=True)
L=.0164;k=.2
exact=2*np.pi*k*L/np.log(25/15)
rows=[]
for n in [2,4,8,16,32]:
    m=12*n
    t,r=np.meshgrid(2*np.pi*np.arange(m)/m,np.linspace(.015,.025,n+1))
    pts=np.array([np.cos(t)*r,np.sin(t)*r]).reshape(2,-1)
    tri=[]
    for i in range(n):
        for j in range(m):
            a=m*i+j;b=m*i+(j+1)%m
            tri.extend([[a,b,b+m],[a,a+m,b+m]])
    mesh=sk.MeshTri(pts,np.array(tri).T.copy())
    bas=sk.Basis(mesh,sk.ElementTriP1())
    K=sk.asm(laplace,bas)*L*k
    x=np.zeros(bas.N);x[:m]=1.
    x=sk.solve(*sk.condense(K,np.zeros(bas.N),x=x,D=np.r_[0:m,n*m:(n+1)*m]))
    heat=float((K@x)[:m].sum())
    rows.append(dict(triangles=len(tri),heat_W=heat,rel_error=abs(heat/exact-1)))
assert all(a['rel_error']>b['rel_error'] for a,b in zip(rows,rows[1:])) and rows[-1]['rel_error']<0.0001
res=dict(skfem=sk.__version__,analytic_W=exact,cases=rows)
print(res);(out/'thermal.json').write_text(json.dumps(res,indent=2))
