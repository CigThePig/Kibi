"""Minimal independent library check, not a power subsystem model. Linux libngspice.so.0."""
import ctypes as c,math, pathlib,json
out=pathlib.Path("out");out.mkdir(exist_ok=True)
lib=c.CDLL("libngspice.so.0")
logs=[]
@c.CFUNCTYPE(c.c_int,c.c_char_p,c.c_int,c.c_void_p)
def capture(s,*_):
    logs.append(s.decode());return 0
@c.CFUNCTYPE(c.c_int,c.c_int,c.c_bool,c.c_bool,c.c_int,c.c_void_p)
def close(*args):
    return 0
lib.ngSpice_Init(capture,None,close,None,None,None,None)
class Info(c.Structure):
    _fields_=[('name',c.c_char_p),('type',c.c_int),('flags',c.c_short),('data',c.POINTER(c.c_double)),('complex',c.c_void_p),('length',c.c_int)]
lib.ngGet_Vec_Info.restype=c.POINTER(Info)
def vector(name):
    v=lib.ngGet_Vec_Info(name).contents
    return v.data[:v.length]
net="""Synthetic rail
Vsrc raw 0 5
Rwire raw rail 0.4
Crail rail 0 1000u
Iload rail 0 PULSE(0 1 1m 1n 1n 3m 10m)
.tran 1u 3m 0 1u
.end
"""
(out/'rail.cir').write_text(net)
for s in [b'source out/rail.cir',b'run']:
    if lib.ngSpice_Command(s): raise RuntimeError(logs)
t=vector(b'time');y=vector(b'v(rail)')
idx=min(range(len(t)),key=lambda i:abs(t[i]-.0014))
ref=5-.4*(1-math.exp(-(t[idx]-.001)/.0004))
result=dict(time_s=t[idx],samples=len(y),reference_V=ref,ngspice_V=y[idx],delta_V=y[idx]-ref)
print(result);assert abs(y[idx]-ref)<1e-4 and abs(t[idx]-.0014)<1e-6
(out/'supply.json').write_text(json.dumps(result,indent=2))
