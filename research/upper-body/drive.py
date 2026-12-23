"""Forward dynamics of one shoulder or the neck, for many cases at once. SI units and radians inside.

State: load angles (front, side) and the two servo output angles, joined by a spring with play.
The state is set once at the start. Commands only reach the servo's voltage.
A left shoulder is a mirrored right one, and the torso is fixed, so each shoulder is its own system.
"""
import numpy as np

import design as dm

G = 9.80665
MM, GR, MNM = 1e-3, 1e-3, 1e-3
SETTLE = 2e-4                   # structural damping, as seconds of stiffness
CREEP = 0.02                    # rad/s over which dry friction reverses
VOLTS = 6.
STEP = 1e-4
AXES = ("front", "side")
NOMINAL = dict(lash=.5, stiffness=1., rotor=1., friction=1., supply=VOLTS, mass=1.)


def bodies(key, spec):
    """Masses from the solids. The carried servo is inside the carrier and is counted there only."""
    import solids as sd
    rows = sd.assembly(key, spec, sides=("right",))
    out = {link: sd.weigh([r for r in rows if r.link == name])
           for link, name in (("carrier", "right_carrier"), ("arm", "right_arm"), ("head", "head"))}
    out["torso"] = dict(mass_g=sum(r.mass for r in rows if r.link == "torso"))
    out["parts"] = [dict(name=r.name, link=r.link, mass_g=round(r.mass, 3), kind=r.kind) for r in rows]
    return out


def train(key, spec, axis):
    """Everything between one servo output and the arm: ratings, series stiffness in N.m/rad and play in rad."""
    d, gears, belt = spec[key], spec["gears"], spec["belt"]
    if axis == "yaw":
        servo, parts = spec["actuators"]["STS3032"], []
    else:
        servo = spec["actuators"][d[f"{axis}_servo"]]
        spur = ("spur", gears["spur26"]["stiffness"], gears["spur26"]["lash_mm"][1]/gears["spur26"]["pitch_radius"])
        if key == "A":
            m = gears[d["miter"]]
            parts = [("belt", belt["stiffness"], np.radians(belt["lash_deg"][1]))] if axis == "front" else \
                    [spur, ("miter", m["stiffness"], m["lash_mm"][1]/m["pitch_radius"])]
        else:
            parts = [spur] if axis == "front" else [("hub on the spline", np.inf, np.radians(d["hub_lash_deg"]))]
    stiff = 1/(1/servo["stiffness"]+sum(1/k for _, k, _ in parts))
    play = np.radians(servo["lash_deg"])+sum(p for *_, p in parts)
    return dict(stall=servo["stall"]*MNM, rated=servo["rated"]*MNM, speed=servo["no_load_rpm"]*np.pi/30,
                coulomb=servo["coulomb"]*MNM, rotor=servo["rotor_inertia"], amps=servo["stall_a"],
                stiffness=stiff, play=float(play), servo=servo, parts=parts)


class Batch:
    """Rows of independent two-axis shoulders. The neck uses the first axis and a dummy second one."""

    def __init__(self):
        self.rows = []

    def add(self, key, spec, body, axis_pair, path, rate, load_g=0., case=None, tag=None):
        c = {**NOMINAL, **(case or {})}
        yaw = axis_pair == "yaw"
        parts = [train(key, spec, "yaw")]*2 if yaw else [train(key, spec, a) for a in AXES]
        if yaw:
            turn = np.array(body["head"]["inertia_kgm2"])[2, 2]*c["mass"]
            carrier, arm = (0., np.zeros(3), np.diag([turn, 1e-4, 1e-4])), (0., np.zeros(3), np.diag([0., 1e-4, 0.]))
        else:
            def part(b):
                m = b["mass_g"]*GR*c["mass"]
                return m, m*np.array(b["centre_mm"])*MM, np.array(b["inertia_kgm2"])*c["mass"]
            carrier, arm = part(body["carrier"]), part(body["arm"])
            tip = np.array([0, 0, -spec["arm"]["length"]*MM])
            m = load_g*GR
            arm = (arm[0]+m, arm[1]+m*tip, arm[2]+m*((tip@tip)*np.eye(3)-np.outer(tip, tip)))
        # The host plans with nominal masses and does not know about the object in the hand.
        plan = None if yaw else [np.array(body[k]["centre_mm"])*MM*body[k]["mass_g"]*GR for k in ("carrier", "arm")]
        t = np.eye(2) if yaw or key == "B" else np.array([[1., 0.], [1., float(spec["A"]["gear_side"])]])
        lim = spec["limits"]
        self.rows.append(dict(
            key=key, tag=tag, yaw=yaw, path=np.radians(path), rate=np.radians(rate), T=t,
            Hc=carrier[1], Ic=carrier[2], Ha=arm[1], J=arm[2],
            plan=plan or [np.zeros(3), np.zeros(3)],
            stall=[p["stall"] for p in parts], speed=[p["speed"] for p in parts], coulomb=[p["coulomb"] for p in parts],
            friction=[p["coulomb"]*c["friction"] for p in parts], rotor=[p["rotor"]*c["rotor"] for p in parts], planned=[p["rotor"] for p in parts],
            amps=[p["amps"] for p in parts], K=[p["stiffness"]*c["stiffness"] for p in parts],
            half=[p["play"]*c["lash"]/2 for p in parts], volts=c["supply"]/VOLTS,
            low=np.radians([lim["yaw"][0], -400] if yaw else [lim["front"][0], lim["side"][0]]),
            high=np.radians([lim["yaw"][1], 400] if yaw else [lim["front"][1], lim["side"][1]]),
            ctl=spec["controller"], ms=len(path)))
        return len(self.rows)-1

    def run(self, step=STEP, save_ms=1, extra=None):
        return simulate(self.rows, step, save_ms, extra)


def gravity(f, s, Hc, Ha):
    cf, sf, c, d = np.cos(f), np.sin(f), np.cos(s), np.sin(s)
    y = Hc[:, 1]+Ha[:, 1]
    z = Hc[:, 2]+d*Ha[:, 0]+c*Ha[:, 2]
    return np.stack([-G*(cf*y-sf*z), -G*cf*(c*Ha[:, 0]-d*Ha[:, 2])], 1)


def simulate(rows, step=STEP, save_ms=1, extra=None):
    """Semi-implicit integration. Returns saved traces and per-millisecond summaries for every row."""
    n = len(rows)
    ar = lambda k: np.array([r[k] for r in rows], float)
    T, Hc, Ha, J, Ic = ar("T"), ar("Hc"), ar("Ha"), ar("J"), ar("Ic")
    stall, speed, coulomb, friction, rotor, K, half, amps = (ar(k) for k in ("stall", "speed", "coulomb", "friction", "rotor", "K", "half", "amps"))
    low, high, volts = ar("low"), ar("high"), ar("volts")[:, None]
    D = K*SETTLE
    electric = stall+coulomb
    slope = stall/speed
    ctl = rows[0]["ctl"]
    kp, dt, tick = ctl["duty_per_rad"], step, round(1/ctl["rate_hz"]/step)
    delay = round(ctl["delay_s"]/step)
    per = round(1e-3*save_ms/step)
    length = max(r["ms"] for r in rows)
    pad = lambda k: np.stack([np.concatenate([r[k], np.repeat(r[k][-1:] if k == "path" else 0*r[k][-1:], length-len(r[k]), 0)]) for r in rows], 1)
    path, rate = pad("path"), pad("rate")
    # Commands at the host rate, already in servo angles, with speed and gravity lead.
    every = round(1e3/ctl["rate_hz"])
    plan_c, plan_a = (np.array([r["plan"][i] for r in rows]) for i in (0, 1))
    toward = np.linalg.inv(T).transpose(0, 2, 1)
    command = []
    ahead = round(ctl["preview_s"]*1e3)         # a planned gesture is known in advance
    look = np.minimum(np.arange(0, length, every)+ahead, length-1)
    # Rotor inertia lead uses the average acceleration over one command period.
    after = np.minimum(look+every, length-1)
    planned = ar("planned")
    for q, v, v2 in zip(path[look], rate[look], rate[after]):
        weight = -np.einsum("nij,nj->ni", toward, gravity(q[:, 0], q[:, 1], plan_c, plan_a))
        lead = ctl["speed_lead"]*slope*np.einsum("nij,nj->ni", T, v)+ctl["gravity_lead"]*weight
        lead = lead+ctl["inertia_lead"]*planned*np.einsum("nij,nj->ni", T, v2-v)/(every*1e-3)
        command.append(np.einsum("nij,nj->ni", T, q)+lead/(kp*electric))
    command = np.array(command)

    q, v = path[0].copy(), np.zeros((n, 2))
    pull = -np.einsum("nij,nj->ni", toward, gravity(q[:, 0], q[:, 1], Hc, Ha))
    m = np.einsum("nij,nj->ni", T, q)+pull/K+np.sign(pull)*half
    w = np.zeros((n, 2))
    steps = (length-1)*round(1e-3/step)
    saves = steps//per+1
    Q, M, TQ, U = (np.zeros((saves, n, 2), np.float32) for _ in range(4))
    dev = np.zeros((saves-1, n, 2), np.float32)
    sat = np.zeros((n, 2))
    square, peak, fastest = np.zeros((saves, n, 2), np.float32), np.zeros((n, 2)), np.zeros((n, 2))
    work = np.zeros((saves, n), np.float32)
    Q[0], M[0], TQ[0] = q, m, pull
    buffer = np.zeros((per+1, n, 2))
    buffer[0] = q
    jxx, jzz, jxz, jxy, jyz, jyy = J[:, 0, 0], J[:, 2, 2], J[:, 0, 2], J[:, 0, 1], J[:, 1, 2], J[:, 1, 1]
    icx = Ic[:, 0, 0]
    t10, t11 = T[:, 1, 0], T[:, 1, 1]
    share = np.arange(per+1)[:, None, None]/per
    live = np.array([r["ms"]-1 for r in rows])
    stop, stopd = 20., 0.02
    acc2, accw = np.zeros((n, 2)), np.zeros(n)
    for i in range(steps):
        cmd = command[min(max(0, (i-delay)//tick), len(command)-1)]
        want = kp*(cmd-m)
        duty = np.clip(want, -1, 1)
        delta = np.stack([m[:, 0]-q[:, 0], m[:, 1]-t10*q[:, 0]-t11*q[:, 1]], 1)
        slip = np.stack([w[:, 0]-v[:, 0], w[:, 1]-t10*v[:, 0]-t11*v[:, 1]], 1)
        stretch = delta-np.clip(delta, -half, half)
        torque = K*stretch+D*slip
        current = electric*duty*volts-slope*w
        dw = (current-friction*np.tanh(w/CREEP)-torque)/rotor
        f, s = q[:, 0], q[:, 1]
        c, d = np.cos(s), np.sin(s)
        m11 = icx+c*c*jxx-2*c*d*jxz+d*d*jzz
        m12 = -(c*jxy-d*jyz)
        d11 = 2*c*d*(jzz-jxx)-2*(c*c-d*d)*jxz
        d12 = d*jxy+c*jyz
        pull = gravity(f, s, Hc, Ha)
        over = np.maximum(0, q-high)+np.minimum(0, q-low)
        block = -stop*over-np.where(over != 0, stopd, 0)*v
        ff = torque[:, 0]+t10*torque[:, 1]+pull[:, 0]+block[:, 0]-d11*v[:, 0]*v[:, 1]-d12*v[:, 1]**2
        fs = t11*torque[:, 1]+pull[:, 1]+block[:, 1]+.5*d11*v[:, 0]**2
        if extra is not None:
            e = extra(i*dt)
            ff, fs = ff+e[:, 0], fs+e[:, 1]
        det = m11*jyy-m12*m12
        a = np.stack([(jyy*ff-m12*fs)/det, (m11*fs-m12*ff)/det], 1)
        v = v+a*dt
        w = w+dw*dt
        q = q+v*dt
        m = m+w*dt
        alive = (i*dt*1e3 < live)[:, None]
        sat += alive*(abs(want) >= 1)
        peak = np.maximum(peak, alive*abs(torque))
        fastest = np.maximum(fastest, alive*abs(w))
        acc2 += torque**2
        accw += np.maximum(0, duty*current/electric*amps).sum(1)*volts[:, 0]*VOLTS
        k = i % per+1
        buffer[k] = q
        if k == per:
            j = (i+1)//per
            Q[j], M[j], TQ[j], U[j] = q, m, torque, duty
            square[j], work[j] = acc2/per, accw/per
            acc2[:], accw[:] = 0, 0
            dev[j-1] = abs(buffer-(buffer[:1]+share*(q-buffer[0]))).max(0)
            buffer[0] = q
    if not (np.isfinite(Q).all() and np.isfinite(M).all()):
        raise FloatingPointError("The simulation diverged")
    return dict(time=np.arange(saves)*save_ms*1e-3, q=Q, servo=M, torque=TQ, duty=U, bend=dev, square=square, power=work,
                saturated=sat*dt/(live[:, None]*1e-3), peak_torque=peak, peak_speed=fastest, path=path[::save_ms], live=live)
