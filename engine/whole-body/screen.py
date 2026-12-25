"""Paper checks that come before any simulation: which layouts are out, what height would buy, and whether printed parts could carry the load.

Every figure is worked out from design.json, components.json and the mass table. Material values are typical data-sheet numbers, not tests.
"""
import json
import math
from pathlib import Path
import sys

import numpy as np

import host
import mass as mass_mod
import robot as rb

G = 9.80665
PA12 = dict(e_mpa=1650., g_mpa=600., strength_mpa=45., why="Laser-sintered PA12, typical data-sheet values. Printed layers, holes and creep will lower them.")
UPPER_G = 239.                  # B2 without its 15 g of reserved controller and connector, for quick estimates only
ELECTRONICS_G = 41.


def layouts():
    """Layouts considered. Loads are for the rest pose, with the weight of the finished robots."""
    b = rb.read("components")
    sc, sts = b["actuators"]["SCS0009"], b["actuators"]["STS3032"]
    usd = b["exchange"]["usd_cad"]
    cost = lambda n, a: round(n*a["price"]["usd"]*usd, 2)
    leg = 71.5-13.2                                     # hip pitch to ankle pitch in the ten-servo leg
    def row(name, servos, shift, bend, single, lean, kept, why, only=None):
        a = b["actuators"][only] if only else sc
        return dict(layout=name, servos=servos, servo_cad=cost(servos, a), servo_cad_sts=None if only else cost(servos, sts), servo_g=round(servos*a["mass_g"], 1), shifts_weight=shift, bends=bend, one_foot=single, leans=lean, kept=kept, why=why)
    return [
        row("Ten servos: hip roll and pitch, knee, ankle pitch and roll", 10, "hips slide sideways", "yes", "possible", "yes", "simulated", "The usual small humanoid leg. The only layout here that controls both feet fully."),
        row("Two servos: leaning waist and one linked squat", 2, "torso leans over a foot", "yes", "no", "no", "simulated", "The fewest motors that can both shift weight and bend. The legs keep both soles level by linkage."),
        row("Six servos: hip roll, linked hip-knee-ankle pitch, ankle roll per leg", 6, "hips slide sideways", "yes", "possible sideways only", "no", "kept in reserve", f"Drops four servos and CA${cost(4, sc):.0f} from the ten-servo leg but also its fore-aft ankle control. The next thing to draw if stepping is wanted and two servos are not enough."),
        row("Four servos: hip yaw and ankle roll per leg, no knee", 4, "tilts on the ankles", "no", "yes, by tilting", "no", "out", "Cannot lower the hips, so the bend and the dip in the greeting score zero."),
        row("Three servos: sideways parallelogram and two squats", 3, "hips slide sideways", "yes", "no", "no", "out", f"One more servo than the two-servo legs (CA${cost(1, sc):.0f}, {sc['mass_g']} g) and two sets of links for the same motions."),
        row("Two squat servos and passive roll", 2, "one leg shorter than the other", "yes", "no", "no", "out", "Unequal legs tip the pelvis, but nothing holds the sideways angle. One free joint has no motor."),
        row("Larger servos (ROBOTIS XL330) in ten joints", 10, "hips slide sideways", "yes", "possible", "yes", "out", f"Its case is 20 x 34 x 26 mm. Two legs side by side need 2 x (26 + 8) mm and more than the 41 mm torso. Thigh and shin are {leg/2:.0f} mm each and must hold a 34 mm case plus a joint.", "XL330-M288"),
        row("Hobby servos (MG90S) in the two-servo legs", 2, "torso leans over a foot", "yes", "no", "no", "out", "Saves about CA$18 for both joints but reports no position, load or temperature, so nothing could be measured or checked on the first prototype. Its published dead band is about 0.45 deg on top of gear play.", "MG90S"),
    ]


def heights(robot, table, extra=(0, 5, 10, 15)):
    """What more leg height changes when the upper body stays as merged."""
    st = host.static_state(robot, table, 0., 0.)
    sole = robot.dims["sole_z"]
    com = st["com"][2]-sole
    foot = robot.dims["foot"]
    back = min(st["com"][1]-foot["y"][0], foot["y"][1]-st["com"][1])
    d = robot.dims
    legs = sum(table["links"][k]["mass_g"] for k in robot.links if k.split("_")[-1] in ("foot", "ankle", "shin", "thigh", "thighs", "plate", "rod"))
    whole = table["total_g"]
    out = []
    for e in extra:
        z = com+e*(whole-legs/2)/whole
        out.append(dict(extra_mm=e, height_mm=250+e, legs_share=round((83+e)/(250+e), 3), head_share=round(80/(250+e), 3), com_height_mm=round(z, 1), static_tip_deg=round(math.degrees(math.atan(back/z)), 2),
                        hand_height_mm=round(145+e-robot.upper_spec["arm"]["length"], 1), segment_mm=round(d["half"]+e/2/math.cos(math.radians(d["flex"])), 1)))
    return dict(id=robot.id, rows=out, servo_with_tab_mm=32., note="A servo with both tabs is 32 mm long and needs about 6 mm more for the next joint's fork. Segments shorter than 38 mm force a trimmed tab.")


def loads(robot, table, depth=10.):
    """Static torque on each lower joint in three poses, with 20 g in the right hand left out."""
    poses = {"standing": (0., 0.), "bent 10 mm": (0., depth), "75 percent on the right foot": (host.sway_for_share(robot, table, .75), 0.)}
    rows = {}
    for name, (s, h) in poses.items():
        for k, v in host.holding(robot, table, s, h).items():
            rows.setdefault(k, {})[name] = round(v*1e3, 2)
    spec = robot.upper_spec
    return [dict(joint=k, servo=robot.servos[k], rated_mnm=rb.actuator(spec, robot.servos[k])["rated"], **v, worst_share=round(max(abs(x) for x in v.values())/rb.actuator(spec, robot.servos[k])["rated"], 3)) for k, v in rows.items()]


def torsion(b, h):
    """Torsion constant of a rectangle, mm4."""
    a, c = max(b, h), min(b, h)
    return a*c**3*(1/3-.21*c/a*(1-(c/a)**4/12))


def strength(robot, table):
    """Hand calculations for the thinnest load paths of the two-servo legs and the ten-servo leg."""
    w = table["total_g"]*1e-3*G
    d = robot.dims
    rows = []
    add = lambda what, value, unit, limit, how, fine: rows.append(dict(what=what, value=round(value, 3), unit=unit, limit=limit, ok=bool(fine), how=how))
    if robot.lower == "L2":
        q = d["d"]
        pose = host.static_state(robot, table, 0., 10.)
        squat = abs(host.holding(robot, table, 0., 10.)["squat"])*1e3
        half = squat/2                                  # N.mm carried across to the left thigh
        ends = 2*((d["leg_x"]+q["thigh"]/2)-(d["leg_x"]-q["thigh"]/2-q["gap"]-q["plate"]-.6))
        mid = 2*(d["leg_x"]+q["thigh"]/2)-ends
        twist = math.degrees(half*(mid/torsion(9., 7.6)+ends/torsion(9., 5.))/PA12["g_mpa"])
        add("Twist of the bar between the thighs, bent 10 mm", twist, "deg", 0.8, "Half the squat torque through a 9 x 7.6 mm and a 9 x 5 mm section. The limit is the pin play already assumed.", twist < .8)
        side = .75*w
        lever = d["half"]*math.sin(math.radians(float(pose["angles"]["squat"])))
        moment = side*lever                             # N.mm at the knee end of one thigh
        z = q["thigh"]*7.2**2/6
        add("Bending stress in one thigh with 75 percent of the weight", moment/z, "MPa", PA12["strength_mpa"]/5, "Rectangle of 3.6 x 7.2 mm at a fifth of the printed strength", moment/z < PA12["strength_mpa"]/5)
        # Sideways: a foot loaded off its plate bends the thin links.
        arm = abs(d["foot_centre_x"]-d["leg_x"])
        add("Sideways bending of one shin with 75 percent of the weight", side*arm/(7.2*q["thigh"]**2/6), "MPa", PA12["strength_mpa"]/5, f"Foot centre is {arm:.1f} mm outside the shin", side*arm/(7.2*q["thigh"]**2/6) < PA12["strength_mpa"]/5)
        theta = math.degrees(side*arm*2*d["half"]/(PA12["e_mpa"]*7.2*q["thigh"]**3/12))
        add("Sideways give of one leg from that bending", theta, "deg", 2., "Thigh and shin as one beam under a constant moment. The simulated roll play covers up to 1 deg each way.", theta < 2.)
        # Half of each leg's share of the squat torque passes from thigh to shin through one tooth.
        tooth = squat/4/(q["gear_module"]*q["gear_teeth"]/2)
        root = tooth/(q["thigh"]*q["gear_module"]*.18)
        add("Root stress in one knee gear tooth, bent 10 mm", root, "MPa", PA12["strength_mpa"]/5, f"Lewis formula with one tooth in contact, {tooth:.1f} N, 3.6 mm face, module 1, form factor 0.18 for 9 teeth. Wear and shock are not covered.", root < PA12["strength_mpa"]/5)
        pin = math.pi*q["pin"]**2
        add("Shear in one 2 mm pin", side/2/pin, "MPa", 200., "Two shear planes", side/2/pin < 200)
        add("Pressure of a pin on a 2 mm plate", side/2/(2*q["pin"]*q["plate"]), "MPa", 10., "PA12 wears at sustained pressure above a few MPa", side/2/(2*q["pin"]*q["plate"]) < 10)
    else:
        q = d["d"]
        side = w
        lever = abs(d["foot_centre_x"]-d["leg_x"])+5
        m = side*lever
        z = math.pi*(5.2**4-1.8**4)/(4*5.2)
        add("Bending in the roll boss with the whole weight on one foot", m/z, "MPa", PA12["strength_mpa"]/5, "Round boss of 10.4 mm in a split printed ring", m/z < PA12["strength_mpa"]/5)
        add("Pressure on the split ring", side/(10.4*q["ring"]), "MPa", 10., "Projected area of one ring", side/(10.4*q["ring"]) < 10)
        cheek = robot.design["stack"]["idler_plate"]
        add("Bending in the idler cheek of the shin", side*.5*6/(cheek**2*9/6), "MPa", PA12["strength_mpa"]/5, "Half the weight, 6 mm off the plate", side*.5*6/(cheek**2*9/6) < PA12["strength_mpa"]/5)
        add("Shear in one 3 mm idler pin", side/(math.pi*1.5**2), "MPa", 200., "One shear plane", True)
    core = .8
    grip = math.pi*2*core*5*.5*PA12["strength_mpa"]/3
    add("Pull-out of one M1.6 screw with 5 mm in PA12", grip, "N", f">= {2*w:.1f}", "Half the thread area at a third of the shear-limited strength. Twice the robot's weight is asked.", grip > 2*w)
    return rows


def battery(robot, table, choices=((0., "none, powered by a cable"), (14.9, "200 mAh, the drawn pack"), (25., "about 350 mAh"), (40., "about 550 mAh"), (60., "about 850 mAh")), low=-45.):
    """Centre of mass and static tipping angle against battery mass, all else equal. The bigger packs would need a wider torso or a place in the pelvis."""
    st = host.static_state(robot, table, 0., 0.)
    now = robot.design["torso_contents"]["battery"]["mass_g"]
    at = np.array(robot.design["torso_contents"]["battery"]["at"], float)
    r, p = st["frames"]["torso"]
    foot = robot.dims["foot"]
    out = []
    for m, name in choices:
        whole = table["total_g"]+m-now
        com = (st["com"]*table["total_g"]+(m-now)*(r@at+p))/whole
        back = min(com[1]-foot["y"][0], foot["y"][1]-com[1])
        z = com[2]-robot.dims["sole_z"]
        out.append(dict(battery_g=m, pack=name, robot_g=round(whole, 1), com_height_mm=round(z, 1), static_tip_deg=round(math.degrees(math.atan(back/z)), 2)))
    return out


def everything():
    out = dict(material=PA12, layouts=layouts(), robots={})
    for lower in rb.LOWER:
        r = rb.build(lower)
        t = mass_mod.table(r)
        out["robots"][r.id] = dict(heights=heights(r, t), loads=loads(r, t), strength=strength(r, t), battery=battery(r, t))
    return out


if __name__ == "__main__":
    e = everything()
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(json.dumps(e, indent=1)+"\n", encoding="utf-8")
    for k, v in e["robots"].items():
        print(k)
        for part in ("loads", "strength", "battery"):
            for row in v[part]:
                print("  ", json.dumps(row))
        for row in v["heights"]["rows"]:
            print("  ", json.dumps(row))
