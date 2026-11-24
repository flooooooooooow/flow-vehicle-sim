#!/usr/bin/env python3
"""Confirms that the constants typed into tests/assets/test_asset_params.flow still equal the
published values in the Chrono JSON files, and that the generated Flow module is current."""
import json
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
J = os.path.join(ROOT, "assets", "vehicles", "chrono_audi", "json")


def load(n):
    return json.loads(re.sub(r"//[^\n]*", "", open(os.path.join(J, n)).read()))


def main():
    fails = []

    def eq(name, a, b):
        if a != b:
            fails.append("%s: json %r, test %r" % (name, a, b))

    ch = load("audi_Chassis.json")["Components"][0]
    dw = load("audi_DoubleWishbone.json")
    veh = load("audi_Vehicle.json")
    eq("chassis mass", ch["Mass"], 1550.0)
    eq("chassis inertia", ch["Moments of Inertia"], [222.8, 944.1, 1053.5])
    eq("cg", ch["Centroidal Frame"]["Location"], [0, 0, 0.55])
    eq("wheel mass", load("audi_Wheel.json")["Mass"], 11.0)
    eq("tire mass", load("audi_Pac02Tire.json")["Mass"], 11.5)
    eq("spindle", dw["Spindle"]["Mass"], 1.103)
    eq("upright", dw["Upright"]["Mass"], 1.397)
    eq("upper arm", dw["Upper Control Arm"]["Mass"], 1.032)
    eq("lower arm", dw["Lower Control Arm"]["Mass"], 1.611)
    eq("steering link", load("audi_RackPinion.json")["Steering Link"]["Mass"], 1.889)
    eq("axle x", [a["Suspension Location"][0] for a in veh["Axles"]], [1.4412, -1.4803])
    eq("axle z", [a["Suspension Location"][2] for a in veh["Axles"]], [0.25, 0.25])
    eq("wheel centre", dw["Spindle"]["COM"], [0, 0.7979, -0.1199])
    eq("spring", [dw["Spring"]["Spring Coefficient"], dw["Spring"]["Free Length"], dw["Shock"]["Damping Coefficient"]], [500000.0, 0.51, 10000.0])
    eq("brake", load("audi_BrakeSimple.json")["Maximum Torque"], 900)
    eq("driven axle", veh["Driveline"]["Suspension Indexes"], [0])
    eq("conical gear", load("audi_Driveline2WD.json")["Gear Ratio"]["Conical Gear"], 0.2)
    gb = load("audi_AutomaticTransmissionSimpleMap.json")["Gear Box"]["Forward Gear Ratios"]
    eq("gears", [gb[0], gb[5], len(gb)], [0.294, 1.516, 6])
    eng = load("audi_EngineSimpleMap.json")
    full = dict((p[0], p[1]) for p in eng["Map Full Throttle"])
    eq("engine", [full[1000], full[2000], full[4000], full[6500]], [172.8, 250.0, 245.6, 145.4])
    # The generated Flow module must equal what the converter writes now.
    before = open(os.path.join(ROOT, "libraries", "vehicle-sim", "src", "vehicle", "params", "chronoaudi.flow")).read()
    subprocess.run([sys.executable, "-I", os.path.join(ROOT, "tools", "chrono_to_flow.py")], check=True, stdout=subprocess.DEVNULL)
    after = open(os.path.join(ROOT, "libraries", "vehicle-sim", "src", "vehicle", "params", "chronoaudi.flow")).read()
    eq("generated module current", before == after, True)
    if fails:
        print("\n".join(fails))
        return 1
    print("PASS published constants")
    return 0


if __name__ == "__main__":
    sys.exit(main())
