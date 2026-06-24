"""Extract IEEE-123 network from OpenDSS into a DPsim-friendly JSON + ground-truth voltages.
Self-consistent benchmark setup: constant-Z loads, frozen unity regulator taps,
delta(phase-pair) loads split into wye-equivalent halves, XFM1/610 dropped."""
import opendssdirect as dss
import numpy as np, json, math

HERE = os.path.dirname(os.path.abspath(__file__))
DSSDIR = os.path.join(HERE, "data", "123Bus")
OMEGA = 2*math.pi*60.0

# ---- bus alias merge (regulators tap=1 + closed switches, ~0 impedance) ----
ALIAS = {"150r":"150","149":"150","9r":"9","25r":"25","160":"60","160r":"60",
         "152":"13","135":"18","197":"97","61s":"61"}
def canon(bus):
    bus = bus.lower()
    seen=set()
    while bus in ALIAS and bus not in seen:
        seen.add(bus); bus = ALIAS[bus]
    return bus

def parse_bus(s):
    """'25r.1.3' -> ('25r',[1,3]); '149' -> ('149',[])"""
    p = s.split(".")
    name = p[0]
    nodes = [int(x) for x in p[1:]] if len(p)>1 else []
    return name, nodes

dss.Command("Redirect "+os.path.join(DSSDIR,"IEEE123Master.dss"))
# --- make benchmark self-consistent ---
# 1) freeze regulators: disable controls, set taps to 1.0
dss.Command("Set Controlmode=OFF")
for t in dss.Transformers.AllNames():
    dss.Transformers.Name(t)
    if dss.Transformers.NumWindings()>=2:
        dss.Transformers.Wdg(2); dss.Transformers.Tap(1.0)
# 2) drop XFM1 (delta-delta load xfmr, no load on 610)
dss.Command("Disable Transformer.XFM1")
# 3) all loads -> constant impedance (model=2); split phase-pair (delta) loads
delta_split = []
for ld in dss.Loads.AllNames():
    dss.Loads.Name(ld)
    dss.Command(f"Edit Load.{ld} model=2")
dss.Solution.Solve()
print("Converged:", dss.Solution.Converged(), "iters", dss.Solution.Iterations())

# ---------- extract LINES ----------
lines=[]
for ln in dss.Lines.AllNames():
    dss.Lines.Name(ln)
    if ln.lower().startswith("sw"):   # switches: merged via ALIAS, skip element
        continue
    b1,n1 = parse_bus(dss.Lines.Bus1()); b2,n2 = parse_bus(dss.Lines.Bus2())
    nph = dss.Lines.Phases()
    phases = n1 if n1 else list(range(1,nph+1))
    if "open" in b1.lower() or "open" in b2.lower():   # normally-open switch stub
        continue
    L = dss.Lines.Length()
    R = np.array(dss.Lines.RMatrix()).reshape(nph,nph)*L     # ohm
    X = np.array(dss.Lines.XMatrix()).reshape(nph,nph)*L     # ohm
    C = np.array(dss.Lines.CMatrix()).reshape(nph,nph)*L*1e-9  # F (cmatrix nF/len)
    lines.append(dict(name=ln, bus1=canon(b1), bus2=canon(b2), phases=phases,
                      R=R.tolist(), X=X.tolist(), C=C.tolist()))

# ---------- extract LOADS (as constant-Z spec: per-phase P,Q at Vnom_LN) ----------
loads=[]
for ld in dss.Loads.AllNames():
    dss.Loads.Name(ld)
    elem = "Load."+ld
    dss.Circuit.SetActiveElement(elem)
    busfull = dss.CktElement.BusNames()[0]
    b,nodes = parse_bus(busfull)
    kw = dss.Loads.kW(); kvar = dss.Loads.kvar(); kv = dss.Loads.kV()
    nph = dss.Loads.Phases()
    is_delta = (dss.Loads.IsDelta()==1) if hasattr(dss.Loads,"IsDelta") else False
    conn = dss.Properties.Value("conn").strip().lower()
    if conn=="delta" and len(nodes)==2:
        # phase-pair load -> split into two wye-equiv halves, Vln=2400
        for ph in nodes:
            loads.append(dict(name=ld+f"_w{ph}", bus=canon(b), phase=ph,
                              P=kw*1e3/2.0, Q=kvar*1e3/2.0, vln=2400.0, kind="1ph"))
    elif nph==3 and conn=="wye":
        loads.append(dict(name=ld, bus=canon(b), phase=0,  # 0 => balanced 3ph
                          P=kw*1e3, Q=kvar*1e3, vln=kv*1e3/math.sqrt(3), kind="3ph"))
    else:
        ph = nodes[0] if nodes else 1
        vln = kv*1e3  # 1ph wye kV is already L-N (2.4)
        loads.append(dict(name=ld, bus=canon(b), phase=ph,
                          P=kw*1e3, Q=kvar*1e3, vln=vln, kind="1ph"))

# ---------- extract CAPACITORS ----------
caps=[]
for cp in dss.Capacitors.AllNames():
    dss.Capacitors.Name(cp)
    dss.Circuit.SetActiveElement("Capacitor."+cp)
    b,nodes = parse_bus(dss.CktElement.BusNames()[0])
    nph = dss.CktElement.NumPhases(); kvar = dss.Capacitors.kvar(); kv = dss.Capacitors.kV()
    if nph==3:
        vln = kv*1e3/math.sqrt(3); qph = kvar*1e3/3.0
        for ph in (1,2,3):
            caps.append(dict(name=cp+f"_{ph}", bus=canon(b), phase=ph, Q=qph, vln=vln))
    else:
        ph = nodes[0] if nodes else 1
        caps.append(dict(name=cp, bus=canon(b), phase=ph, Q=kvar*1e3, vln=kv*1e3))

# ---------- ground-truth bus voltages (V, per phase) ----------
gt={}
allbuses = dss.Circuit.AllBusNames()
for bn in allbuses:
    dss.Circuit.SetActiveBus(bn)
    nodes = list(dss.Bus.Nodes())
    vmag = dss.Bus.VMagAngle()[0::2]
    kvbase = dss.Bus.kVBase()*1e3  # L-N base
    cb = canon(bn)
    d = gt.setdefault(cb, {})
    for nd,vm in zip(nodes,vmag):
        if nd in (1,2,3):
            d[str(nd)] = dict(vmag=vm, vbase=kvbase)

# build bus set
busset = set()
for l in lines: busset.add(l["bus1"]); busset.add(l["bus2"])
net = dict(slack="150", slack_vln_rms=2401.78, lines=lines, loads=loads, caps=caps,
           buses=sorted(busset))
json.dump(net, open(os.path.join(HERE,"data","net.json"),"w"), indent=1)
json.dump(gt,  open(os.path.join(HERE,"data","gt.json"),"w"),  indent=1)
print(f"lines={len(lines)} loads={len(loads)} caps={len(caps)} buses={len(busset)}")
print("sample GT bus 1:", gt.get("1"))
print("sample GT bus 95:", gt.get("95"))
