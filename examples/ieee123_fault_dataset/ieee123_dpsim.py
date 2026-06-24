"""Programmatic IEEE-123 build in DPsim (emt.ph3) from extracted net.json.
Reusable: build_system() returns (system, nodes, busfaultnodes) for benchmark & faults."""
import dpsimpy, numpy as np, json, math, os

OMEGA = 2*math.pi*60.0
BIG_R = 1e9                 # 'open' series resistance for absent phases
BIG_L = BIG_R/OMEGA         # 'open' series inductance
GND_R = 1e7                 # weak shunt to ground for floating (absent) phases
WORK  = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")

def load_net():
    return json.load(open(os.path.join(WORK,"net.json")))

def _present_phases(net):
    pres = {b:set() for b in net['buses']}
    for l in net['lines']:
        for ph in l['phases']:
            pres[l['bus1']].add(ph); pres[l['bus2']].add(ph)
    for ld in net['loads']:
        pres[ld['bus']].update([1,2,3] if ld['phase']==0 else [ld['phase']])
    for cp in net['caps']:
        pres[cp['bus']].add(cp['phase'])
    pres[net['slack']].update([1,2,3])
    return pres

def _diag(vals, default):
    m = np.zeros((3,3))
    for i in range(3): m[i,i] = default
    for ph,v in vals.items(): m[ph-1,ph-1] = v
    return m

def _line_mats(l):
    ph = l['phases']
    R = np.array(l['R']); X = np.array(l['X']); C = np.array(l['C'])
    R3 = np.zeros((3,3)); X3 = np.zeros((3,3)); C3 = np.zeros((3,3))
    for i,pi in enumerate(ph):
        for j,pj in enumerate(ph):
            R3[pi-1,pj-1] = R[i,j]; X3[pi-1,pj-1] = X[i,j]; C3[pi-1,pj-1] = C[i,j]
    for k in range(3):
        if (k+1) not in ph:
            R3[k,k] = BIG_R; X3[k,k] = BIG_R     # -> L = BIG_R/omega
    return R3, X3/OMEGA, C3

def build_system(net, with_fault_switches=False):
    GND = dpsimpy.emt.SimNode.gnd
    nodes = {b: dpsimpy.emt.SimNode(b, dpsimpy.PhaseType.ABC) for b in net['buses']}
    comps = []
    line_comps = {}
    # ---- slack (ideal 3-phase source) ----
    # DPsim EMT NetworkInjection interprets V_ref as RMS line-to-line and applies
    # the sqrt(2/3) RMS3PH->PEAK1PH conversion internally to get peak L-N.
    vmag = net['slack_vln_rms']*math.sqrt(3.0)              # RMS line-to-line
    a = np.exp(1j*2*np.pi/3)
    Vref = np.array([[vmag],[vmag/a],[vmag*a]], dtype=complex)  # A, B(-120), C(+120)
    ni = dpsimpy.emt.ph3.NetworkInjection("slack")
    ni.set_parameters(Vref, 60.0); ni.connect([nodes[net['slack']]]); comps.append(ni)
    # ---- lines ----
    for l in net['lines']:
        R3,L3,C3 = _line_mats(l)
        pl = dpsimpy.emt.ph3.PiLine("L_"+l['name'])
        pl.set_parameters(R3, L3, C3)
        pl.connect([nodes[l['bus1']], nodes[l['bus2']]]); comps.append(pl)
        line_comps[l['name']] = pl
    # ---- loads ----
    for ld in net['loads']:
        b = nodes[ld['bus']]; P=ld['P']; Q=ld['Q']; vln=ld['vln']
        if ld['phase']==0:                          # balanced 3-phase -> RXLoad
            rl = dpsimpy.emt.ph3.RXLoad("LD_"+ld['name'])
            rl.set_parameters(np.diag([P/3]*3), np.diag([Q/3]*3), vln*math.sqrt(3))
            rl.connect([b]); comps.append(rl)
        else:                                       # 1-phase -> explicit shunt R (+L)
            ph = ld['phase']
            if P>0:
                r = dpsimpy.emt.ph3.Resistor("LDR_"+ld['name'])
                r.set_parameters(_diag({ph: vln*vln/P}, BIG_R))
                r.connect([GND, b]); comps.append(r)
            if Q>0:
                ind = dpsimpy.emt.ph3.Inductor("LDL_"+ld['name'])
                ind.set_parameters(_diag({ph: vln*vln/(OMEGA*Q)}, BIG_L))
                ind.connect([GND, b]); comps.append(ind)
    # ---- capacitors ----
    for cp in net['caps']:
        c = dpsimpy.emt.ph3.Capacitor("C_"+cp['name'])
        c.set_parameters(_diag({cp['phase']: cp['Q']/(OMEGA*cp['vln']**2)}, 0.0))
        c.connect([GND, nodes[cp['bus']]]); comps.append(c)
    # ---- weak ground on absent phases (anti-float) ----
    pres = _present_phases(net)
    for b,phset in pres.items():
        absent = [p for p in (1,2,3) if p not in phset]
        if absent:
            r = dpsimpy.emt.ph3.Resistor("GF_"+b)
            r.set_parameters(_diag({p: GND_R for p in absent}, BIG_R))
            r.connect([GND, nodes[b]]); comps.append(r)
    sys = dpsimpy.SystemTopology(60.0, list(nodes.values()), comps)
    return sys, nodes, line_comps

if __name__ == "__main__":
    net = load_net()
    sys, nodes, lc = build_system(net)
    print(f"Built: {len(net['buses'])} nodes, {len(sys.components)} components")
