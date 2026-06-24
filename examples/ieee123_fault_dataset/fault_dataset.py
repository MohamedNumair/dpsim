"""IEEE-123 EMT fault dataset generator on DPsim.
Injects a ground fault (SLG/LLG/3LG) at a chosen bus via a 3-phase Switch to ground,
held from t_fault to end, logs all bus voltages + line currents at 50 us, saves npz+meta."""
import dpsimpy, numpy as np, json, math, os, sys, time
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import ieee123_dpsim as M
import pandas as pd

OMEGA = M.OMEGA
OPEN_R = 1e9
# ground-fault types -> faulted phases (to ground)
FAULT_TYPES = {
    "AG":[1], "BG":[2], "CG":[3],
    "ABG":[1,2], "BCG":[2,3], "CAG":[3,1],
    "ABCG":[1,2,3],
}

def closed_matrix(faulted_phases, Rf):
    m = np.zeros((3,3))
    for p in (1,2,3):
        m[p-1,p-1] = max(Rf,1e-6) if p in faulted_phases else OPEN_R
    return m

def simulate_fault(net, fault_bus, ftype, Rf, t_fault=0.15, tf=0.30, dt=50e-6,
                   out_dir=os.path.join(HERE,"dataset"), save=True, log_currents=True, quiet=True):
    name = f"f_{fault_bus}_{ftype}_R{Rf:g}"
    system, nodes, lines = M.build_system(net)
    sw = dpsimpy.emt.ph3.Switch("fault")
    sw.set_parameters(np.diag([OPEN_R]*3), closed_matrix(FAULT_TYPES[ftype], Rf))
    sw.open()
    sw.connect([dpsimpy.emt.SimNode.gnd, nodes[fault_bus]])
    system.add(sw)

    dpsimpy.Logger.set_log_dir(out_dir+"/logs")
    sim = dpsimpy.Simulation(name, dpsimpy.LogLevel.off)
    sim.set_system(system); sim.set_domain(dpsimpy.Domain.EMT); sim.set_solver(dpsimpy.Solver.MNA)
    sim.set_time_step(dt); sim.set_final_time(tf)
    sim.do_init_from_nodes_and_terminals(True)
    # NB: do NOT enable system-matrix recomputation. DPsim's MNA solver precomputes
    # the per-switch-state system matrices; SwitchEvent3Ph selects the faulted matrix
    # at t_fault. (Enabling recomputation mode breaks the switch toggle.)
    sim.add_event(dpsimpy.event.SwitchEvent3Ph(t_fault, sw, True))

    logger = dpsimpy.Logger(name)
    for b in net['buses']:
        logger.log_attribute("v_"+b, "v", nodes[b])
    if log_currents:
        for lname,lc in lines.items():
            logger.log_attribute("i_"+lname, "i_intf", lc)
    sim.add_logger(logger)
    t0=time.time(); sim.run(); rt=time.time()-t0

    df = pd.read_csv(out_dir+f"/logs/{name}.csv"); df.columns=[c.strip() for c in df.columns]
    if save:
        os.makedirs(out_dir, exist_ok=True)
        arr = {c: df[c].values.astype(np.float32) for c in df.columns}
        np.savez_compressed(out_dir+f"/{name}.npz", **arr)
        meta = dict(name=name, fault_bus=fault_bus, fault_type=ftype, Rf=Rf,
                    t_fault=t_fault, t_final=tf, dt=dt, n_steps=len(df),
                    faulted_phases=FAULT_TYPES[ftype], runtime_s=round(rt,2),
                    n_voltage_ch=sum(c.startswith("v_") for c in df.columns),
                    n_current_ch=sum(c.startswith("i_") for c in df.columns))
        json.dump(meta, open(out_dir+f"/{name}.json","w"), indent=1)
        os.remove(out_dir+f"/logs/{name}.csv")        # keep only npz
    if not quiet:
        print(f"{name}: {len(df)} steps, {len(df.columns)-1} ch, {rt:.1f}s")
    return df

if __name__ == "__main__":
    net = M.load_net()
    df = simulate_fault(net, "76", "AG", 0.0, save=False, quiet=False)
    # sanity: phase-A voltage at fault bus before vs after fault
    import numpy as np
    dt=50e-6; t=df["time"].values; c="v_76_0"
    pre = df[c].values[(t>0.10)&(t<0.149)]; post = df[c].values[(t>0.25)&(t<0.30)]
    rms=lambda x: math.sqrt(np.mean(x**2))
    print(f"bus76 phaseA RMS  pre-fault={rms(pre):.1f}V  held-fault={rms(post):.1f}V  (AG bolted -> expect ~0)")
    # neighbor healthy phase B at 76
    cb="v_76_1"; print(f"bus76 phaseB RMS  pre={rms(df[cb].values[(t>0.10)&(t<0.149)]):.1f}V  post={rms(df[cb].values[(t>0.25)&(t<0.30)]):.1f}V")
