"""Batch driver: sweep fault bus x type x Rf, save npz+meta per scenario, build manifest."""
import sys, os, json, time, math, numpy as np, pandas as pd
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import ieee123_dpsim as M, fault_dataset as F

OUT=os.path.join(HERE,"dataset"); os.makedirs(OUT, exist_ok=True)
net=M.load_net()

# ---- scenario grid (demo subset; scale by extending these lists) ----
BUSES = ["7","48","76","95"]          # near-source, mid, two feeder-ends
TYPES = ["AG","ABCG"]
RF    = [0.0, 50.0]                    # bolted + resistive (toward HIF)

manifest=[]
t0=time.time()
for b in BUSES:
    for ft in TYPES:
        for rf in RF:
            df=F.simulate_fault(net, b, ft, rf, save=True, log_currents=True, quiet=True)
            # quick severity feature: min faulted-phase RMS during held window
            t=df["time"].values; post=(t>0.25)
            ph=F.FAULT_TYPES[ft][0]-1
            vfault=math.sqrt(np.mean(df[f"v_{b}_{ph}"].values[post]**2))
            vpre  =math.sqrt(np.mean(df[f"v_{b}_{ph}"].values[(t>0.10)&(t<0.149)]**2))
            manifest.append(dict(name=f"f_{b}_{ft}_R{rf:g}", bus=b, type=ft, Rf=rf,
                                 v_pre=round(vpre,1), v_held=round(vfault,1),
                                 dip_pct=round(100*(vpre-vfault)/vpre,1)))
            print(f"  {b:>3s} {ft:<4s} Rf={rf:>5g}  faulted-ph V: {vpre:6.0f}->{vfault:6.0f} ({manifest[-1]['dip_pct']:5.1f}% dip)")
pd.DataFrame(manifest).to_csv(OUT+"/manifest.csv", index=False)
print(f"\n{len(manifest)} scenarios in {time.time()-t0:.0f}s -> {OUT}")
print("artifacts:", sorted(os.listdir(OUT))[:6], "...")
