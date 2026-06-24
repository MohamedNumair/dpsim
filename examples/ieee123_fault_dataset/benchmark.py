import dpsimpy, numpy as np, json, math, os, sys
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import ieee123_dpsim as M

net = M.load_net()
gt  = json.load(open(os.path.join(HERE,"data","gt.json")))
system, nodes, lines = M.build_system(net)

dpsimpy.Logger.set_log_dir(os.path.join(HERE,"logs"))
sim = dpsimpy.Simulation("ieee123emt", dpsimpy.LogLevel.off)
sim.set_system(system); sim.set_domain(dpsimpy.Domain.EMT); sim.set_solver(dpsimpy.Solver.MNA)
DT=50e-6; TF=0.30
sim.set_time_step(DT); sim.set_final_time(TF)
sim.do_init_from_nodes_and_terminals(True)
logger = dpsimpy.Logger("ieee123emt")
for b in net['buses']:
    logger.log_attribute("v_"+b, "v", nodes[b])
sim.add_logger(logger)
print("running EMT %.2fs @ %gus ..." % (TF, DT*1e6))
sim.run()

# ---- read CSV, compute per-phase RMS over last cycle ----
import pandas as pd
csv = os.path.join(HERE,"logs","ieee123emt.csv")
df = pd.read_csv(csv)
df.columns = [c.strip() for c in df.columns]
ncyc = int(round((1/60.0)/DT))         # samples per 60Hz cycle
tail = df.iloc[-ncyc:]
def rms(col): return math.sqrt(np.mean(tail[col].values**2))

rows=[]
for b in net['buses']:
    if b not in gt: continue
    for ph in (1,2,3):
        col = f"v_{b}_{ph-1}"           # EMT 3ph node -> 3 columns _0,_1,_2
        if col not in df.columns: continue
        if str(ph) not in gt[b]: continue   # phase not present in GT
        v_dpsim = rms(col)
        v_gt    = gt[b][str(ph)]['vmag']
        rows.append((b, ph, v_gt, v_dpsim, 100*(v_dpsim-v_gt)/v_gt))

err = np.array([r[4] for r in rows])
vgt = np.array([r[2] for r in rows])
vdp = np.array([r[3] for r in rows])
print(f"\nCompared {len(rows)} bus-phase voltages (active phases only)")
print(f"Mean |err| = {np.mean(np.abs(err)):.3f}%   Max |err| = {np.max(np.abs(err)):.3f}%")
print(f"RMS err    = {math.sqrt(np.mean(err**2)):.3f}%")
print("\nWorst 12:")
for r in sorted(rows, key=lambda x:-abs(x[4]))[:12]:
    print(f"  bus {r[0]:>4s} ph{r[1]}  GT={r[2]:7.1f}V  DPsim={r[3]:7.1f}V  err={r[4]:+6.2f}%")
print("\nSlack & sample buses:")
for b in ["150","1","48","60","76","95","450","83"]:
    s="  ".join(f"ph{p}:{rms(f'v_{b}_{p-1}')/ (gt[b][str(p)]['vbase']):.4f}pu" for p in (1,2,3) if str(p) in gt.get(b,{}))
    print(f"  bus {b:>4s}: {s}")
