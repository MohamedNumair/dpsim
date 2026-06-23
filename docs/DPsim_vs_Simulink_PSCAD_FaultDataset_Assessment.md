# DPsim for the IEEE-123 EMT Fault Dataset — Feasibility Assessment

*Evaluation of `sogno-platform/dpsim` (this fork: `MohamedNumair/dpsim`) as a replacement for Simulink/Simscape & PSCAD for generating 50 µs EMT fault waveforms.*
*Date: 2026-06-23.*

---

## 0. TL;DR / Verdict

**DPsim can replace Simulink/PSCAD for the *fault-injection + waveform-logging engine* of this project, and it is dramatically better suited to the "thousands of automated scenarios" goal** (it is a free, scriptable C++/Python library with no GUI, no licence server, no per-seat cost, and 50 µs EMT is an explicitly supported design point).

**BUT there is one large gap you must budget for: DPsim has no IEEE-123 model and no importer for unbalanced distribution networks (OpenDSS / `.dss`).** Its EMT solver and 3-phase components *can* represent an unbalanced feeder, but you have to **build the network programmatically yourself** (or write an OpenDSS→DPsim translator), and a few distribution-specific devices (**voltage regulators / LTC tap control, switched-capacitor control**) are **not provided as ready components** and must be modelled by hand.

So the honest answer to "how easy is this":
- **Fault mechanism, 50 µs EMT, automation, scenario sweeps, data saving → easy / native.** This is exactly what DPsim is for.
- **Getting the IEEE-123 feeder itself into DPsim with its unbalance, laterals, and regulators → this is the real work.** Plan for a network-builder/translator effort (estimate in §7).

Recommendation: **prototype on a small feeder first** (IEEE 13/34, which DPsim-style 3-phase modelling handles cleanly), validate against your OpenDSS/Simscape results, *then* scale to 123. Keep OpenDSS as the source-of-truth topology and write a one-time exporter.

---

## 1. What DPsim actually is

From `README.md` and the source tree:

- A **solver library** for dynamic power-system simulation, core in **C++**, exposed as a **Python module (`dpsimpy`)** — embeddable in any Python script. This is the key advantage over Simulink/PSCAD for dataset generation: **no GUI in the loop, fully scriptable, parallelizable.**
- Supports **EMT** (electromagnetic transient) and **DP** (dynamic phasor) + **SP** (static/positive-sequence) domains, plus a **power-flow solver** used to initialise dynamic runs.
- **Real-time capable with time steps down to 50 µs** (README line 18) — your exact target resolution.
- Solver is **MNA (Modified Nodal Analysis)** with sparse LU/KLU factorization; supports **system-matrix recomputation** at runtime (needed when a switch/fault changes the admittance matrix).
- Licence: **MPL-2.0** (permissive, fine for academic dataset + paper).

### EMT 3-phase ("Ph3") component library (the relevant one)
`dpsim-models/src/EMT/` provides 3-phase EMT models including:
`VoltageSource`, `NetworkInjection` (slack), `PiLine`, `RxLine`, `Resistor/Inductor/Capacitor`, `RXLoad`, `Transformer`, `Switch` & `SeriesSwitch` (fault element), reduced-order & VBR `SynchronGenerator` (3rd–6th order), and inverter models (`AvVoltageSourceInverterDQ`) for DER.

> The Ph3 models carry **3×3 matrix parameters**, so phase unbalance and mutual coupling *can* be represented — this is what makes a distribution feeder physically possible in DPsim, unlike a purely positive-sequence tool.

---

## 2. Is there an existing IEEE-123 model? — **No.**

I searched the whole repo. The shipped grids are:

| Available test systems | Domain |
| --- | --- |
| CIGRE MV (with/without DG, with load step) | PF/SP/DP/EMT |
| WSCC 9-bus | SP/DP/EMT |
| IEEE LV (low-voltage) feeder — power flow only | PF |
| IEEE 39-bus (CIM) | EMT |
| Matpower cases: case9, case14, case145, case300 | PF/SP/DP |

There is **no IEEE 123-node feeder**, and **no IEEE 13/34/37** distribution feeder either. The closest *distribution* artefacts are CIGRE MV and "IEEE_LV_powerflow" — neither is what you need, and neither is EMT-fault ready out of the box.

---

## 3. How you would model IEEE-123 in DPsim

There are three import paths in the codebase, and a fourth (manual) that you will most likely end up using:

| Path | Reader | Reality for IEEE-123 |
| --- | --- | --- |
| **CIM / CGMES XML** | `dpsim-models/CIM/Reader.cpp`, `dpsimpy.CIMReader` | Targets **transmission** CGMES. You *could* export IEEE-123 to CIM, but distribution CIM with single-phase laterals + regulators is fragile and the reader is not exercised on unbalanced feeders. High risk. |
| **Matpower `.m`** | `python/src/dpsim/matpower.py` (`dpsim.matpower.Reader`) | **Positive-sequence / balanced only.** It collapses everything to single-phase equivalents (for EMT it uses `Math.singlePhaseParameterToThreePhase`, i.e. *balanced* 3-phase). It **cannot represent IEEE-123's unbalance, single/two-phase laterals, or regulators.** Not suitable. |
| **CSV** | `dpsim-models/CSVReader.cpp` | For time-series (load/profile) input, not topology. |
| **Programmatic build (Python)** | n/a — you write it | **The realistic path.** Instantiate `dpsimpy.emt.ph3.*` nodes/components directly and wire the 123-node topology, line 3×3 impedance matrices, transformer connections, and loads from your existing OpenDSS data. |

### ⚠️ There is **no OpenDSS / `.dss` importer** (confirmed by search — zero hits).
Since your IEEE-123 source-of-truth is OpenDSS, the clean approach is to **write a one-time OpenDSS→DPsim exporter**: use the OpenDSS COM/`py_dss_interface`/`opendssdirect.py` API to pull buses, line geometries/`Linecode` Z-matrices, transformer windings, loads, capacitors, and regulator settings, and emit a Python script (or JSON) that constructs the equivalent `dpsimpy.emt.ph3` network. This is the single biggest work item.

### Components you must hand-model (not shipped):
- **Voltage regulators / LTC tap changers with line-drop compensation** — IEEE-123 has several. DPsim has `EMT_Ph3_Transformer` but **no tap-changer control loop**. For an EMT fault dataset you can usually **freeze taps at their power-flow-solved positions** (a fault transient is sub-second; regulators don't move meaningfully in 0.3 s), i.e. bake the tap ratio into a fixed transformer ratio. Document this assumption.
- **Switched shunt capacitors with control** — model as fixed `EMT_Ph3_Capacitor` at their pre-fault state (same freezing argument).
- **Distributed loads along line sections** — split into lumped loads at section ends (standard practice; matches what OpenDSS does internally anyway).

> Net: the *physics* (unbalanced 3-phase EMT at 50 µs) is fully supported; the *data on-ramp* for an unbalanced distribution feeder is the missing piece you build once.

---

## 4. Fault mechanism — maps **directly** onto your Simscape design

Your Simscape design uses pre-placed Variable Resistor branches (per-phase-to-ground `R_fg`, phase-pair `R_fpp`), inactive = 1 GΩ, active = Rf, tunable at runtime. **DPsim's `EMT::Ph3::Switch` is the same idea:** a switch with an **open resistance** and a **closed resistance**, toggled by a scheduled event.

From `EMT_ReducedOrderSG_VBR_Load_Fault.cpp`:
```cpp
auto fault = CPS::EMT::Ph3::Switch::make("Br_fault", logLevel);
fault->setParameters(Math::singlePhaseParameterToThreePhase(switchOpen),   // e.g. 1e9  Ω  (≈ your 1 GΩ)
                     Math::singlePhaseParameterToThreePhase(switchClosed)); // e.g. Rf
fault->openSwitch();
fault->connect({EMT::SimNode::GND, n1EMT});      // to-ground fault at node n1
...
simEMT.doSystemMatrixRecomputation(true);         // <-- required: fault changes the admittance matrix
auto sw1 = SwitchEvent3Ph::make(startTimeFault, fault, true);   // close at t = 0.15 s
auto sw2 = SwitchEvent3Ph::make(endTimeFault,   fault, false);  // (optional) open to clear
simEMT.addEvent(sw1);
simEMT.addEvent(sw2);
```

Key points for your spec:
- **Per-phase control / fault type (SLG, LL, LLG, 3φ):** `Switch::setParameters` takes **3×3 matrices**. Set the closed-resistance matrix so only the faulted phases get `Rf` (and the rest stay at open resistance) — this gives you A-g, B-g, AB, ABC, etc. from one component, exactly like your `R_fg`/`R_fpp` scheme. You can pre-place a switch at every bus and only "close" the one(s) for a given scenario.
- **Fault resistance sweep (0.1 … 2000 Ω, toward HIF):** just change the closed-resistance value per run. For HIF specifically, you can also drive a *time-varying* closed resistance via the `ControlledCurrentSource`/`Resistor` attributes if you later want nonlinear HIF models.
- **Hold-to-end vs clearing:** add only the closing event (your "held fault"), or add closing + opening (clearing). Trivial.
- **"Bolted" 1 µΩ:** set closed resistance to 1e-6 — but watch conditioning; KLU handles it, but validate.

This is a **clean 1:1 port of your fault concept**, and arguably simpler than Simscape because there is no GUI and no recompilation — all parameters are set at runtime in Python.

---

## 5. Mapping your dataset spec (items 1–9) to DPsim

| Your dimension | DPsim support | Notes |
| --- | --- | --- |
| **1. Measurement locations** | ✅ Native | `logger.log_attribute(...)` any node `v` and any component current `i`. Log all, subselect downstream. |
| **2. Fault locations** | ✅ Native | Pre-place a `Switch` at every bus; activate per scenario. Loop in Python. |
| **3. Fault resistances (→ HIF)** | ✅ Native | Per-run `setParameters`. Linear Rf trivial; nonlinear HIF = small custom model. |
| **4. Load changes (levels)** | ✅ Native | Scale `RXLoad` P/Q per run, or set via attributes. |
| **5a. Micro load changes (recovering)** | ✅ via events | Schedule load-attribute change events mid-run (same `add_event` mechanism). |
| **5b. Continuous small load drift** | ⚠️ Possible | Either many small stepped events, or feed a profile via `CSVReader` / set the load attribute each step from a Python callback. Doable but you wire it. (You noted this is also doable at training time.) |
| **6. Gaussian noise (SNR sweep)** | ✅ Post-process | DPsim outputs clean waveforms; add noise in NumPy at load/batch time (you already have a script). Keep it out of the simulator. |
| **7. Switch reconfiguration (2-stage, no islanding)** | ✅ via Switch | Model tie/sectionalizing switches as `Switch` components; set open/closed per configuration. Your OpenDSS `_OPEN` trick → just instantiate that line's switch open. |
| **8. With DERs (PV/Wind/EV, varying location)** | ✅ Mostly | `AvVoltageSourceInverterDQ` (grid-following inverter) for PV/Wind/EV; place at any node, loop locations for GNN variety. Wind/EV specifics = parameter choices, not new components. |
| **9. Different feeders (13/34/37/123/…)** | ⚠️ Build each | No feeders shipped. Each needs the §3 network-build/translate effort. The exporter pays off most here. |
| **N-1 / N-2 variations** | ✅ Native | Open lines = open `Switch` / omit component. Programmatic. |

**Bottom line:** items 1–7 are well within DPsim's wheelhouse and *easier to automate than in Simulink*. Item 8 is supported. Item 9 is where the cost sits, and it's a one-time-per-feeder cost.

---

## 6. How results are saved

DPsim writes **plain CSV** via `DPsim::DataLogger` (`dpsim/src/DataLogger.cpp`), driven from Python as `dpsimpy.Logger`.

- **Format:** one **wide CSV** per simulation. First column `time`, then one column per logged attribute, comma-separated (fixed-width, scientific notation). Example header: `time, v1_0, v1_1, v1_2, i_line5_0, ...`.
- **3-phase logging:** an EMT Ph3 node voltage is a 3×1 matrix → logged as **3 columns** (one per phase) automatically. A line current likewise → 3 columns. This directly gives you your "271 bus-V + 241 line-I channels" style layout (you choose what to log).
- **Downsampling:** `DataLogger(name, enabled, downsampling)` — log every N-th step. (You'd keep N=1 for true 50 µs.)
- **Reading back:** parse with `pandas.read_csv` (whitespace/`,`); DPsim also ships time-series helpers. Your `yout [512 × 6001]` becomes a CSV of 6001 rows (0.3 s / 50 µs + 1) × (1 + n_channels).
- **Real-time / streaming option:** `RealTimeDataLogger` and the **VILLASnode** interface exist if you ever want to stream instead of file-dump (not needed for offline dataset generation).

You set it up like:
```python
logger = dpsimpy.Logger(sim_name)
for n in system.nodes:           # log every bus voltage
    logger.log_attribute(f"v_{n.name()}", "v", n)
for c in line_components:         # log line currents
    logger.log_attribute(f"i_{c.name()}", "i_intf", c)
sim.add_logger(logger)
```
→ produces `logs/<sim_name>/<sim_name>.csv`.

For a large dataset I'd recommend a thin post-step that converts each CSV to **Parquet/HDF5 + a metadata row** (fault bus, type, Rf, load level, DER set, config, feeder) — DPsim gives you the raw CSV; the ML-ready packaging is your existing pipeline.

---

## 7. Effort & risk assessment

| Work item | Effort | Risk |
| --- | --- | --- |
| Build/install DPsim (`pip install dpsim` or build from this repo) | Low | Low |
| Reproduce a shipped EMT fault example (SMIB/CIGRE) at 50 µs | Low (½ day) | Low |
| **OpenDSS→DPsim exporter for one feeder (13/34)** | **Medium (3–5 days)** | **Medium** — line Z-matrices, transformer connections, regulator tap freezing |
| Validate small feeder vs OpenDSS/Simscape (power-flow + fault waveform) | Medium (2–3 days) | Medium — must match unbalance & fault currents |
| Scale exporter to IEEE-123 (regulators, laterals, caps) | Medium | Medium — regulator/cap freezing assumptions |
| Scenario sweep driver (faults × Rf × loads × configs × DER) + parallel runs | Low–Medium | Low — pure Python, embarrassingly parallel |
| Dataset packaging (CSV→Parquet + metadata + noise at train time) | Low (you have it) | Low |

**Biggest risks to call out now:**
1. **Validation burden.** You must prove DPsim's unbalanced fault currents match your OpenDSS/Simscape reference before trusting 100k samples. Budget real time here.
2. **Regulator/cap dynamics** are approximated by freezing — fine for 0.3 s transients, but document it; a reviewer will ask.
3. **`doSystemMatrixRecomputation(true)`** is required whenever a switch toggles; with a switch at every bus this is cheap (KLU refactorization) but verify performance on 123 nodes × thousands of runs.
4. **Numerical conditioning** at bolted (1 µΩ) and HIF (kΩ) extremes — sweep-test the solver at both ends.

---

## 8. Should it replace Simulink/PSCAD here?

**For this dataset-generation use case: yes, it's the better tool**, provided you accept the one-time network-import investment:

- ✅ **Free, open, scriptable, no GUI, no licence ceiling** on parallel runs — decisive for generating large, varied datasets (your items 1–9 combinatorics).
- ✅ **50 µs EMT, 3-phase unbalanced, runtime-tunable fault switches** — matches your spec natively.
- ✅ **Reproducible** (code + params in git) — strong for a *dataset paper* (Martha + Chris): others can regenerate.
- ❌ **No IEEE-123 / distribution importer** — you build the on-ramp once per feeder.
- ❌ **No turnkey regulator/cap/HIF controls** — approximate or hand-model.

PSCAD/Simscape win only on: rich GUI library of distribution devices, built-in regulators/HIF blocks, and (Simscape) direct programmatic Simscape model build that you *already have working*. If your Simscape IEEE-123 generator is already producing correct waveforms, the rational move is **not** a full rewrite — it's to **prototype DPsim on a 13/34-node feeder, validate, and decide** whether the licensing/scaling/reproducibility wins justify porting 123. The exporter is the pivot: write it once and feeders 13/34/37/123/800 in item 9 become cheap.

---

## 9. Suggested next steps

1. `pip install dpsim`; run `examples/Notebooks/Circuits/EMT_SynGenDQ7odTrapez_SMIB_Fault.ipynb` to confirm 50 µs EMT + fault + CSV logging end-to-end.
2. Hand-build **IEEE-13** in `dpsimpy.emt.ph3` (small, unbalanced, has a regulator) → validate power flow and a single A-g fault vs OpenDSS.
3. Write the **OpenDSS→DPsim exporter** (buses, linecodes/Z-matrices, transformers, loads, caps, regulator taps frozen).
4. Build the **scenario driver** (loops for §5 dimensions 1–9) writing one CSV + metadata row per run; parallelize across cores.
5. Run IEEE-123, validate against your existing Simscape dataset on a few anchor scenarios, then scale.

*(A minimal runnable Python skeleton for steps 1–4 can be generated on request.)*
