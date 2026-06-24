# IEEE-123 EMT Fault Dataset on DPsim

A **programmatic, validated** IEEE-123 node test-feeder model in DPsim (`emt.ph3`), plus a
fault-dataset generator that produces 50 µs EMT fault waveforms (bus voltages + line
currents) for ANN/GNN fault localization & classification.

This is the proof-of-concept companion to the feasibility report in
`docs/DPsim_vs_Simulink_PSCAD_FaultDataset_Assessment.md`.

## Status

| Stage | Result |
| --- | --- |
| IEEE-123 built programmatically in `emt.ph3` | ✅ 119 nodes, 377 components |
| **Steady-state benchmark vs OpenDSS** | ✅ **mean err 0.11 %, max 0.21 %** over 244 active bus-phase voltages |
| Fault injection (SLG / LLG / 3LG, bolted→HIF) | ✅ event-driven `Switch` to ground |
| 50 µs waveform logging + ML-ready save | ✅ `.npz` per scenario + `manifest.csv` |

## Pipeline

```
get_ieee123.sh      # 1. download canonical IEEE-123 OpenDSS model (ground truth source)
extract.py          # 2. OpenDSS -> data/net.json (topology) + data/gt.json (ground-truth V)
ieee123_dpsim.py    # 3. build the emt.ph3 network from net.json  (the reusable translator)
benchmark.py        # 4. run EMT, compare steady-state RMS V to OpenDSS  -> must pass <~0.3%
fault_dataset.py    # 5. inject one ground fault, log 50us waveforms, save npz+meta
run_dataset.py      # 6. batch sweep (bus x type x Rf) -> dataset/ + manifest.csv
```

```bash
pip install dpsim opendssdirect.py pandas
./get_ieee123.sh
python3 extract.py        # -> data/net.json, data/gt.json
python3 benchmark.py      # -> "Mean|err|=0.112%  Max|err|=0.209%"
python3 run_dataset.py    # -> dataset/*.npz + dataset/manifest.csv
```

## Why this design (key engineering decisions)

DPsim is a transmission/balanced-oriented dynamic simulator; IEEE-123 is a heavily
**unbalanced** distribution feeder. The gap is bridged as follows:

1. **No OpenDSS importer exists in DPsim**, so `extract.py` uses `opendssdirect` to read the
   canonical model and emit a clean `net.json` (line 3×3 R/X/C, loads, caps, topology).
   This *is* the OpenDSS→DPsim translator recommended in the assessment report.
2. **DPsim's power flow is positive-sequence only** → it cannot solve an unbalanced feeder.
   So we validate via **EMT steady state**: cold-start the EMT sim, let the linear network
   settle (~10 cycles), and compare per-phase RMS to OpenDSS. Apples-to-apples is ensured by
   running OpenDSS with the *same* model: constant-Z loads, frozen unity regulator taps.
3. **`emt.ph3` is inherently 3-phase**; IEEE-123 has many 1-/2-phase laterals. Each line is a
   3×3 `PiLine` with the real impedance on present phases and an *open* (1 GΩ) on absent
   phases; absent phases get a weak 10 MΩ shunt to ground to prevent floating nodes. This
   residual is the entire 0.2 % benchmark error.
4. **`RXLoad` needs an invertible 3×3 power matrix** (works only for balanced 3-phase loads).
   Single-phase loads are therefore modelled as explicit per-phase shunt **R ∥ L**.
5. **Regulators / closed switches** (≈ zero impedance, taps frozen) are merged at the bus
   level (`ALIAS` map in `extract.py`). This freezes regulator action — valid for a 0.3 s
   fault transient and standard for EMT fault studies.
6. **Fault mechanism**: a 3-phase `emt.ph3.Switch` to ground, `open` pre-fault (1 GΩ),
   `closed` at `t_fault` via `SwitchEvent3Ph`. The closed-resistance **3×3 matrix** selects
   which phases fault and the fault resistance `Rf` — directly mirroring your Simscape
   `R_fg` design. **Do not enable `do_system_matrix_recomputation`**: DPsim precomputes the
   per-switch-state matrices and the event selects the faulted one (recomputation mode
   silently breaks the toggle — this was verified).

## Fault types supported

Ground faults via the shunt switch: `AG, BG, CG, ABG, BCG, CAG, ABCG`, each with arbitrary
`Rf` (bolted 1 µΩ → high-impedance kΩ). The closed-R matrix puts `Rf` on faulted phases and
1 GΩ on healthy phases.

> **Phase-to-phase (no ground) faults** (`AB, BC, CA` — your `R_fpp` branches) are **not yet
> implemented**: bridging two phases of one node needs node-phase splitting, since `emt.ph3`
> stamps phase-to-corresponding-phase only. This is the one documented gap (see report §3).

## Output format

One `.npz` per scenario (float32), columns = `time`, `v_<bus>_<0|1|2>` (per-phase node
voltage, instantaneous EMT volts), `i_<line>_<0|1|2>` (per-phase line current). A sibling
`.json` holds metadata (fault bus, type, Rf, timing, channel counts). `manifest.csv` indexes
all scenarios with a quick severity feature (pre/held faulted-phase RMS and % dip).
Default scenario: 0.30 s @ 50 µs = 6001 samples, 357 voltage + 354 current channels.
Add post-processing noise (SNR sweep) at load/train time — keep the simulator output clean.

> Note: DPsim lowercases logged attribute names, so line `L73` is stored as columns
> `i_l73_0/1/2`. Validated signatures: a bolted A-G at bus 76 drives the feeding-line
> faulted-phase current 105 A → 2830 A; an Rf=50 Ω HIF barely moves voltage
> (2246→2249 V) yet still shows a current rise (105→148 A) — the voltage-blind,
> current-visible regime that motivates ML-based HIF detection.

## Mapping to the dataset spec (dimensions 1–9)

| Dimension | Status here | How to scale |
| --- | --- | --- |
| 1 Measurement locations | ✅ all bus V + line I logged | subselect channels downstream |
| 2 Fault locations | ✅ any bus (`BUSES` list) | extend list to all 119 buses |
| 3 Fault resistance (→HIF) | ✅ `RF` sweep | extend list e.g. `[0,1,10,50,200,1000,2000]` |
| 4 Load level | ⏳ hook ready | scale `net['loads']` P/Q before build |
| 5 Micro load changes | ⏳ | add load-attribute events (do at train time per your note) |
| 6 Gaussian noise (SNR) | ⏳ post-proc | apply in NumPy at load time (your existing script) |
| 7 Switch reconfiguration | ⏳ | toggle `ALIAS`/line presence for 2-stage configs |
| 8 DERs (PV/Wind/EV) | ⏳ | add `emt.ph3.AvVoltageSourceInverterDQ` at chosen buses |
| 9 Other feeders / N-1,N-2 | ✅ translator generalizes | point `extract.py` at IEEE-13/34/37 OpenDSS models |

Items 1–3 are fully automated; 4–8 have clear, small hooks. The translator (steps 1–3) is
the reusable asset that makes dimension 9 (other feeders) cheap.

## Performance

~9 s wall-clock per scenario (0.30 s sim, 711 logged channels) single-threaded on this
environment. Scenarios are independent → embarrassingly parallel across cores/nodes.
