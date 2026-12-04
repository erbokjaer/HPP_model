# RMS and EMT tiers (2026-12-03)

The plant model comes in two tiers, each a top model of its own. They share every controller. What differs is the asset's electrical interface and the network.

| | RMS tier | EMT tier |
|---|---|---|
| Top model | `models/HPP_RMS.slx` | `models/HPP_EMT.slx` |
| Network | `models/network/HPP_Network_RMS.slx`: nodal (default) or Simscape phasor, chosen per run (`HPP_network`, `p.net.solverType`) | `models/network/HPP_Network_EMT.slx`: Simscape EMT (time mode) only |
| Assets | `models/assets/<type>_asset_RMS.slx` | `models/assets/<type>_asset_EMT.slx` |
| Steps | everything at `p.sim.Ts` (network: `p.net.phasorTs` if set) | network and converter control at `p.net.emtTs`, controllers at their own rates |
| Used for | HPPC coordination, sweeps, long runs, grid-code studies | short event windows: fault ride-through, weak grid, PLL interaction |

The tier is `p.sim.tier` ("rms" by default). It is set by a case set (`cases.Properties.UserData.tier`: `emt_test` and `pll_scr` are "emt") or by `runCase` / `runSweep` with `Tier=`. A run whose tier differs from the set's own tier saves to `results/<set>_<tier>/`. `topModel(p)` gives the model name, and `caseTier` gives the tier and the results name.

## What is shared and what is not

The assets have three layers:

1. **Asset controller** `<type>_ctrl` (WT: IEC 61400-27-1 Type 4A; PV: WECC REEC_B; BESS: WECC REEC_C). Shared: the same referenced model in both tiers.
2. **Source and mechanics**: the generator system / REGC_A (ramps, Tg, LVPL, LVACM), the available wind or PV power, and the battery energy (SOC). Shared: built by the same code in `buildAsset`.
3. **Electrical interface**, per tier:
   - RMS: the current along the terminal voltage, I = (ip − j iq) V/|V|, P + j Q = V conj(I). This is how IEC 61400-27-1 and WECC REGC_A define it: no PLL and no converter control.
   - EMT: the converter control (`converterControl`: PLL_asset, PI current loop with decoupling and feed-forward, modulation) drives the average-value VSC with its LCL filter in the Simscape EMT network.

The plant controllers (WECC REPC_A), the HPPC, the frequency meters (FreqMeter with its SRF-PLL), the links (delays, unit conversion), the grid and the grid source variants are shared. Both top models log the same signals, so plots and comparisons work unchanged.

The grid frequency model (`Grid frequency`: imposed or swing equation) belongs to the ideal grid source. It sits next to the solver in the nodal network, and inside the grid source's `Ideal` choice in the Simscape networks. With the synchronous machine, f is the machine's speed. In the EMT tier the ideal source has the imposed frequency only (step, profile, phase jump). The swing equation (`grid.sys.swing = 1`) is RMS only; for inertia in EMT, use the machine.

## Interfaces

| Asset model | In | Out |
|---|---|---|
| `<type>_asset_RMS` | P_set, Q_set, V_re, V_im, (P_wind_avail / P_pv_avail) | P, Q, P_avail, I_re, I_im, (SOC) |
| `<type>_asset_EMT` | P_set, Q_set, v_re, v_im, (source), i_re, i_im | P, Q, P_avail, (SOC), m_abc |

Plant injection bus to the network:

- RMS: I_re, I_im (system pu). The nodal network injects it directly. The Simscape phasor network converts it to magnitude and angle for each converter's current source, which feeds L2 (as the nodal network, no Cf).
- EMT: m_abc for each converter's VSC.

## What was removed

| Before | Now |
|---|---|
| `net.simscapeMode`, variant variable `HPP_simscape`, runCase/runSweep option `SimscapeMode` | the tier (`p.sim.tier`, option `Tier`) |
| the converter as a variant (phasor current source / VSC) | one converter per network file |
| the solver variant phasor / EMT / EMT trapezoidal | RMS: the phasor solver; EMT: a variant on `HPP_emtSolver` only |
| PLL_asset and the converter control in the RMS assets; nodal injection along `th_pll` | injection along V/\|V\| |
| `conv.aCur`, the lag on i* for the phasor current source | the RMS asset's own current dynamics (Tg) |
| `conv.lcl` | EMT always has the LCL filter |
| asset outputs ip, iq, th_pll, i_mag, i_ang | see the table above |
| `models/HPP.slx`, `HPP_Network.slx`, `assets/<type>_asset.slx` | the per-tier files |

`pll.asset` and `conv.*` are used by the EMT tier only. `buildHPP` builds both tiers (`Tiers=` restricts it); each top model and network has its own fingerprint and its own Rapid Accelerator target.

## Comparing the models

Two case sets compare the models on the same short events (0.5 pu dip, +0.5 Hz step, 20° phase jump, +30 Mvar Q step, all at 5 s: the runs start from zero output and the Q loops need a few seconds to settle), with the models listed in `cases.Properties.UserData.compare`:

- `cmp_nodal_phasor`: the two RMS networks, nodal and Simscape phasor (10 s runs);
- `cmp_phasor_emt`: RMS phasor and EMT (7 s runs).

`runCompare(set)` runs every case on each model and saves to `results/<set>_<model>/` (`runSweep` option `ResultsName`); `plotCompare(set)` overlays the models, one figure per case (`Export=true`: `results/figures/compare/<set>/`). `Cases=` (numbers or names) runs or plots only some cases; the other saved cases stay. `main.m` does this for a comparison set (with `caseIds`), and for `setName = "all"` it runs every comparison set on its models; `plotAllResults` (debug) draws them with `plotCompare`.

## Open points

- **Tg in the EMT assets.** The PI current loop is the current dynamics there, so Tg in series counts it twice. Kept for now.
- **Cf in the RMS Simscape phasor network**: removed 2026-12-04. It added about 6.5 Mvar capacitive at t = 0 that the nodal network does not have (0.05 pu of each converter's rating). Both RMS networks now have L2 and no Cf; EMT keeps the full LCL filter.
- **Layouts.** The RMS asset uses the coded layout; the EMT asset uses the hand layout `models/layout/asset.json`. The new top models and the RMS asset need a hand layout pass.
- **pll_scr** now runs in EMT. Its 60 s cases need an event window or fewer cases.
- **IEC 61400-27-1 completeness** (Q limitation, grid protection, the MqG modes, Type 4B mechanics, the reference frame rotation, the IEC WPP control): later.
- **A WECC Type 4 WT** (REGC_A + REEC_A) as a second RMS asset template, to check how sensitive the HPPC is to the model family: later.
