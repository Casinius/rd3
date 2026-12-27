# Vehicle research batch 07 — partial verification report

Batch input: `dossier-07.md` (mgre, msv0, msv1, msv2, mtru, musc, pada, pcch). Research date: 2026-12-26. This pass covers the two shared Caterham entries `msv1` and `pcch`; the other six cars in this batch remain open (not asserted here).

## msv1 / pcch — merged shared family fields

- Both assets are labeled `Caterham 7TRACK / CT7` and point to the same Caterham Seven family. Period evidence used: Caterham Cars “The Caterham Seven Range” 2002 UK brochure PDF, archived at `../../sources/caterham-seven-2002.md`.
- Verified shared family dimensions (medium confidence): non-SV models (Classic, Roadsport, Superlight) all use a **2225 mm** wheelbase; SV is 2305 mm. Game dossier values (1.600 m wheelbase, 1.67/1.612 m tracks) do not match any period Seven variant.
- Front suspension: adjustable double wishbone with anti-roll bar (all trims). Rear: de Dion axle located by lower A-frame and upper radius arm (Classic/Roadsport) or Watts linkage (Superlight). Coil springs are the family layout.
- Not merged: track widths (1270/1336/1446 mm vary by trim), mass (460–550 kg by model), engine/torque, gear ratios and exact trim/year (asset is a generic CT7).
- Merged into `vehicles.toml`: prototype family identity and medium confidence, wheelbase 2.225 m with axle positions ±1.1125 m, front topology `double_wishbone` + `linear`, rear `spring_kind = "linear"`. Rear topology is left as the class prior because the schema has no de Dion/trailing-arm type; this is an explicit known approximation.

## Remaining open items

mgre already has an existing MG XPower SV-R merge; msv0, msv2, mtru, musc and pada have no merged values from this pass.
