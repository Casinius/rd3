# Vehicle research batch 03 — independent real-prototype verification

Batch: `v8su, typr, typ2, 4wdr, 60gp, 60gt, 70gt, 80gp`.
Research date: 2026-12-26. Evidence was collected from local cached pages and public period specifications; low-confidence or conflicting fields remain documented here and were **not** merged into `vendor/rd3-core/data/vehicles.toml`.

## v8su — NOT merged (conflict with existing audit)

- Asset label: `Ford Falcon BU TRACK PRO SIM`; possible period car: 2003–2005 Ford Falcon BA V8 Supercar. Candidate figures found: dry mass 1350–1355 kg, wheelbase ~2788 mm (AU 2002, unverified for BA), tracks ~1632/1610 mm, front double-wishbone coil-over (Eibach/Ohlins), rear live axle 4-link + Watts, 5.0 L Windsor 620 bhp / 623 N·m.
- **Conflicts with existing audit item 10** (`docs/vehicle-audit/README.md`): `nicp`/`v8hp`/`v8su` are fictional TRACK PRO entries built from 7 distinct GLBs, including a Holden-shaped `CVY` mesh under a Ford ID; no single real identity explains the asset. Existing road-donor priors were deliberately kept. This batch therefore **did not change v8su or v8hp**. Re-open only if a per-GLB identity can be established.

## typr / typ2 — merged into vehicles.toml

- Identity: Honda Civic Type R (EP3), 2001–2005. `typ2` is a `Mod` variant with unidentified setup but shares the EP3 mechanics.
- Verified/medium: JDM mass 1190 kg (A/C 1210 kg), UK kerb 1204 kg; wheelbase 2570 mm; tracks 1470/1470 mm; K20A 215 PS / 202 N·m @ 7000 rpm; JDM 6MT ratios 3.266/2.130/1.517/1.212/0.972/0.780 × final 4.764; tyre size 205/45R17.
- Suspension: front MacPherson strut, rear double-wishbone reactive link. Front weight bias forum value 61/39 is low-medium confidence and was not forced.
- Merged: prototype/year/peak torque, mass (1190 kg), gear ratios, idle/redline, dimensions, tyre width 0.205 m, front/rear topology. Torque shape and `mu_peak` remain class/default values (not verified).

## 4wdr — merged into vehicles.toml

- Identity: Subaru Impreza 22B-STi, 1998 JDM (400 units).
- Verified/medium: mass 1270 kg, wheelbase 2520 mm, tracks 1480/1500 mm, torque 363 N·m @ 3200 rpm, EJ22 2.2 L 280 PS; front/rear strut independent (MacPherson-type) coil springs; brochure rates 3.5/3.0 kgf/mm (34/29 N/mm); tyres 235/40ZR17.
- Caution: `4wdr` packs multiple GLBs (`EV4`, `S22`); `EV4` may be shared with another Impreza/Evo model. Note this multi-model sharing in the candidate entry; dimensions are shared-family values.
- Merged: prototype/year/peak torque/mass, wheelbase/axles/tracks, suspension MacPherson front+rear with linear springs, tyre width 0.235 m.

## 60gp — merged into vehicles.toml

- Identity: Lotus 49, 1967.
- Mass: 501 kg (Wikipedia), 530 kg (UCP), ~500 kg dry — used 501 kg.
- Dimensions: wheelbase 2413 mm, tracks 1524/1549 mm. Front weight bias estimates 34–36% / 44% conflict — left unset.
- Suspension: front lower wishbone + top rocker arm with inboard coil-over; rear reversed lower wishbones + top links + twin radius arms + coil-over + ARB. Reported spring rates ~97/229 lb/in (30/70 split, low confidence) not merged.
- Merged: prototype/year/mass, dimensions, double-wishbone both axles, linear springs. Torque/engine fields remain existing defaults.

## 60gt — merged into vehicles.toml

- Identity: 1967 Chevrolet Corvette C2 L88 (Sunray DX race car); mesh length 4.422 m is closer to C2 (4.445 m) than C3. Year could be 1968 C3 — identity medium confidence.
- Mass: road curb 1431–1440 kg; race weight unknown — used 1440 kg as a road-basis mass.
- Dimensions: wheelbase 2489 mm, tracks 1443/1463 mm; front bias ~48–49% (left unset).
- Engine: L88 427 advertised 430 hp / 460 lb-ft = 623 N·m.
- Suspension: front SLA double wishbone + coil + ARB; rear independent transverse nine-leaf spring + trailing arms (not multi-link; current schema has no trailing-arm topology).
- Merged: prototype/year/peak torque/mass, dimensions, front double-wishbone + linear, rear spring kind `leaf`. Rear topology left at class prior because `trailing_arm` is not a schema option.

## 70gt — merged into vehicles.toml

- Identity: Lancia Beta Montecarlo Turbo (Group 5), 1979–1982.
- Dimensions: wheelbase 2300 mm, tracks 1440/1570 mm.
- Mass conflict: 750–780 kg (UCP) vs 890 kg (Auta5P), game 950 kg — **not overridden**.
- Suspension: front MacPherson strut, rear Chapman strut (both strut-type), coil springs.
- Engine: 1425 cc turbo, 473–480 hp; torque unspecified.
- Merged: prototype/year, dimensions, MacPherson both axles with linear springs. Mass and engine/tyre values remain existing defaults; conflict documented.

## 80gp — merged into vehicles.toml

- Identity: Williams-Honda FW11B, 1987.
- Verified: mass 540 kg, wheelbase 2845 mm, tracks 1778/1625.6 mm; front bias unknown.
- Suspension: double wishbone inboard coil springs front pushrod / rear pullrod (active late season); Honda RA167E 1.5 L V6 twin-turbo 1050 PS @ 11600 rpm.
- Merged: prototype/year/mass, dimensions, double-wishbone both axles with linear springs. Engine torque/gears and tyres left as existing defaults.

## Merge rules followed

Only high/medium traceable fields were merged. Unverified torque curves, `mu_peak`, uncertain bias, conflicting mass (70gt), and missing schema types (60gt rear trailing arm) were left out. Tests run after merge: `cargo test -p rd3-core --lib vehicle_config`, `--test suspension_toml`, `--test car_dimensions`, `--test suspension`.
