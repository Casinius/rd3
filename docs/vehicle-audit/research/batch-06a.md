# Batch 06a research report — gttu, haat, hira, hlaw

Research scope: only `gttu`, `haat`, `hira`, `hlaw` from `docs/vehicle-audit/research/dossier-06.md`.  
Mode: read-only local evidence; no image files were opened. GLB evidence below comes from the JSON metadata chunk only (`asset`/`extras`/node/mesh names), not from embedded images. No external URL is asserted as verified because network access failed during this run (short `curl` attempts to Wikipedia and DuckDuckGo timed out / connection reset).

Confidence labels:
- **High**: directly verifiable from local game metadata or a clear asset identity.
- **Medium**: strong label/geometry/known-model inference, but exact year/market/variant not locally confirmed.
- **Low**: general model knowledge or a conditional candidate, not verified by a local source or successful network fetch.
- **Unknown**: no verified value; do not fill with a class prior.

All current-game numbers below are from the dossier and audit baseline (`inventory.json` / `ALL_VEHICLES.md`), not evidence of the real car. Note that the dossier's `wheelbase_mm` / `front_track_width_mm` are raw CSV values; constructor effective values can differ because of geometry adoption and clamp rules (`docs/vehicle-audit/README.md:63-66`, `docs/vehicle-audit/ALL_VEHICLES.md:36-40`).

Local evidence common to all four:
- `docs/vehicle-audit/research/dossier-06.md:7-34`
- `docs/vehicle-audit/inventory.json` entries starting at lines `7451` (gttu), `7730` (haat), `8346` (hira), `8613` (hlaw)
- `docs/vehicle-audit/ALL_VEHICLES.md:36-40`
- `docs/vehicle-audit/README.md:63-66,71-90,103-119`
- `/home/cyan/rd3/baked/data/cars/{gttu,haat,hira,hlaw}.json`
- `/home/cyan/rd3/baked/manifest.json` (`cars` entries for the same IDs)

No file in `docs/vehicle-audit/sources/` covers these four cars.

---

## gttu — `Koenig 360TRACK` / code `K360` / setup `Standard`

### Real prototype / year
- **Unknown.** Asset-side cardata only names `Koenig 360TRACK` (`baked/data/cars/gttu.json:3,462-466`), with model code `K360` and model names `360`, `DIA`, `GGT` (`baked/manifest.json` gttu entry).
- The ID is **not one car**: three distinct GLBs are bundled under `gttu` (`inventory.json:7451-7470`; models list starts at `gttu.json:3507`):
  - `cars/gttu/360.glb`: baked cardata size W 2.115 × H 1.227 × L 4.474 m
  - `cars/gttu/DIA.glb`: W 2.129 × H 1.095 × L 4.530 m
  - `cars/gttu/GGT.glb`: W 2.019 × H 1.268 × L 4.590 m
- The `360` model's length/height are in the Ferrari 360-class range, and the `DIA` dimensions vaguely resemble a Diablo-class car, but neither identification is verified. `GGT` is unidentified. `Koenig` could be a tuner/brand stand-in or a game label; no local source settles it. Treat `Koenig 360` as an asset label, not a verified prototype/year.
- **Low-confidence candidate only** (general knowledge, not verified this run): a `Koenig`-badged/tuned 360 or Ferrari 360 Modena-style GT car; if stock 360, commonly cited figures are ~1,290 kg curb and ~2,600 mm wheelbase. Do not merge these values.

### Requested fields
| Field | Verified real value | Current game value (raw CSV / effective constructor) | Notes |
|---|---|---|---|
| Curb/dry mass | **Unknown** | 1090 kg / 1090 kg (`gttu.json:464`; `ALL_VEHICLES.md:36`) | No evidence for 1090 kg; it is substantially below a typical stock 360 if that candidate is relevant. |
| Wheelbase | **Unknown** | raw 2217.82 mm; **effective 2800 mm** (`inventory.json:7557` geometry raw axle z `[1.35, -1.45]`) | Raw CSV and effective constructor already contradict each other by ~582 mm. The geometry-derived 2.8 m is not a verified prototype dimension. |
| Front track | **Unknown** | raw `front_track_width_mm` 2029.61 mm; effective **1840 mm** (from `front_left_wheel_x_m = -0.92`) | Raw CSV also contradicts the half-track field. |
| Rear track | **Unknown** | effective **1814 mm** | Not an independent rear measurement; derived from front track × 0.965 plus body-width constraints (`README.md:65`). |
| Front weight bias | **Unknown** | effective **0.5179** | Geometry-derived from axle z positions (`inventory.json` constructor output), not a measured corner-weight figure. |
| Front/rear suspension topology | **Unknown** | Formula class prior: **DoubleWishbone / DoubleWishbone** | Flag `FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE` (`inventory.json:7722`); no real topology evidence. |
| Spring type | **Unknown** | Formula class: torsion-bar prior + `third_heave_spring_present = true` | `README.md:74,82-90`; spring rates are class-clamped, not verification (`README.md:71`). |

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:7-13`
- `docs/vehicle-audit/inventory.json:7451-7728` (models, raw Mech/SimMech, constructor output, flags)
- `docs/vehicle-audit/ALL_VEHICLES.md:36`
- `/home/cyan/rd3/baked/data/cars/gttu.json:3,462-470,3507+` (cardata source `cardata/gttu/gttu_00.big`, raw names/values, models)
- `/home/cyan/rd3/baked/cars/gttu/{360,DIA,GGT}.glb` JSON metadata: extras source paths `TOCARD/gamedata/cardata/gttu/{360,DIA,GGT}.p3d`, models `360`/`DIA`/`GGT`
- `/home/cyan/rd3/baked/manifest.json` gttu entry

### Confidence
- Prototype/year: **Low / Unknown** (asset label only; ID bundles three distinct models).
- Mass/wheelbase/tracks/bias/topology/spring: **Unknown**. Only game-derived values exist; not real-car verification.

### Conflicts / open questions
1. **One ID, three bodies**: `360`, `DIA`, `GGT` have materially different sizes; one mechanics table cannot represent all as one real prototype. `MULTIPLE_MODELS_SHARE_ONE_CAR_ID` flag is confirmed by local data.
2. **CSV vs geometry**: raw wheelbase 2.2178 m vs effective 2.800 m; raw front track 2.0296 m vs use of ±0.92 m half-track → 1.840 m. Which (if either) was intended is unknown.
3. **Class misclassification**: Formula priors are applied to a car whose label and mesh sizes suggest a non-Formula GT candidate; topology/spring/ARB/damper numbers are therefore priors, not data.
4. Active table is `simMech`; local `Mech` also differs (e.g. ride height 0.16 vs 0.22; springs 1460/850 vs 1128/810 in `Mech.csv`/`SimMech.csv`). These are game data conflicts, not physical evidence.

---

## haat — `Honda Arial AtomTRACK PRO SIM` / code `Atom` / setup `Standard`

### Real prototype / year
- **Likely Ariel Atom with Honda engine** (asset label misspells Ariel as `Arial`; `baked/data/cars/haat.json:462-466`, model code `Atom`, model `ATM`). The Honda association and the 2006 game date point to the **Ariel Atom 2 (Honda K20A) era**, but exact year, market, trim, and whether it is a supercharged variant are **not verified**.
- Asset `PRO SIM` / `Standard` is a game setup/model label, not a verified real trim.

### Requested fields
| Field | Verified real value | Low-confidence candidate (general knowledge, not verified) | Current game value |
|---|---|---|---|
| Curb/dry mass | **Unknown** | ~456 kg dry is a commonly cited Atom 2 figure; exact options/fluids unknown (low-medium) | 500 kg (`haat.json:464`, `ALL_VEHICLES.md:37`) |
| Wheelbase | **Unknown** | ~2348 mm (common Atom figure; not locally archived) | raw 547.75 mm; **effective 1600 mm** (clamped from CSV minimum, `README.md:64`); `inventory.json:7826` |
| Front track | **Unknown** | not verified | raw `front_track_width_mm` 466.73 mm; effective **1830 mm** (from `front_left_wheel_x_m = -0.915`) |
| Rear track | **Unknown** | not verified | effective **1780 mm** (derived via ×0.965/body clamp) |
| Front weight bias | **Unknown** | rear-mid engine/RWD implies rear-biased; exact fraction not verified | effective **0.50** (no geometry axle z; equal split) |
| Front/rear suspension topology | **Likely independent double wishbone front and rear** (low-medium; known Ariel Atom design, not locally sourced) | — | Formula prior: **DoubleWishbone / DoubleWishbone** |
| Spring type | **Coil-over spring/damper likely** (low-medium; known Ariel Atom arrangement, not locally sourced) | — | Formula prior: torsion bar + third heave spring (`README.md:74`) — likely wrong element type |

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:14-20`
- `docs/vehicle-audit/inventory.json:7730-7994`
- `docs/vehicle-audit/ALL_VEHICLES.md:37`
- `/home/cyan/rd3/baked/data/cars/haat.json:3,462-470,3400+` (source `cardata/haat/haat_00.big`, models `ATM`)
- `/home/cyan/rd3/baked/cars/haat/ATM.glb` JSON metadata: source `TOCARD/gamedata/cardata/haat/ATM.p3d`
- `/home/cyan/rd3/sim/rd3-core/src/tire_profile.rs:318-325` (`"Atom 195/50R15"` hint; not physical evidence)

### Confidence
- Identity: **Medium** (Ariel Atom + Honda label), exact year/variant **Low**.
- Mass/wheelbase: **Low confidence candidate only**; topology/spring: Low-Medium general design knowledge, not verified by local source.
- Tracks and front bias: **Unknown**.

### Conflicts / open questions
1. **Severe wheelbase clamp**: raw CSV 0.5478 m is nonsense for an Atom; constructor clamps to the 1.6 m minimum (`WHEELBASE_CLAMPED_TO_1_6_M`). A ~2.35 m candidate would be far longer, so current wheelbase is not credible.
2. **Track data conflict in CSV**: raw `front_track_width_mm` 466.7 mm vs `front_left_wheel_x_m = -0.915` (which yields 1.83 m). Neither is a verified Atom track.
3. **Formula priors on non-Formula candidate**: mass/body ratio puts it in Formula class (`README.md:90` explicitly names `haat`). DW/DW topology may be plausible, but Formula torsion bar/third heave spring and 75,000 N downforce are not verified Atom data.
4. Active table is `simMech`; `Mech` has front downforce 55,000 vs 75,000 and steering sin 0.2756 vs 0.4848; these are in-game table conflicts.

---

## hira — `Auddi QuattroRALLY` / code `AudiQt` / setup `Standard`

### Real prototype / year
- **Likely an Audi Sport Quattro rally car (short-wheelbase Group B Quattro family)**. Asset label `Auddi QuattroRALLY` (misspelling `Auddi`; `baked/data/cars/hira.json:460-464`, model `AQT`) does not establish exact variant. The geometry effective wheelbase of 2.20 m matches the 2.22 m Sport Quattro figure better than the standard long-wheelbase Ur-Quattro.
- **Exact variant/year unknown**: could be Audi Sport Quattro S1 / S1 E2 or another Group B rally build; local data cannot decide. `Standard`/`RALLY` are asset labels, not a verified homologation variant.

### Requested fields
| Field | Verified real value | Low-confidence candidate (general knowledge, not verified) | Current game value |
|---|---|---|---|
| Curb/dry mass | **Unknown** | ~1090 kg is a commonly quoted Group B Sport Quattro S1 race figure (low-medium; variant/ballast unknown) | 1165 kg (`hira.json:462`, `ALL_VEHICLES.md:39`) |
| Wheelbase | **Unknown** (candidate ~2220 mm for Sport Quattro; medium-low confidence, not locally archived) | ~2220 mm | raw 1992.63 mm; **effective 2200 mm** (geometry raw axle z `[1.05, -1.15]`; `inventory.json:8442`) |
| Front track | **Unknown** | not verified | raw `front_track_width_mm` 1812.45 mm; effective **1860 mm** (from `front_left_wheel_x_m = -0.93`) |
| Rear track | **Unknown** | not verified | effective **1811 mm** (body-width lower clamp; `inventory.json:8442`; `README.md:65`) |
| Front weight bias | **Unknown** | front engine + permanent AWD implies front-biased; exact fraction not verified | effective **0.5227** (geometry axle z-derived) |
| Front/rear suspension topology | **Unknown**; front MacPherson strut with coil spring is commonly associated with the Audi 80/Quattro family (low-medium, not locally sourced); rear and Group B rally geometry unverified | — | GT class prior: **DoubleWishbone / DoubleWishbone** (`README.md:82-90`) |
| Spring type | **Unknown**; coil spring/damper is the usual Audi Quattro family arrangement (low confidence, not locally sourced) | — | GT class prior + CSV springs (clamped); no verified spring element or rate |

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:21-27`
- `docs/vehicle-audit/inventory.json:8346-8610`
- `docs/vehicle-audit/ALL_VEHICLES.md:39`
- `/home/cyan/rd3/baked/data/cars/hira.json:3,460-468,3465+` (source `cardata/hira/hira_00.big`, model `AQT`)
- `/home/cyan/rd3/baked/cars/hira/AQT.glb` JSON metadata: source `TOCARD/gamedata/cardata/hira/AQT.p3d`
- `/home/cyan/rd3/sim/rd3-core/src/tire_profile.rs:399-407` (`"Quattro 拉力"` tire hint; not physical evidence)

### Confidence
- Prototype family: **Medium** (Audi Quattro rally); exact S1/S1 E2/A2/year: **Low**.
- Wheelbase: **Medium-low** candidate 2220 mm; effective 2.200 m agrees closely, but this is inference rather than a local source.
- Mass: **Low confidence candidate**; tracks/bias/topology/spring: **Unknown** (or Low-Medium general design knowledge only).

### Conflicts / open questions
1. **Wheelbase raw vs effective**: raw CSV 1.9926 m vs effective 2.200 m (from geometry wheel-axle z). The effective value happens to agree with a Sport Quattro candidate (~2.22 m), but raw CSV does not; neither is a locally archived spec.
2. **Track derivation and mesh fit**: raw front track 1.8124 m conflicts with `front_left_wheel_x_m = -0.93`; effective rear 1.811 m comes from the body-width clamp rather than a rear measurement. With inventory mesh half-width 0.953 m, front wheel center 0.93 m plus half tire width ~0.108 m gives an outer edge ~1.038 m, beyond the body half-width — current track is suspect.
3. **Class prior**: the asset is labelled `RALLY` but constructor uses GT class (DW/DW, motion ratio 0.85, no third heave). No real suspension topology is verified.
4. **Local Mech/SimMech conflict**: active `simMech` has springs 690/2580 N/mm, ARB 3600/3650, downforce 65500/65500; `Mech` has 650/1150 N/mm, ARB 2800/3150, downforce 45500/65500, ride height 0.25 vs 0.20. The 2580 N/mm rear spring is hugely front/rear asymmetric and is class-clamped (`README.md:71`), not evidence.

---

## hlaw — `Honda Lawnmower TRACK` / code `Lawn` / setup `Standard`

### Real prototype / year
- **No verified real prototype/year. Fictional/novelty game entry.** Asset label `Honda Lawnmower TRACK` (`baked/data/cars/hlaw.json:462-466`, model `LAW`) is not a car model or known racing variant. No local source identifies a specific Honda lawnmower model, year, or racing conversion. Treat as a game-only novelty vehicle unless a source appears.

### Requested fields
| Field | Verified real value | Current game value |
|---|---|---|
| Curb/dry mass | **Unknown** | 400 kg (`hlaw.json:464`, `ALL_VEHICLES.md:40`); unverified game value |
| Wheelbase | **Unknown** | raw 1000 mm; **effective 1600 mm** (clamped to 1.6 m minimum, `README.md:64`; `WHEELBASE_CLAMPED_TO_1_6_M`) |
| Front track | **Unknown** | raw `front_track_width_mm` 800 mm; effective **1137 mm** (body-width clamp from bogus `front_left_wheel_x_m = -0.915`) |
| Rear track | **Unknown** | effective **1098 mm** (derived ×0.965/body clamp, not measured) |
| Front weight bias | **Unknown** | effective **0.50** (no geometry axle z; equal split) |
| Front/rear suspension topology | **Unknown** | Formula class prior: **DoubleWishbone / DoubleWishbone** — clearly not verified for a mower |
| Spring type | **Unknown**; typical ride-on mowers have no suspension or simple rigid/pivoting axles, but this asset may be custom and no local evidence exists | Formula class: torsion bar + third heave spring; 99,710 N downforce; 35° equivalent steer |

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:28-34`
- `docs/vehicle-audit/inventory.json:8613-8877`
- `docs/vehicle-audit/ALL_VEHICLES.md:40`
- `/home/cyan/rd3/baked/data/cars/hlaw.json:3,462-466,3458+` (source `cardata/hlaw/hlaw_00.big`, model `LAW`)
- `/home/cyan/rd3/baked/cars/hlaw/LAW.glb` JSON metadata: source `TOCARD/gamedata/cardata/hlaw/LAW.p3d`
- `/home/cyan/rd3/sim/rd3-core/src/tire_profile.rs:500-504` (`Small` class, `"割草机"` hint; not physical evidence)

### Confidence
- Fictional/no-prototype status: **Medium-High** from the asset label and absence of any matching source; every physical field: **Unknown**.

### Conflicts / open questions
1. **All numbers are game data**: 400 kg, raw 1.0 m wheelbase, raw 0.8 m track come from `Mech.csv`/`SimMech.csv`, not a real mower; effective values are then clamped to the 1.6 m wheelbase minimum and body-width-derived track (`MULTIPLE...`/`WHEELBASE_CLAMPED_TO_1_6_M`; `FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE`).
2. **Formula priors nonsensical here**: downforce 99,710 N, Formula torsion/third-heave spring, 35° steering and DW/DW are not evidence. Do not add real-car overrides for this ID without a real prototype source.
3. No local `sources/` file covers a Honda mower model; exact asset origin/novelty build remains open.

---

## Summary table

`cand.` = low-confidence general-knowledge candidate only, not verified by local archive or successful network fetch; `unk.` = unknown. Current values show effective constructor output unless noted (raw CSV in parentheses where it conflicts).

| ID | Asset / models | Prototype / year | Real mass | Real wheelbase | Real F/R track | Front bias | Susp F/R; spring | Current game (mass / wb / track / bias) | Confidence / main conflict |
|---|---|---|---|---|---|---|---|---|---|
| `gttu` | Koenig 360 / `360`, `DIA`, `GGT` | Unk.; ID bundles 3 bodies; 360-class cand. (low) | Unk. (cand. ~1290 kg if stock 360) | Unk. (cand. ~2600 mm) | Unk. | Unk. | Unk.; Formula DW/DW + torsion prior | 1090 kg / raw 2.2178→eff 2.800 m / 1.840–1.814 m / 0.5179 | Low; multiple models share one ID; raw vs geometry conflict; Formula priors |
| `haat` | Honda Arial Atom / `ATM` | Likely Ariel Atom 2 (Honda), 2002–06 era; exact yr unk. | Unk. (cand. ~456 kg dry) | Unk. (cand. ~2348 mm) | Unk. | Unk.; likely rear-biased | Likely DW/DW; coil-over cand. (low-med.) | 500 kg / raw 0.5478→eff 1.600 m / 1.830–1.780 m / 0.50 | Medium identity; wheelbase clamped; mass/springs/downforce unverified |
| `hira` | Auddi QuattroRALLY / `AQT` | Likely Audi Sport Quattro rally (Group B); exact S1/S1 E2/yr unk. | Unk. (cand. ~1090 kg race S1) | Unk. (cand. ~2220 mm) | Unk. | Unk.; front-biased expected | Unk.; MacPherson/coil cand. (low-med.); current GT DW/DW | 1165 kg / raw 1.9926→eff 2.200 m / 1.860–1.811 m / 0.5227 | Low-Med; effective wb 2.20 m close to cand.; raw CSV conflicts; tracks derived/clamped |
| `hlaw` | Honda Lawnmower / `LAW` | None verified; fictional/novelty | Unk. | Unk. | Unk. | Unk. | Unk.; Formula DW/DW/torsion prior unsupported | 400 kg / raw 1.000→eff 1.600 m / 1.137–1.098 m / 0.50 | Medium-High fictional; all physical values unknown; clamps/priors dominate |

### Bottom line
- **No external real-car values are verified for these four in this batch**; no `vehicles.toml` overrides should be added from general-knowledge candidates without archiving a real source.
- The highest-value actionable finding is **model/geometry sanity**: `gttu` is a multi-body bucket with conflicting CSV/geometry; `haat` and `hlaw` are affected by 1.6 m wheelbase clamping; `hira`'s effective 2.20 m wheelbase is the one value consistent with a short-wheelbase Sport Quattro candidate, while its raw CSV 1.9926 m, derived tracks, and GT/DW priors remain unresolved.
- No files other than this report were modified; no image files were read.
