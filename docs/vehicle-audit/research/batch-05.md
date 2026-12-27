# Vehicle research report — batch 05

**Batch methodology / network-access note (2026-12-26)**
- Local inputs read: `docs/vehicle-audit/research/dossier-05.md`, `docs/vehicle-audit/README.md`, `docs/vehicle-audit/inventory.json`, `docs/vehicle-audit/ALL_VEHICLES.md`, `docs/vehicle-audit/sources/`, `vendor/rd3-core/data/vehicles.toml` (no entries for these IDs), and decompiled game data at `/home/cyan/rd3/decompiled/data/cars/*.json` (asset metadata only; not real-world evidence).
- Web probe: `en.wikipedia.org`, `google.com`, `duckduckgo.com`, `web.archive.org` timed out; `bing.com`/`yandex.com` returned captcha or unrelated localized results; `baidu.com` served a security-verification page. Several direct hosts answered HTTP 200/403 (`formula1.com`, `fiaformula3.com`, `williamsf1.com`, `racingsportscars.com`, `mitsubishi-motors.com`, `auto-data.net`, `dbpedia.org`, `caranddriver.com`), but no usable search/index access and no extracted official spec sheets for these specific assets. `docs/vehicle-audit/sources/` has no local archived source for any of these 8 cars.
- Therefore, identity assessments below are based on public vehicle knowledge and clearly distinguished from verified measurements; exact real-world technical figures are marked **unknown** unless explicitly qualified as unverified/commonly-published.
- Asset geometry bounds cited are from the game's decompiled asset metadata (`decompiled/data/cars/<id>.json`) and are used only for comparison/identification sanity checks, never as real-world spec evidence.

---

## ffor
- Identity: Generic **Formula Ford** single-seater class car. Formula Ford is a racing formula (many constructors: Van Diemen, Mygale, Ray, Swift, Lola, etc.), not a single make/model; the asset carries no chassis maker, model year or series variant. Asset label/code: `Formula FordTRACK PRO SIM / FFord / Standard`, GLB `FFD`. This is most likely a fictional/generic game class asset rather than a unique real vehicle.
- Year/variant: unknown; "Standard" setup.
- Mass: unknown (no verified source; not independently confirmed). Current game value 530.0 kg is not evidence. Formula Ford class minimum weights and typical dry weights vary by championship/year and could not be verified.
- Wheelbase / tracks: unknown. Game values 670.8 mm / 569.1 mm front are clearly corrupted by the 1.6 m wheelbase clamp/geometry bug (flagged `WHEELBASE_CLAMPED_TO_1_6_M`), not usable as real dimensions.
- Front weight distribution: unknown.
- Suspension topology (front / rear): Formula Ford cars are conventionally independent double wishbone front and rear with coil-over spring/damper units; exact topology for this asset's specific (unidentified) chassis is unverified (game uses Formula class prior DW/DW).
- Spring type / rates / motion ratio: unknown; no verified spring rates, damper curves or motion ratios. Game uses torsion-bar Formula-class prior with nominal rates 450/355 N/mm.
- Engine/other relevant: Formula Ford class conventionally uses Ford Kent 1.6 (crossflow, ~100–115 hp) or later Ford Duratec 1.6 (~125 hp) engines, normally aspirated, and disallows aerodynamic wings. This asset's game engine torque 170.5 Nm and "downforce" 39,000 N are not supported by any verified Formula Ford source; no real gear ratios/tire model verified.
- Comparison to current game values (brief): game mass 530 kg; wheelbase 0.671 m (broken/clamped); front track 0.569 m (broken); front/rear spring 450/355 N/mm; calculated downforce 39,000 N front/rear. Geometry bounds (asset metadata, not evidence): 3.819 m length × 1.866 m width × 1.021 m height — plausible scale for a Formula Ford car.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json` (`verified_real_data` all null, `identity_status` asset label only); `/home/cyan/rd3/decompiled/data/cars/ffor.json` (asset bounds/models); canonical reference `https://en.wikipedia.org/wiki/Formula_Ford` (not reachable from this environment — content not fetched; not used for numbers).
- Confidence: Identity: low/medium (class-level identification only; specific chassis unknown). Mass/wheelbase/tracks/front bias/suspension/spring rates: unknown.
- Open questions / conflicts: Which real Formula Ford chassis/year (if any) was the mesh copied from? Why does the game give a wingless Formula Ford a large downforce value? The wheelbase/track values are clamp-corrupted and cannot be compared to any real chassis.

---

## fjed
- Identity: Generic **Formula Jedi** single-seater racing car. Formula Jedi is a British single-seater championship using Jedi-built chassis with motorcycle-derived engines (typically 600 cc class), not a single road-car model. Asset label/code `Formula Jedi TRACK PRO SIM / FJedi / Standard`, GLB `FJD`. No specific Jedi model/year can be resolved from the asset.
- Year/variant: unknown (series era broadly 1990s–2000s; not verified); "Standard" setup.
- Mass: unknown (game 310.0 kg unverified). Formula Jedi cars are very light single-seaters but no verified source was retrieved for a specific chassis/year.
- Wheelbase / tracks: unknown. Game 416.0 mm / 360.0 mm values are obviously broken/clamped (`WHEELBASE_CLAMPED_TO_1_6_M`), not real dimensions.
- Front weight distribution: unknown.
- Suspension topology (front / rear): Typically double wishbone front and rear with coil-over springs/dampers on Jedi-style cars; exact asset chassis unverified.
- Spring type / rates / motion ratio: unknown; no verified spring rates/dampers/motion ratios. Game values front 206 / rear 251 N/mm are class-prior-derived.
- Engine/other relevant: Formula Jedi cars typically use a 600 cc four-cylinder motorcycle engine (~120–140 hp class) with a sequential motorcycle gearbox; exact engine model, power, torque and gearing unknown. Game torque 250 Nm is far above typical 600 cc naturally aspirated motorcycle-engine torque and is not verified.
- Comparison to current game values (brief): game mass 310 kg; wheelbase 0.416 m (broken); front track 0.360 m (broken); spring 206/251 N/mm; downforce 50,000 N. Asset bounds: 3.807 m × 1.595 m × 1.057 m — small single-seater scale.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json` (all verified fields null); `/home/cyan/rd3/decompiled/data/cars/fjed.json`; canonical reference `https://en.wikipedia.org/wiki/Formula_Jedi` (candidate, not reachable this run).
- Confidence: Identity: low/medium (generic Formula Jedi class only). All exact technical parameters: unknown.
- Open questions / conflicts: Exact Jedi chassis model/year and engine variant unidentified. Game wheelbase/track values are nonsensical/clamped. No source for 250 Nm torque or 50 kN downforce.

---

## for1
- Identity: Asset label `BMWWilliams FW27 Track / FW27 / Standard`, GLB `F27`, matches the **Williams FW27** Formula One car of the **BMW WilliamsF1 Team** (2005 FIA F1 season). The model name/team pairing is specific enough to propose the 2005 FW27, but this remains to be independently verified from an archived press kit/spec sheet. Textures include `for1_*`, `b27_*`.
- Year/variant: 2005 F1 season, Williams FW27 (race specification). Note `missing member num.ini` in the decompiled asset; "Track" is game setup naming.
- Mass: unknown verified. Commonly published FIA 2005 F1 minimum weight was 605 kg including driver/ballast; exact FW27 empty/race mass not retrieved. Game 900 kg is substantially above any credible 2005 F1 car mass.
- Wheelbase / tracks: unknown verified. Typical 2005 F1 wheelbase was roughly 3.1–3.2 m and track widths roughly 1.4–1.5 m; exact FW27 figures not retrieved. Game values 2,015 mm wheelbase / 975 mm front track are clearly not credible F1 dimensions (and the front track is implausibly narrow versus the 1.821 m mesh width).
- Front weight distribution: unknown (F1 cars of the period generally near 44–47% front, unverified for FW27).
- Suspension topology (front / rear): Formula One cars use independent double wishbone suspension front and rear, with inboard spring/damper actuation (pushrod/pullrod) and typically torsion-bar or coil-over spring elements; exact FW27 layout not verified. Game uses Formula-class DW/DW prior.
- Spring type / rates / motion ratio: unknown; no verified spring rates/damper curves/motion ratios. Game uses Formula-class torsion-bar prior with nominal 2,550/1,985 N/mm values, which are not real FW27 values.
- Engine/other relevant: 2005 FW27 used the BMW P84/5 3.0 L naturally aspirated V10 (approximately 900+ hp at ~19,000 rpm; exact output/torque unknown). Game torque 250 Nm is not verified. 2005 Williams ran Michelin tyres (unverified this run). Gear ratios unknown.
- Comparison to current game values (brief): mass 900 kg; wheelbase 2.015 m; front track 0.975 m; arb 3800/3800; downforce 79,000 N. Asset bounds: 4.639 m length × 1.821 m width × 1.070 m height — envelope is consistent with a 2005-style F1 car, whereas the CSV wheelbase/track are not. **Duplicate/shared asset issue:** the same `F27` GLB (identical bounds/bytes 996634) is also listed under `forw` (`cars/forw/F27.glb`) alongside F11/F18.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json`; `/home/cyan/rd3/decompiled/data/cars/for1.json` (bounds, missing num.ini); canonical references `https://en.wikipedia.org/wiki/Williams_FW27` and `https://www.formula1.com/` (candidate URLs; not extractable from this environment due to network restrictions; no numbers taken from them).
- Confidence: Identity: medium (name-specific match, not web-verified). Real mass/wheelbase/tracks/suspension/spring rates: unknown.
- Open questions / conflicts: Exact FW27 wheelbase/track/mass from a 2005 Williams or FIA technical document not retrieved. Shared F27 GLB with `forw` means one ID is a duplicate/mixed asset. Verify front track against F1 regulation max and body width.

---

## for3
- Identity: Generic **Formula 3** single-seater class car (`Formula 3TRACK PRO SIM / F3 / Standard`, GLB `F3C`). Formula 3 is a class with multiple chassis/engine combinations (e.g. Dallara, Lola, Ralt, Mygale; engines Mercedes, Mugen-Honda, Opel, Renault, etc.); no specific chassis/year/variant is identified by the asset. Likely a fictional/generic game class asset.
- Year/variant: unknown; "Standard" setup.
- Mass: unknown verified (game 630 kg unverified; Formula 3 minimum weights/rules vary by year and series).
- Wheelbase / tracks: unknown. Game values 908.1 mm / 790.3 mm are broken/clamped (`WHEELBASE_CLAMPED_TO_1_6_M`), not real dimensions. Typical F3 cars of the 2000s had wheelbases on the order of 2.4 m and tracks on the order of 1.45–1.50 m (unverified).
- Front weight distribution: unknown.
- Suspension topology (front / rear): Formula 3 cars conventionally use independent double wishbone front and rear, pushrod/coil-over or inboard spring-damper arrangements; exact asset chassis unverified. Game uses DW/DW Formula-class prior.
- Spring type / rates / motion ratio: unknown; no verified rates/motion ratios. Game values 950/875 N/mm are class-prior-derived.
- Engine/other relevant: Formula 3 class of the 2000s typically uses a 2.0 L four-cylinder naturally aspirated engine (~200 hp, torque roughly 180 Nm class at ~5,000–7,000 rpm), with 6-speed sequential gearbox; exact make/model unknown. Game torque 183.9 Nm is at least in a plausible class range but unverified. Tyres: typically F3 slick control tyre; unknown.
- Comparison to current game values (brief): mass 630 kg; wheelbase 0.908 m (broken); front track 0.790 m (broken); downforce 78,000 N. Asset bounds: 4.060 m length × 1.781 m width × 0.960 m height — consistent with a 2000s F3 car envelope. Note F3C mesh length/bounds may point to a Dallara-class chassis, but no specific model can be verified.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json` (verified fields null); `/home/cyan/rd3/decompiled/data/cars/for3.json`; candidate references `https://www.fiaformula3.com/` and `https://en.wikipedia.org/wiki/Formula_Three` (not usable for archived 2000s specs this run).
- Confidence: Identity: low/medium (class-level only). Exact real parameters: unknown.
- Open questions / conflicts: Need chassis/year (e.g. Dallara F301/F304/F305?) before any dimension can be adopted. Game wheelbase/track values are corrupt/clamped; do not use.

---

## forw
- Identity: Asset label `Formula 11BWTRACK PRO SIM / FW11B / Standard` points to the **Williams FW11B** (1987 FIA Formula One car, Honda RA167E 1.5 L V6 turbo). **However**, this single car ID also contains `F18` (Williams FW18, 1996 F1, Renault V10) and `F27` (Williams FW27, 2005 F1, BMW V10) GLBs; all three are distinct-era Williams F1 cars sharing one physics entry. F27 is the same model also used by `for1`; F18 appears under `90gp` (qualified batch 04). Asset textures `forw_02_*` for F11, `forw_05_*` for F18, `f18_*`/`f27` for others.
- Year/variant: Primary label = 1987 FW11B; bundled models span 1987 (FW11B), 1996 (FW18), 2005 (FW27). "Standard" setup.
- Mass: unknown verified. 1987 F1 turbo-car minimum weight/actual mass was in the roughly 500–600 kg band (exact rule figure not verified); game 1,162 kg is far above any credible single-seater of the period.
- Wheelbase / tracks: unknown verified. Game 1,620 mm wheelbase and 1,465 mm front track are not usable real F1 figures (though they are not marked as the 1.6 m clamp). Asset bounds for F11: 4.318 m length × 2.097 m width × 0.988 m height; F18: 4.169 × 1.890 × 0.942; F27: 4.639 × 1.821 × 1.070. Note the F11 width ~2.1 m is plausible for 1987 turbo-era F1; its wheelbase should be much longer than 1.62 m.
- Front weight distribution: unknown.
- Suspension topology (front / rear): F1 cars of the 1980s/1990s used independent double wishbone front and rear, with inboard spring/damper arrangements (torsion bar or coil-over); exact FW11B/FW18/FW27 layouts unverified. Game uses Formula-class DW/DW prior.
- Spring type / rates / motion ratio: unknown; no verified spring rates/motion ratios. Game values 2,250/1,150 N/mm are class-prior values.
- Engine/other relevant: FW11B: Honda RA167E 1.5 L V6 twin-turbo, ~1,000+ hp in qualifying trim, 6-speed gearbox, ~540–580 kg class. FW18: Renault RS8 3.0 L V10, ~700+ hp. FW27: BMW P84/5 3.0 L V10, ~900+ hp. All exact power/torque/gearing unverified. Game torque 350 Nm and downforce 90,860 N are not validated.
- Comparison to current game values (brief): mass 1,162 kg; wheelbase 1.620 m; front track 1.465 m; spring 2,250/1,150 N/mm; arb 2350/2350; downforce 90,860 N. The car also risks Formula/GT class misclassification noted in `docs/vehicle-audit/README.md` (forw/90gp/60gp). **Duplicate asset flags:** `MULTIPLE_MODELS_SHARE_ONE_CAR_ID`; F27 duplicated under `for1`, F18 under `90gp` (same file/bounds as far as metadata shows: F27 996634 bytes and identical bounds).
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json`; `/home/cyan/rd3/decompiled/data/cars/forw.json` (3 models, bounds, missing num.ini); `docs/vehicle-audit/ALL_VEHICLES.md`; canonical candidates `https://en.wikipedia.org/wiki/Williams_FW11`, `.../Williams_FW18`, `.../Williams_FW27` (not extractable this run).
- Confidence: Identity: medium for FW11B label / high that the ID bundles multiple eras (metadata); real technical parameters unknown.
- Open questions / conflicts: Which model does the physics represent? The majority of the dossier/current values (springs, mass, geometry) correspond to no single one of FW11B/FW18/FW27. Duplicate/shared GLBs with `for1`/`90gp` need manifest-level split. Exact FW11B dimensions not verified.

---

## gara
- Identity: **Mitsubishi Lancer Evolution VI** (Evo VI, CP9A, 1999–2001 model years), likely GSR or a road-derived trim; asset label `EVO VIRALLY PRO SIM / Evo6 / Standard`, GLB `EV6`; mesh/texture names `me6_n.dds`, `me6_*`, `gara_*`, `gara_00_name.dds` reinforce Evo 6. Asset is a road-car-derived game car (not a verified WRC/Group A version).
- Year/variant: 1999–2001 Evo VI; exact trim (GSR / RS / Tommi Mäkinen Edition / export FQ) unknown.
- Mass: unknown verified. Current game 1,410 kg is in the range often quoted for Evo VI GSR-class cars (~1,360–1,410 kg depending on market/equipment; unverified memory, not used as evidence). Basis (kerb vs dry) not established.
- Wheelbase / tracks: unknown verified. Commonly quoted Evo VI dimensions are wheelbase ~2,510 mm and front/rear track ~1,510/1,505 mm (unverified; no source retrieved). Game 2,238.4 mm wheelbase / 2,127.4 mm front track are clearly implausible (front track > body width, mesh width 1.867 m).
- Front weight distribution: unknown (Evo road cars are front-heavy; exact % not verified).
- Suspension topology (front / rear): Evo IV–VI road cars conventionally use front MacPherson strut and rear multi-link independent suspension with coil springs and anti-roll bars; exact spring rates/dampers unverified. Game uses Touring-class MP/ML prior (not real evidence).
- Spring type / rates / motion ratio: unknown; no verified spring rates/motion ratios. Game 750/1,450 N/mm values are class-prior derived.
- Engine/other relevant: 4G63T 2.0 L DOHC turbocharged inline-4, JDM rated 280 PS @ 6,500 rpm and 373 Nm @ 3,000 rpm; 5-speed manual; full-time AWD with active yaw/centre differential on GSR (unverified common spec). Game torque 512.3 Nm is higher than standard Evo VI figures; may reflect a modified/tuned game engine, unverified. Tyre size commonly 225/45R17 on GSR (unverified).
- Comparison to current game values (brief): mass 1,410 kg; wheelbase 2,238 mm; front track 2,127 mm; ride height 0.24 m; spring 750/1,450 N/mm; downforce 49,000 N (Evo VI road car has negligible wing downforce); geometry bounds 4.374 m length × 1.867 m width × 1.388 m height, broadly consistent with an Evo VI road car. Current game track/wheelbase are not real measurements.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json`; `/home/cyan/rd3/decompiled/data/cars/gara.json`; candidate official/spec sources `https://www.mitsubishi-motors.com/`, `http://www.auto-data.net/en/search?q=Mitsubishi+Lancer+Evolution+VI` (HTTP 200 but not extracted), `https://en.wikipedia.org/wiki/Mitsubishi_Lancer_Evolution` (not reachable this run). No verified numbers can be attributed to these due to access limits.
- Confidence: Identity: medium (label + texture/model names match Evo VI); real mass/wheelbase/track/weight split/spring rates: unknown.
- Open questions / conflicts: Exact Evo VI trim/year/market (GSR vs RS vs TME) and whether the mesh is the road GSR. Need Mitsubishi press kit / owner's manual for mass basis and dimensions. Game front track 2,127 mm conflicts with mesh width 1,867 mm and real car.

---

## gnra
- Identity: Asset label `Suburu Impreza Group N10 RALLY / SubaruN10 / Standard`, with two GLBs: `EV8` and `N10`. The label indicates **Subaru Impreza N10 Group N rally car** (Prodrive-built Group N Impreza, based on the GD-chassis Impreza WRX, ~2001–2004); however `EV8` geometry/textures (`ev8_n.dds`, `ev8_*`) are consistent with a **Mitsubishi Lancer Evolution VIII** model, while `N10` textures (`sub_n.dds`, `sub_wh01.dds`) are Subaru. This ID therefore appears to mix two different marques/models (Group N class filler) and cannot be assigned one real prototype without model selection. There is also a second game ID with the same "Suburu Impreza Group N10" name (`sech`, batch not here, models `E4T, E8T, N1T, S2T`), indicating duplicated/misnamed assets.
- Year/variant: N10 Group N Impreza broadly 2001–2004 (unverified); EV8 Evo VIII broadly 2003–2005 (unverified); exact years unknown.
- Mass: unknown verified. Game 1,360 kg; Group N rally minimum weights commonly around 1,230 kg for 2.0 L turbo class (unverified). Basis unknown.
- Wheelbase / tracks: unknown. Game 2,160 mm wheelbase / 1,780 mm front track are not credible for an Impreza GD (commonly ~2,525 mm wheelbase, ~1,485 mm track; unverified) and EV8/Evo VIII (~2,625 mm wheelbase; unverified). Mesh widths differ by model (EV8 1.775 m, N10 1.941 m), also inconsistent with a single body.
- Front weight distribution: unknown.
- Suspension topology (front / rear): Base Subaru Impreza GD has MacPherson front struts and rear multi-link independent suspension; Prodrive N10 Group N cars use rally coil-over dampers/springs with strengthened components (unverified details). EV8 (Evo VIII) uses MacPherson front / multi-link rear. Exact N10 setup unverified. Game uses Touring MP/ML prior.
- Spring type / rates / motion ratio: unknown; no verified spring rates/damper data/motion ratios. Game 1,250/1,450 N/mm are class-prior derived.
- Engine/other relevant: N10 Group N: 2.0 L EJ20 turbo, restricted by Group N 32 mm turbo restrictor, typically ~260–280 hp and ~480 Nm class (unverified); 5/6-speed manual, AWD. Game torque 1,350 Nm is an order of magnitude above any real Group N N10 and is clearly a game data error/unverified. Engine for EV8: 4G63T 2.0 turbo (~280 PS / 392 Nm class, unverified). Tyres: gravel/tarmac rally sizes; unknown.
- Comparison to current game values (brief): mass 1,360 kg; wheelbase 2.160 m; front track 1.780 mm (1.78 m); torque 1,350 Nm; downforce 36,500/56,500 N; spring 1,250/1,450 N/mm. Bounds: EV8 4.479 m × 1.775 m × 1.509 m; N10 4.426 m × 1.941 m × 1.486 m. The EV8 bounds closely resemble an Evo VIII road car (length ~4.49 m, width ~1.77 m), not a Subaru.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json`; `/home/cyan/rd3/decompiled/data/cars/gnra.json`; `docs/vehicle-audit/ALL_VEHICLES.md` (`gnra` and duplicate-name `sech`); candidate sources `https://www.subaru.com/`, `https://media.subaru.com/`, `https://www.mitsubishi-motors.com/` (reachable HTTP 200 but no spec extraction), `https://en.wikipedia.org/wiki/Subaru_Impreza` (not reachable this run).
- Confidence: Identity: low (mixed EV8/N10, duplicate name with sech, misspelled "Suburu"); all real parameters unknown.
- Open questions / conflicts: Which GLB is intended for gnra's physics? EV8 appears to be a Mitsubishi Evo VIII while N10 is a Subaru Impreza N10 — cross-marque duplicate. Also `sech` uses the same display name with four other models; need manifest/asset-level disambiguation. Wheelbase/track values conflict with either real car.

---

## gtli
- Identity: `GT LightTRACK / GTLight / Standard`, GLB `GTL`. No specific real-world prototype is identified. "GT Light" appears to be a fictional/game class designation for a lightweight GT-style car; the mesh does not map unambiguously to a known production model (dimensions 3.528 m long × 1.519 m wide × 1.122 m high are in the range of small lightweight sports cars such as a Caterham/Lotus Seven-type or compact Elises, but this is only a scale resemblance, not evidence of identity).
- Year/variant: unknown; "Standard" setup.
- Mass: unknown verified (game 490.0 kg); no source.
- Wheelbase / tracks: unknown. Game 526.5 mm wheelbase / 487.8 mm front track are clearly broken/clamped (`WHEELBASE_CLAMPED_TO_1_6_M`).
- Front weight distribution: unknown.
- Suspension topology (front / rear): unknown; no verified real counterpart. Game uses Formula-class DW/DW prior, which is not measured evidence.
- Spring type / rates / motion ratio: unknown; game 450/425 N/mm, ARB 2800/2800 are class-prior placeholders.
- Engine/other relevant: unknown. Game torque 124.1 Nm could suggest a small naturally aspirated engine, but no verified engine/gearing/tires.
- Comparison to current game values (brief): mass 490 kg; wheelbase 0.526 m (broken); front track 0.488 m (broken); downforce 35,000 N; spring 450/425 N/mm. Asset bounds 3.528 × 1.519 × 1.122 m — plausible lightweight sports car envelope; no real identity can be attached.
- Sources: `docs/vehicle-audit/research/dossier-05.md`; `vendor/rd3-core/data/vehicles.toml` (`{}`); `docs/vehicle-audit/inventory.json` (all verified fields null, label only); `/home/cyan/rd3/decompiled/data/cars/gtli.json`.
- Confidence: Identity: low (no real prototype established; likely fictional class car). All real technical parameters: unknown.
- Open questions / conflicts: Is "GT Light" a game-only fictional car or a licensed/lightly disguised model (e.g. Caterham/Lotus/Westfield)? Need in-game car list descriptions or mesh texture decals to confirm; until then no real specs should be adopted.

---

## Batch summary table

| car_id | identity | wheelbase_mm | front_track_mm | rear_track_mm | mass_kg | front_bias | susp_front | susp_rear | confidence |
|---|---|---|---|---|---|---|---|---|---|
| ffor | Generic Formula Ford class car (fictional/generic; chassis/year unknown) | unknown | unknown | unknown | unknown | unknown | double wishbone (class-typical, unverified) | double wishbone (class-typical, unverified) | low |
| fjed | Generic Formula Jedi series car (Jedi chassis, motorcycle engine; year/model unknown) | unknown | unknown | unknown | unknown | unknown | double wishbone (class-typical, unverified) | double wishbone (class-typical, unverified) | low |
| for1 | BMW Williams FW27, 2005 F1 (Williams F1) | unknown | unknown | unknown | unknown (FIA 2005 min ~605 kg incl driver, unverified) | unknown | double wishbone (F1, unverified) | double wishbone (F1, unverified) | identity medium; specs unknown |
| for3 | Generic Formula 3 class car (chassis/year unknown) | unknown | unknown | unknown | unknown | unknown | double wishbone (class-typical, unverified) | double wishbone (class-typical, unverified) | low |
| forw | Williams FW11B 1987 F1 (bundles FW18 1996 and FW27 2005 GLBs; duplicate/shared ID) | unknown | unknown | unknown | unknown | unknown | double wishbone (F1, unverified) | double wishbone (F1, unverified) | identity medium; specs unknown |
| gara | Mitsubishi Lancer Evolution VI (Evo VI, 1999–2001; trim unknown) | unknown | unknown | unknown | unknown | unknown | MacPherson (road-car convention, unverified) | multi-link (road-car convention, unverified) | identity medium; specs unknown |
| gnra | Subaru Impreza Group N10 rally / mixed EV8 (Evo VIII) + N10 (Subaru) models; duplicate name with sech | unknown | unknown | unknown | unknown | unknown | MacPherson (unverified) | multi-link (unverified) | low (mixed assets) |
| gtli | "GT Light" generic/fictional class car; no verified real prototype | unknown | unknown | unknown | unknown | unknown | unknown (game prior DW) | unknown (game prior DW) | low |

**Cross-cutting conflicts / notes**
- All eight assets have `prototype_override_layer = null` and `verified_real_data` all null in `docs/vehicle-audit/inventory.json`; `vendor/rd3-core/data/vehicles.toml` has no entries for these IDs.
- Wheelbase/wheel-track game values are unusable for real-world comparison: four IDs are explicitly flagged `WHEELBASE_CLAMPED_TO_1_6_M` (ffor, fjed, for3, gtli), and `gara`/`gnra`/`for1` have implausible CSV values relative to their mesh bounds.
- Duplicate/shared asset IDs confirmed from local metadata: `forw` contains F11, F18, F27; its F27 duplicate matches `for1`'s only model (same byte count/bounds), and F18 is also the model for `90gp` in batch 04. `gnra` contains EV8 and N10, while `sech` shares the "Suburu Impreza Group N10" display name; "Suburu" is also a typo in the asset label.
- No local archived evidence exists under `docs/vehicle-audit/sources/` for any batch-05 car. Exact verified mass, wheelbase, track, weight distribution, spring rates and motion ratios remain **unknown** pending retrieval of manufacturer press kits, period spec sheets, FIA/technical regulations or archived series pages when network access permits.