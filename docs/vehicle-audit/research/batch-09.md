# Vehicle research batch 09 — partial verification report

Batch input: `dossier-09.md` (ulti, vigp). Research date: 2026-12-26.

## ulti — Ultima Can-Am (merged)

- Identity: asset `ulti` labeled `Ultima Can Am TRACK PRO SIM / CAN` matches the road-legal Ultima Can-Am (2001–2006). Sources archived in `../../sources/ultima-can-am-2001.md`: encyCARpedia 2001 Can-Am page and Supercars.net 2001 Can-Am page.
- Medium-confidence values: kerb mass **920 kg**, wheelbase **2560 mm**, double-wishbone suspension front and rear, mid-engine RWD. Overall width 1850 mm is a body width, not a track; no track conversion was made.
- Not merged: engine output/torque (standard 300 bhp vs optional 600+ bhp tune; encyCARpedia lists 350 bhp / 495 N·m LS1), transmission (5-speed vs 6-speed conflict), and spring kind (not stated).
- Merged: prototype “Ultima Can-Am”, year 2001, confidence medium, mass 920 kg, wheelbase 2.56 m (axles ±1.28 m), front/rear topology `double_wishbone`. Half-tracks remain from the game asset/CSV because no verified track width was available.

## vigp — Mercedes-Benz W25 (merged dimensions + partial suspension)

- Identity: asset `vigp` labeled `W25TRACK / W25` matches the 1934 Mercedes-Benz W25 Grand Prix car. Sources archived in `../../sources/mercedes-w25-1934.md`: Mercedes-Benz Archive official W25 page (primary), with Fuji museum / Ultimatecarpage / Supercars.net dimensional cross-checks.
- Medium-confidence values: wheelbase **2725 mm**, front track **1473 mm**, rear track **1412 mm** (half-tracks 0.7365 / 0.706 m). Front suspension: two T-shaped transverse control arms (double wishbone), helical spring in front axle tube with toggle lever and friction dampers. Rear: swing axle with transverse quarter-elliptic leaf spring and friction dampers.
- Not merged: mass (750 kg 1934 formula limit vs 847 kg catalog curb figure; game asset 819 kg), torque/engine (M25A 3364 cc 314–354 hp; M25B 3992 cc up to 430 hp and 500 N·m), tyres, gear ratios. Seven suspension variants existed during 1934 development/first season.
- Merged: prototype/year 1934, confidence medium, wheelbase 2.725 m (axles ±1.3625 m), half-tracks 0.7365/0.706 m, front topology `double_wishbone` + `spring_kind = "linear"`, rear `spring_kind = "leaf"`. Rear swing-axle topology is not representable in the current schema; rear topology remains the Formula-class prior (`double_wishbone`) and must not be read as verified. Friction dampers and toggle-lever motion ratio are not modelled by the current schema.
