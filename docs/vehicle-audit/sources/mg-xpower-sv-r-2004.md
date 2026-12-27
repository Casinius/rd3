# MG XPower SV / SV-R (2003–2004)

## Factory launch release — entry-level MG XPower SV (2003)

URL: https://www.mg-cars.org.uk/news/news872.html
Published: 2003-10-29; retrieved 2026-12-26 (direct HTTP fetch + Exa extract).

- Engine: 4.6-litre all-aluminium quad-cam V8; 320 hp @ 6,000 rpm; 410 N·m @ 4,750 rpm.
- Kerb weight: 1540 kg (estimated).
- Wheelbase: 2670 mm; front track: 1678 mm; rear track: 1626 mm.
- Length 4480 mm, width 1900 mm, height 1320 mm.
- Suspension: independent coil springs; double wishbones and 25 mm anti-roll bar front and rear.
- Wheels: 8J x 18 front, 10J x 18 rear; tyres 225/40 ZR18 front, 265/40 ZR18 rear.
- Tremec 5-speed manual; ratios 3.38/2.00/1.32/1.00/0.73, final drive 3.46.

This release identifies the base SV. The asset's GLB is `SVR.glb`, so the SV-R specification below was used for the merged values.

## MG XPower SV-R (2004) — Carfolio

URL: https://www.carfolio.com/mg-xpower-sv-r-118778
Retrieved: 2026-12-26 via Exa search extract.

- 5,000 cc Ford Modular 90° V8, naturally aspirated; 400 bhp (406 PS / 298 kW) @ 6,000 rpm.
- Maximum torque: 510 N·m @ 4,750 rpm.
- Kerb weight: 1495 kg.
- Wheelbase 2670 mm; front track 1678 mm; rear track 1626 mm.
- Length 4480 mm; width 1900 mm; height 1320 mm; Cd 0.38; CdA 0.68 m².
- Front suspension: I.DW.CS.ARB; rear suspension: I.DW.CS.ARB (independent double wishbones, coil springs, anti-roll bar).
- Tyres: 225/40 ZR18 front, 265/40 ZR18 rear; 5-speed manual; top gear 0.73; final drive 3.46.

## MG XPower SV-R (2004) — Ultimatecarpage cross-check

URL: https://www.ultimatecarpage.com/spec/1930/MG-XPower-SV-R.html
Retrieved: 2026-12-26 via Exa search extract.

- Ford Modular 90° V8, 5,000 cc; 400 bhp / 298 kW @ 6,000 rpm; 510 N·m @ 4,750 rpm.
- Suspension (front/rear): double wishbones, coil springs, anti-roll bar.
- Dimensions: length/width/height 4,480 / 1,900 / 1,320 mm.
- Wheelbase / track (front/rear): 2,670 mm / 1,678 mm / 1,626 mm.

## Merge decision

Merged into `vehicles.toml` for `mgre`: prototype/year, 1495 kg, 510 N·m, wheelbase 2.67 m, half-tracks 0.839/0.813 m, double-wishbone topology and linear coil springs front and rear. Staggered tyre widths (225 front / 265 rear) cannot be represented by the current single `width_m` field and were not merged.
