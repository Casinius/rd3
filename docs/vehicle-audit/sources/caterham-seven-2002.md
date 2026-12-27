# Caterham Seven (CT7, 2002 UK range brochure) — 原厂目录存档

## Caterham Cars — The Caterham Seven Range (2002 UK brochure PDF)

URL: https://autocatalogarchive.com/wp-content/uploads/2018/08/Caterham-Seven-Range-2002-UK.pdf
Retrieved: 2026-12-26 via Exa fetch/extract (pages 1–4 of extracted text).

### Dimensions (brochure table)

| model | Roadsport / Classic | Superlight | SV |
|---|---:|---:|---:|
| Wheelbase | 2225 mm | 2225 mm | 2305 mm |
| Front track | 1270 mm | 1336 mm | 1446 mm |
| Rear track | 1336 mm | 1336 mm | 1446 mm |
| Overall length | 3380 mm | 3100 mm | 3530 mm |
| Overall width | 1575 mm | 1575 mm | 1685 mm |

### Model-specific specifications

- Classic (1.4 K Series, 105 bhp): 540 kg; front adjustable double wishbone with anti-roll bar; rear de Dion axle located by lower A-frame and upper radius arm; 5-speed, 1.93 turns lock-to-lock.
- Roadsport (1.6/1.8 K Series 115–165 bhp): 550 kg; same front double wishbone and de Dion rear layout; 5-speed.
- Superlight R300/R400/R500: 500/490/460 kg; front adjustable double wishbone with anti-roll bar (aerofoil wishbones on R500); rear de Dion axle located by lower A-frame and Watts linkage; close-ratio 6-speed.
- SV: longer 2305 mm wheelbase and wider 1446 mm tracks; adds 25 kg versus the standard 550 kg base.
- The brochure states the Superlight has a “wide track” option and various wheel/tyre packages; these are not a single uniform specification.

## Identity / merge decision

Assets `msv1` and `pcch` are both labeled `Caterham 7TRACK / CT7`; the dossier has 1.600 m wheelbase and 1.67/1.612 m tracks, which conflict with every period Seven variant. The common non-SV wheelbase (2.225 m) is shared by Classic, Roadsport and Superlight, so it is merged at medium confidence as a family value: axles ±1.1125 m. Tracks, mass, power, gear ratios and exact trim are left unmerged because they vary substantially by model and year.

- Front suspension: double wishbone + anti-roll bar; linear coil spring is the common production layout (the brochure describes the wishbone layout; spring type is a standard Caterham coil-over arrangement).
- Rear suspension: de Dion axle located by A-frame/radius arm or Watts linkage. The schema has no de Dion topology, so rear topology remains the class prior; `spring_kind = "linear"` reflects the coil-spring layout. This is a known approximation.
