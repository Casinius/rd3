# Williams FW18 Renault (1996)

URL: https://www.ultimatecarpage.com/spec/1056/Williams-FW18-Renault.html
Retrieved: 2026-12-26 (Exa web extract; direct curl returned HTTP 403)
Source: Ultimatecarpage.com, author Wouter Melissen, last updated 2014-10-17.

## Specification excerpt

| Field | Value |
|---|---|
| Produced in | 1996 |
| Engine | Renault RS8 67° V10, 3,000 cc, naturally aspirated |
| Power | 750 bhp / 560 kW @ 14,500 rpm |
| Chassis | carbon-fibre monocoque |
| Front suspension | double wishbones, push-rod actuated torsion bar springs and Williams/Penske dampers |
| Rear suspension | double wishbones, push-rod actuated coil springs and Williams/Penske dampers |
| Gearbox | Williams 6-speed semi-automatic, RWD |
| Weight | 595 kg |
| Wheelbase / Track (front/rear) | 2,890 mm / 1,670 mm / 1,600 mm |

## Cross-check (not used for every field)

Wikipedia `https://en.wikipedia.org/wiki/Williams_FW18` (search extract, 2026-12-26) lists:

- Suspension (front): inboard torsion bars operated by pushrod bellcrank, unequal-length wishbones.
- Suspension (rear): inboard torsion bars operated by pushrod bellcrank, unequal-length wishbones.
- Power: 700 hp (522 kW) @ 16,000 rpm.

The rear spring type conflicts between the two sources (UCP says coil springs; Wikipedia says torsion bars), so only the front `spring_kind = "torsion_bar"` was merged; rear topology was set to `double_wishbone` and rear spring kind was left to the existing class prior. No calibrated peak torque is published in either source; the game's torque value was not replaced by a calculated guess.
