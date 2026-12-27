# Mercedes-Benz W 25 (1934) — 官方档案与交叉规格

## Mercedes-Benz Archive — “Mercedes-Benz Grand-Prix racing car W 25, 1934”

URL: https://mercedes-benz-archive.com/marsClassic/en/instance/ko/Mercedes-Benz-Grand-Prix-racing-car-W-25-1934.xhtml?oid=6820
Retrieved: 2026-12-26 (direct page text extraction via Exa).

- 1934 Grand Prix 规则：最大 750 kg（不含燃料、机油、冷却液和轮胎）；宽度至少 850 mm。
- 发动机 M 25 A：78 × 88 mm，3364 cc，314–354 hp / 231–260 kW @ 5800 rpm（取决于燃料）；M 25 B（1934 年 8 月起）：3992 cc，370–430 hp @ 5800 rpm，扭矩 500 N·m。
- 前悬：“Two T-shaped transverse control arms” + 螺旋弹簧置于前轴管中，由左右下横臂的肘节杆驱动；每轮摩擦减振器。
- 后悬：“a swing axle” + 横向四分之一椭圆板簧 + 每轮摩擦减振器。
- 1934 开发及首季共使用 7 种前后轴悬挂方案变体。
- 4 速变速箱位于后轴，传动轴以曲轴转速运转。
- 车身：轻合金流线型车身，轮罩覆盖前后外露悬挂。

## Fuji museum — Mercedes-Benz W25 (secondary cross-check)

Search result extract (requested 2026-12-26): length 4040 mm / width 1770 mm / height 1160 mm; wheelbase 2725 mm; weight 750 kg; inline-8 3362 cc 354 PS @ 5800 rpm. These page values describe a specific variant and the 750 kg figure matches the 1934 formula limit rather than a measured curb-mass.

## Ultimatecarpage / Supercars.net — W25 dimensional cross-check

Search result extracts (requested 2026-12-26): wheelbase 2725 mm; front track 1473 mm; rear track 1412 mm; front double wishbone with coil springs and friction dampers; rear swing axle with quarter-elliptic leaf spring; 4-speed manual; mass 750 kg vs 847 kg depending on source/version.

## Identity / merge decision

Asset `vigp` is labeled `W25TRACK / W25` and represents the 1934 Mercedes-Benz W25 Grand Prix car. Wheelbase and both tracks agree across the independent catalog extracts, so they are merged at medium confidence:

- wheelbase 2725 mm (axles ±1.3625 m), front track 1473 mm, rear track 1412 mm → half-tracks 0.7365 / 0.7060 m.
- Front suspension: double wishbone (T-shaped transverse arms), linear helical spring; friction dampers and toggle-lever motion are not represented in the current schema.
- Rear suspension: swing axle + quarter-elliptic leaf spring; `spring_kind = "leaf"`. The schema has no swing-axle topology, so rear topology is left at the class prior and is a known approximation.
- Mass not merged: source conflict between the 750 kg 1934 formula limit, 847 kg curb figure, and game asset 819 kg; the historical race-running weight is not established. Torque not merged: several engine variants and fuel-dependent ratings (M25A/M25B, 500 N·m only for M25B).
- No tyre dimensions or gear ratios merged from these sources.
