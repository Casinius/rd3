# Nissan 350Z (Z33) 资料检索 — jtra / msv3（Nismo 350Z TRACK）

检索日期：2026-12-24。anysearch 检索，本页为摘录存档。

## 来源 1：velocityjournal 2007 Nissan 350Z NISMO 3.5l V6 M6 RWD（结构化规格表，全文抽取成功）

URL: https://www.velocityjournal.com/models/15346/configuration/29436

- Curb Weight: **3352 lb**（= 1520.9 kg）
- Wheelbase: **104.3 in**（= 2649.22 mm）
- Length 169.8 in (4313 mm) / Width 71.5 in (1816 mm) / Height 52.1 in (1323 mm)
- Front Track: **60.5 in**（= 1536.7 mm）
- Rear Track: **60.6 in**（= 1539.24 mm）⚠ 与 Edmunds 的 60.9 in 冲突，见来源 2
- Front Suspension: **Multilink**；Rear Suspension: **Multilink**
- Engine: V6 3.5 L（VQ35HR），306 bhp @ 6800 rpm，268 lb·ft @ 4800 rpm
- Transmission: 6MT，RWD，LSD 标配
- Tires: 245/40R18（前）/ 265/35R19（后）；Brembo 前后

## 来源 2：Edmunds 2007 350Z NISMO 页（页面被反爬，未能全文抽取，仅检索摘要）

URL: https://www.edmunds.com/nissan/350z/2007/nismo/features-specs/

摘要给出：Curb weight 3,352 lbs；Turning circle **35.4 ft**（curb-to-curb，= 10.79 m）；Multi-link front suspension Standard；Multi-link rear suspension Standard；Front track 60.5 in；**Rear track 60.9 in**。另一 Edmunds 检索片段（st-100890848）同列 60.5/60.9 与 35.4 ft。carspecs.us 检索片段亦给 NISMO 后距 60.90 in。

→ 后距冲突：Edmunds + carspecs（两源）60.9 in vs velocityjournal（一源）60.6 in；差 7.66 mm。落地取 60.9 in 口径，冲突记录在案。

## 来源 3：Edmunds 2003 350Z Track 页（反爬，仅检索摘要）— 跨版本稳定性

URL: https://www.edmunds.com/nissan/350z/2003/st-100074351/features-specs/

摘要：Multi-link front / multi-link rear Standard；Wheelbase 104.3 in；Front track 60.4 in；Rear track 60.8 in。

→ 轴距 104.3 in 全代际不变；前距 60.4（2003）→ 60.5（2007），差 2.5 mm；后距 60.8（2003 base/Track）vs 60.6（velocityjournal NISMO）/ 60.9（Edmunds NISMO），口径差最大 3 mm 级 + NISMO 专属差异待定。前后 Multilink 全代际不变（Motorweek、Hagerty、Nissan 2007 press kit 交叉）。

## 来源 4：Nissan 2007 350Z press kit（usa.nissannews.com，未抽取，仅摘要）

URL: https://usa.nissannews.com/en-US/releases/2007-nissan-350z-coupe-and-roadster-press-kit

摘要："independent multi-link suspension with front and rear stabilizer bars"。

## 与资产的交叉验证

- 车身半宽（mesh）0.908 m ↔ Width 71.5 in = 1816 mm ✓（半宽 0.908）
- 整备质量：prototype 1520 kg（medium，VQ35HR 公开资料）↔ 3352 lb = 1520.9 kg ✓ 确认
- 轮半径（mesh 实测）0.3339 m ↔ 后轮 265/35R19：0.2413 + 0.35×0.265 = 0.3341 m ✓（前轮 245/40R18 应为 0.3109 m；模拟两轴同用后轮规格半径）
- 轮拱中心间距（mesh 实测）2.64 m ↔ 轴距 2.649 m ✓；拱开口宽 0.62 m，包得住 ±1.325 m 轴位
- 转向直径 35.4 ft = 10.79 m → R=5.395 m：δ_avg = atan(2.649/5.395) ≈ 26.2°，δ_o ≈ atan(2.649/6.164) ≈ 23.3°，δ_i ≈ atan(2.649/4.627) ≈ 29.8°。CSV 生效值 sin(20°)=20° 偏小，属车队 sin(整数度) 缺陷模式，维持运行值、只记录条件区间。
