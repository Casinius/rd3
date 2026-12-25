# V8 Supercar / VY Commodore / BA Falcon 检索与网格记录（nicp/v8hp/v8su）

检索日期：2026-12-25。corrections.json 的 rejected 条目要求逐 GLB 类别/赛季身份与 homologation 先行——nicp = Holden VY TRACK PRO SIM（GLB CVY）、v8hp = Ford Falcon BU TRACK PRO SIM（GLB CVX/CVY/FAU/FBA）、v8su = Ford Falcon BU TRACK PRO SIM（GLB CVZ/FBA）。

## 量产捐献车口径（Wikipedia 信息框抽取）

- **Holden Commodore VY**（2002–2004）：轿车轴距 **2788 mm**（旅行车/Ute 2938）、长 4891–5046、宽 1842–1847、高 1450–1545、整备 **1522–1590 kg**。VT 同平台口径前后距 1569/1587 mm（automoli VT 页）。
- **Ford Falcon BA**（2002–2005）：轴距 **2829–2921 mm**（轿车 2829，fastestlaps XT 2.83 m 佐证）、长 4916–5053、宽 1864、高 1444、整备 **1620–1740 kg**（carsales 2002 编辑稿：XR8 整备顶到约 1750 kg）。

## Project Blueprint 赛车口径

- Auto Action「Under The Skin: Holden VY Supercar PE041」（2020-06-14，Perkins Engineering PE041，按 2003 Bathurst 规格修复）全文抽取：**干重 1355 kg**（"Dry weight: 1355kgs, with LP and some BP Ultimate Petrol 1450kgs"）；Holden/Ford 两厂统一 **双叉臂 coil-over 前悬**；**底盘拾景点、轴距与轮距全部强制统一**（"The chassis pick-up points, the wheelbase and track were all mandated"）。URL: https://autoaction.com.au/2020/06/14/under-the-skin-holden-vy-supercar-pe041-first-and-last
- 后悬为**整体桥 4 连杆 + Watts**：CAR 杂志 2004-04-12「The anatomy of an Australian V8 supercar」（抽取失败，仅搜索摘要）：https://www.carmag.co.za/motorsport-news-blog/the-anatomy-of-an-australian-v8-supercar/
- Supercars Championship 维基页 Project Blueprint 节确认 2000 前后 parity 争论背景（Holden 1998/99 统治后前铲削 100 mm 等）。

## 网格测量（python GLB 解析，世界坐标）

整文件 md5（早前记录）：nicp/CVY d7f93368、v8hp CVX 3ef2bce2、CVY b514e070、FAU 33607142、FBA 2256de34、v8su CVZ c138066b、FBA 5a48832b——全不同（含材质差异）。

POSITION 几何指纹（逐图元字节 sha256 串联，前 16 位）+ 图元数 + 车身 bbox：

| 文件 | prims | geomhash | 宽 × 高 × 长 (m) |
|---|---|---|---|
| nicp/CVY | 122 | eb13893ed3959550 | 1.877 × 1.976 × 4.753 |
| v8hp/CVY | 123 | c2c56b47d2871d3e | 1.877 × 1.976 × 4.753 |
| v8hp/CVX | 116 | 300c9a2811bdb40f | 1.878 × 1.975 × 4.704 |
| v8hp/FAU | 118 | 247a8d5c9824ecee | 1.906 × 2.009 × 4.567 |
| v8hp/FBA | 129 | 20d8d091556ecff0 | 1.844 × 1.834 × 4.693 |
| v8su/CVZ | 121 | 0a82661e6b19d85d | 1.877 × 1.967 × 4.753 |
| v8su/FBA | 129 | 463672b80bbb2d5a | 1.844 × 1.834 × 4.693 |

- **7 份几何全不同**：nicp/CVY 与 v8hp/CVY 外形几乎一致（bbox 与图元中心逐一吻合）但图元数 122 vs 123、字节哈希不同——不是 jtra `NIS.glb` 那种逐点一致的同资产共享，是同型重制/改饰版本。
- **轮盘全部原点居中、运行时按物理轮位摆放**（fpau 约定）：外盘 dy 0.67–0.681 m（r≈0.335–0.34）、内盘/毂 0.478–0.486 m；轴距不能从网格量取。
- Ford 名下的 v8hp 装着 Holden 形状的 CVY 车身（且与 nicp 的 CVY 几何不同）——ID 与真实车不是一一对应。
- 车身宽度 1.844–1.906 m：CVY/CVZ 略宽于 VY 量产 1842–1847（半宽 0.938 vs 0.921）；FBA 1.844 反而窄于 BA 量产 1864。长度 4.567–4.753 全部短于量产轿车 4891–4944。

## 与模拟值的对比

| 量 | sim 生效 (ALL_VEHICLES) | prototype 声明 | VY 量产 | BA 量产 | Blueprint 赛车 |
|---|---|---|---|---|---|
| 质量 kg | nicp 1590 / v8hp·v8su 1795 | 同左 | 1522–1590 | 1620–1740 | 干重 1355 |
| 轴距 m | 3.000 / 2.900 / 3.000 | — | 2.788（轿车） | 2.829–2.921 | 强制统一（数值未到手） |
| 前后距 m | 1.783 / 1.784（全部） | — | 1.569 / 1.587（VT 口径） | — | 强制统一 |
| CSV 原始 | 三台全同：mass 1420、轴距 2300、距 1755、扭矩 1550、sin20° | nicp LS1 475 Nm；v8hp/v8su Boss290 520 Nm | — | — | — |

## 结论

模拟轴距 2.900/3.000 不等于任何到手真值；质量 1590/1795 处于或高于量产整备上限（1795 > XR8 约 1750），而真 Blueprint 赛车干重 1355 kg；拓扑 MP/ML 与 Blueprint 前双叉臂/后整体桥 4 连杆+Watts 也不符——没有任何单一身份同时解释轴距与质量。资产为虚构 TRACK PRO SIM 车，无 homologation 真值可落；prototype 公路捐献者值作为虚构车先验维持，拓扑不重标为赛车真值。
