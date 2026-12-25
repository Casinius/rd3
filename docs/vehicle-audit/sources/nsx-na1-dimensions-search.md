# NSX 第一代量产尺寸检索证据（2026-12-24，主代理补充）

问题：hnsx 资产具体年份未定，需确认轴距/轮距对候选版本族是否通用。

## 结论

- 轴距 99.6 in (2530 mm)：1991/1997/2005 三个 OEM 规格页一致 → 通用。
- 前轮距 59.4/59.5 in (1510 mm)：1991/1997/2005 三个 OEM 规格页一致 → 通用。
- 后轮距：1991 页 60.2 in (1530 mm)、1997 页 60.2 in (1530 mm)、2005 页 60.7 in (1540 mm)。
  前两代 OEM 页与日本 J's Garage NA1 数据一致为 1530；2005 页单独给 1540。
  资产年份未定 → 取族内多年度值 1530 mm（半距 0.765 m），10 mm 差异记录在案。

## 引文

### 1991 Acura NSX Specifications（官方，acuranews.com，发布于 1990-06-03）
> Wheelbase, 99.6 in. (2530 mm). Track, Front, 59.4 in. (1510 mm). Track, Rear, 60.2 in (1530 mm).
https://acuranews.com/en-US/releases/release-ff6633ebcc698302413a3d004c34ca74-1991-acura-nsx-specifications

### 1997 Acura NSX/NSX-T Specifications（官方，hondanews.com，发布于 1996-06-30）
> Wheelbase, 99.6 in (2530 mm) ; Track, front, 59.4 in (1510 mm) ; Track, rear, 60.2 in (1530 mm) ; Length, 174.2 in (4425 mm).
https://hondanews.com/en-US/releases/release-35a58bd18ac0c41ab19e98004c34c9c2-1997-acura-nsx-nsx-t-specifications

### 2005 Acura NSX specifications（官方，hondanews.com，先前已存档于 acura-nsx-2005-specs.md）
> Wheelbase 99.6 in (2530 mm) ; Track, front 59.5 in (1510 mm) ; Track, rear 60.7 in (1540 mm).

### J's Garage Export（日本 NA1/NA2 贸易商规格汇总，第三方）
> Length / Width / Height (mm), 4430/1810/1170. Wheelbase (mm), 2530. Tread Front/Rear (mm), 1510/1530.
https://www.j-garage.com/honda/nsxspec3.html

### Wikipedia Honda NSX (first generation)（第三方，交叉印证）
> Wheelbase 2,530 mm (99.6 in); Width 1,810 mm.
https://en.wikipedia.org/wiki/Honda_NSX_(first_generation)

## 检索方式

anysearch batch_search（mcp__magpie__anysearch__batch_search），查询词
"1991 Acura NSX specifications wheelbase track front rear dimensions" /
"1997 Honda NSX NA1 specifications wheelbase tread mm dimensions"。
OEM 页（acuranews/hondanews）为摘要引文，未做全文抽取（先前抽取额度已耗尽）。
