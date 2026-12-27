# 车辆规格外部核验（逐车研究批次）

本目录是对 `vendor/rd3-core/data/vehicles.toml` 中逐车配置的外部证据核验记录。研究只做核验与取证，不把未经证实的网络信息直接写入运行时配置。

## 批次与输入

每批的输入 dossier 由 `docs/vehicle-audit/build_inventory.py` 生成，包含该批车辆的游戏资产标识、CSV 原始字段、当前 TOML 覆盖和审计标记：

| 批次 | 输入 | 车辆 |
| --- | --- | --- |
| 01 | `dossier-01.md` | hs2k, hnsx, hc06, doff, jtra, msv3, fpau, msv4 |
| 02 | `dossier-02.md` | 45gt, goka, babu, bamo, nicp, rarx, rral, v8hp |
| 03 | `dossier-03.md` | v8su, typr, typ2, 4wdr, 60gp, 60gt, 70gt, 80gp |
| 04 | `dossier-04.md` | 90gp, bgtx, ctru, dist, dodg, dtmx, ecir, fbmw |
| 05 | `dossier-05.md` | ffor, fjed, for1, for3, forw, gara, gnra, gtli |
| 06 | `dossier-06.md` | gttu, haat, hira, hlaw, hral, htrx, irlx, mgra |
| 07 | `dossier-07.md` | mgre, msv0, msv1, msv2, mtru, musc, pada, pcch |
| 08 | `dossier-08.md` | pjp1, ralx, rccu, sech, spri, srai, stru, test |
| 09 | `dossier-09.md` | ulti, vigp |

## 证据标准

- 优先厂商新闻稿、官方规格表、车主手册、同期目录/杂志；记录来源标题、URL 或本地存档路径、访问日期与原文数值。
- 区分整备质量、干重、赛道最低重量和燃油/车手口径；不混用口径。
- 对重复资产（如 `fpau`/`msv4`、`jtra`/`msv3`）分别记录，注明是否同一实车。
- 每个字段标注高/中/低置信度；来源冲突、年款/市场不同、找不到证据时必须明确写“unknown”或冲突，禁止编造数值或链接。
- 现有游戏值、类别先验和旧 `prototypes.json` 声明不能当作独立证据。

## 落地规则

1. 只有高/中置信度且有可追溯来源的字段才合并进 `vendor/rd3-core/data/vehicles.toml`。
2. 低置信度/冲突/未知字段留在研究报告中，不写成 TOML 覆盖。
3. 合并后必须通过 `vehicle_config::parse` 校验（字段名、区间、轴位三件套）并跑 `cargo test -p rd3-core --lib --test suspension --test suspension_toml --test tuning --test car_dimensions --test roll_center`。
4. 每个批次报告合并时同步更新相关存档来源和 `docs/vehicle-audit/README.md` 的记录。
