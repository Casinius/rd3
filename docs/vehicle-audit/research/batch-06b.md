# 批次 06b 外部/本地证据核验：hral、htrx、irlx、mgra

范围：仅本批次 `hral`、`htrx`、`irlx`、`mgra` 四车（`dossier-06.md` 中的其余四车不在本报告范围）。
方法：全程只读文本/JSON/GLB 的 JSON chunk（未读取任何 png/jpg/glb 内图像）；网络做过 3 次短 curl（en.wikipedia、DuckDuckGo、r.jina.ai），均超时/连接重置，未取得外部网页正文。下文中“真车参考”若未注明本地存档，均为公开资料的常识性记忆，**未在本次重新在线核验**，按低/中置信标注；无法核实的字段直接写 unknown，不伪造 URL/数值。

本地共同来源：
- 当前 dossier 与 CSV 值：`docs/vehicle-audit/research/dossier-06.md:35-69`
- 清单/构造器输出：`docs/vehicle-audit/inventory.json`（`hral`、`htrx`、`irlx`、`mgra` 条目）、`docs/vehicle-audit/ALL_VEHICLES.md:42-47`
- 资产侧 cardata/GLB 元数据：`assets/rd3/baked/data/cars/{hral,htrx,irlx,mgra}.json`（即 `/home/cyan/rd3/baked/data/cars/*.json`），以及 `assets/rd3/baked/cars/<id>/<model>.glb` 的 JSON chunk `extras`（`source` 指向 `TOCARD/gamedata/cardata/...`）
- 当前运行配置：`vendor/rd3-core/data/vehicles.toml` 中**没有** `hral`/`htrx`/`irlx`/`mgra` 的 `[cars."<id>"]` 条目（grep 无匹配），即无 prototype/尺寸/悬挂覆盖层；当前结构/弹簧类型来自类别先验 `vendor/rd3-core/src/tuning.rs:113-171, 235-252`
- 其他本地交叉记录：`/home/cyan/rd3/docs/PARTS_AND_MATERIALS.md:942`（htrx wheelbase/length 比 0.11 被记为坏值）、`/home/cyan/rd3/docs/PLAN.md:263`（irlx JSON 裸 Infinity 问题）、`/home/cyan/rd3/docs/PARTS_AND_MATERIALS.md:568`（irlx `type.ini` 值为 `inf`）

---

## hral — Lancia StratosRALLY / STR / Stratos

### 身份/真实原型与年份
- 资产名 `Lancia StratosRALLY`、model_code `Stratos`、GLB 模型 `STR`、`type.ini` = `STR`、`int.ini` ModelName = `int_sts`；GLB `extras.source` = `TOCARD/gamedata/cardata/hral/STR.p3d`，`paint_pack` = `hral_00.big`（本地路径见上）。
- 推断原型：**Lancia Stratos HF（Group 4 拉力赛车）**，1970 年代中期；资产只标 “Lancia StratosRALLY / Standard”，**具体年款、市场规格与 Group 4 改装级别无法从资产/本地文件确定**。
- 置信度：车型族中（资产名+code+mesh 一致）；具体年份/赛车规格低/unknown。

### 真车参考参数（逐项）
| 字段 | 真车参考 | 置信度 | 说明 |
|---|---|---|---|
| 整备/干重 | 约 **980 kg**（公路 HF 常见公开整备质量）；拉力赛车准备质量未知 | 中低 | 非本地存档核验；当前游戏 895 kg，不能当认证值 |
| 轴距 | 约 **2,180 mm**（85.8 in，Stratos HF 常见公开尺寸） | 中 | 非本地/在线复核 |
| 前轮距 | **unknown**（公开资料常给约 1.4 m 量级，但版本/轮毂轮胎不同，未核实，不写成精确值） | 低/unknown | 当前 CSV 1,163 mm 明显不可信；geometry 派生 1.841 m 也不是实测 |
| 后轮距 | **unknown**（同上；不是当前游戏用 0.965 前轮距系数得到的 1.841 m） | 低/unknown | — |
| 前轴静态载荷占比 | **unknown**（中置后驱，理论上前轴低于 50%，但无该车实测配重；当前构造器 0.4583 是几何/先验派生） | unknown | — |
| 前/后悬挂拓扑 | **unknown/低置信**：公开资料描述为四轮独立悬挂，但具体连杆形式（麦弗逊/双叉臂等）与拉力改装规格未能在本地核实 | 低 | 当前 `DoubleWishbone/DoubleWishbone` 只是 Formula 类别先验 |
| 前/后弹簧类型 | **unknown/低置信**；不能确认是螺旋弹簧还是其他形式（常见独立悬挂用螺旋弹簧，但未核验） | 低 | 当前 `TorsionBar + 第三减振弹簧` 是 Formula 类别先验，非真车证据 |

### 当前游戏值与对比
- 当前无 `vehicles.toml` 覆盖；active table = `simMech`（`dossier-06.md`）。
- 当前 CSV/mech：质量 **895 kg**；`wheelbase_mm` **1,309.22 mm**；`front_track_width_mm` **1,163.02 mm**；`front_left_wheel_x_m` = −0.88；simMech 弹簧 650/845 N/mm（raw Mech 前 896/后 845，存在表间冲突）；ARB 2200/2200；camber −0.14 rad；ride_height 0.20 m；downforce 54,060 N 前后；扭矩 278.44 N·m；驱动 Rear/Inline；`steering_angle_sin` 0.422618 → 等效 25.0°（真实轮角限位未核实）。
- 构造器当前生效/派生（`ALL_VEHICLES.md`、inventory）：质量 **895 kg**；轴距 **2.400 m**（来自 `geometry_raw_axle_z_m` = [1.3, −1.1]，而不是 CSV 1.309 m）；前/后轮距 **1.841/1.841 m**；前轴占比 **0.4583**；Class = `Formula`、`DoubleWishbone/DoubleWishbone`、运动比 0.75、`TorsionBar`、第三减振弹簧存在；前/后主弹簧静态切线轮率约 79,257 / 111,439 N/m；轴位 ±?（tuning `axle_front_z_m` 1.3, `axle_rear_z_m` −1.1）；车轮半径 0.3066 m 两轴，胎宽 0.2878 m 两轴。
- 对比结论：真实 Stratos 轴距约 2.18 m，当前构造器 2.40 m 偏长约 10%，而 CSV 1.309 m 更是硬错误/钳制来源；当前质量 895 kg 与公路整备约 980 kg 同量级但口径/版本不明；当前轮距/前配重/悬挂拓扑/弹簧类型均无真车依据。审计标记含 `FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE`、`CLASS_PRIORS_NOT_MEASURED_SUSPENSION`、`NO_VERIFIED_REAL_ROAD_WHEEL_LOCK`。

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:35-40`
- `assets/rd3/baked/data/cars/hral.json`（含 `mech.raw/values/named`、`simMech`、`int.General.ModelName=int_sts`、`type.info.type=STR`、`models[0].size` = 1.938 × 1.167 × 3.934 m）
- `assets/rd3/baked/cars/hral/STR.glb` 的 JSON `extras`（source/paint_pack/model=STR）
- `docs/vehicle-audit/inventory.json` `hral` 条目；`docs/vehicle-audit/ALL_VEHICLES.md:42`；`vendor/rd3-core/src/tuning.rs:113-171`

### Conflicts / open questions
1. 车型身份只到 “Lancia Stratos”，无法判定具体年份/Group 4 规格；980 kg 与 2,180 mm 属外部常识参考，需以后在线/厂家资料核验。
2. CSV 轴距 1.309 m 与 geometry 轴位推导 2.40 m 均与真实约 2.18 m 不符；轮距 1.163 m（CSV）与 1.841 m（geometry）相差巨大，真实前/后轮距 unknown。
3. `Mech` 前弹簧 896 N/mm 与 active `simMech` 650 N/mm 冲突；且弹簧单位/轮率标定均未核实。
4. 当前 Formula 类双叉臂/扭杆+第三弹簧是错误类别先验强加给非方程式候选，真实拓扑/弹簧类型待证。
5. 转向等效 25° 只是 CSV `sin(25°)`，真实机械轮角、方向盘圈数、转向比均 unknown。

---

## htrx — Honda QuadDIRT PRO SIM / QAD / Quad

### 身份/真实原型与年份
- 资产名 `Honda Quad DIRT` / simMech `Honda QuadDIRT PRO SIM`；model_code `Quad`；GLB 模型 `QAD`；`type.ini` = `QAD`；`int.ini` ModelName = `int_none`；GLB `extras.source` = `TOCARD/gamedata/cardata/htrx/QAD.p3d`，`paint_pack` = `htrx_09.big`。
- 推断原型：**Honda 四轮全地形车/Quad（ATV）**，但资产没有 TRX/车型代号，**无法确认具体 Honda 车型、排量或年份**；“DIRT / PRO SIM”带游戏化命名。置信度：类型中（Honda Quad 标签+4 轮 QAD mesh+小轮/越野胎），具体型号/年份 unknown。
- 备选车型（仅作待查方向，不当作结论）：Honda TRX 系列运动 Quad（如 TRX 250R / 400EX / 450R 等）均无法由本地资产区分；不应凭常识选定。

### 真车参考参数（逐项）
| 字段 | 真车参考 | 置信度 | 说明 |
|---|---|---|---|
| 整备/干重 | **unknown**（无具体车型；常见 Honda 运动 Quad 约 150–200 kg 量级仅作量级提示，不能写为认证值） | unknown | 当前游戏 250 kg 未核实 |
| 轴距 | **unknown**（具体车型未知；典型运动 Quad 约 1.25–1.30 m 量级仅作方向提示，未核验） | unknown | 当前 CSV 0.2 m 是坏值/异常字段，geometry 无轴位、被钳到 1.6 m |
| 前轮距 | **unknown**（mesh 总宽 1.07 m 只说明外形，不等于轮距） | unknown | 当前 CSV 0.15 m 明显不可信，geometry 派生 1.062 m 也非实测 |
| 后轮距 | **unknown**（同上） | unknown | 当前 geometry 派生 1.025 m（前轮距×0.965 的推导，不是独立后轮测量） |
| 前轴静态载荷占比 | **unknown** | unknown | 当前构造器 0.50 是默认/先验 |
| 前/后悬挂拓扑 | **unknown**：典型 ATV 为前双叉臂/双 A 臂、后整体摇臂/刚性轴，但该车具体结构未核实；不能把当前前后双叉臂当真实 | 低（仅通用架构） | 当前 `DoubleWishbone/DoubleWishbone` 是 Formula 类别先验 |
| 前/后弹簧类型 | **unknown**（典型 ATV 多为螺旋弹簧/绞牙减振，但未核实；当前游戏的扭杆+第三弹簧显然不是 ATV 真值） | 低 | — |

### 当前游戏值与对比
- 无 `vehicles.toml` 覆盖；active = `simMech`。
- 当前 CSV/mech：质量 **250 kg**；`wheelbase_mm` **200 mm**；`front_track_width_mm` **150 mm**；`front_left_wheel_x_m` = −0.531；simMech 弹簧 164.34/134.46 N/mm；ARB 290/290（raw Mech 为 600/600，冲突）；camber −0.15 rad；ride_height 0.10 m（raw Mech 0.06 m，冲突）；downforce 8,200 N 前后（raw Mech 20,200）；扭矩 40 N·m；驱动 Rear/Inline；转向 sin：simMech 0.573576 → 35°（raw Mech 0.342020 → 20°，冲突）；真实限位 unknown。
- 构造器当前生效/派生：质量 250 kg；轴距 **1.600 m**（CSV 0.2 m 无法用，geometry 无轴位而钳到 1.6 m）；前/后轮距 **1.062/1.025 m**；前轴占比 0.50；Class = `Formula`、`DoubleWishbone/DoubleWishbone`、运动比 0.75、`TorsionBar`+第三弹簧；前/后主弹簧静态切线约 24,151 / 28,734 N/m；车轮半径 0.2638 m、胎宽 0.1979 m（两轴相同）。
- 资产几何：P3D `QAD` 尺寸 **宽 1.07 × 高 1.769 × 长 1.763 m**；构造器 `geometry_body_halfwidth_length_height_m` = [0.4394, 1.7017, 1.4197]（与 P3D 高/长不同，报告待查）。本地 `/home/cyan/rd3/docs/PARTS_AND_MATERIALS.md:942` 已指出 htrx 的 `wheelbase / model.length = 0.11` 为明显坏值，支持 CSV 轴距不可用。
- 对比结论：当前质量 250 kg、轴距 1.6 m、轮距 1.06/1.02 m 全是资产/几何/钳制派生值，没有真车认证；当前 Formula 类拓扑和弹簧类型对 ATV 明显不适用；真实车型和几乎全部真车数值 unknown。审计标记含 `WHEELBASE_CLAMPED_TO_1_6_M`、`FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE`、`CLASS_PRIORS_NOT_MEASURED_SUSPENSION`、`NO_VERIFIED_REAL_ROAD_WHEEL_LOCK`。

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:42-47`
- `assets/rd3/baked/data/cars/htrx.json`（`mech`/`simMech`、`int.General.ModelName=int_none`、`type.info.type=QAD`、`models[0].size` = 1.07 × 1.769 × 1.763 m）
- `assets/rd3/baked/cars/htrx/QAD.glb` JSON `extras`（source `.../htrx/QAD.p3d`, paint_pack `htrx_09.big`）
- `docs/vehicle-audit/inventory.json` `htrx` 条目；`docs/vehicle-audit/ALL_VEHICLES.md:44`；`/home/cyan/rd3/docs/PARTS_AND_MATERIALS.md:942`；`vendor/rd3-core/src/tuning.rs:113-171`

### Conflicts / open questions
1. 无具体 Honda Quad 型号/年份证据；资产名可能为游戏通用化命名（“PRO SIM”），不能据此认作某款 TRX。
2. CSV 轴距 200 mm、前轮距 150 mm 与 mesh 尺寸 1.763 m/1.07 m 严重矛盾；geometry 无前/后轴定位，1.6 m 轴距是钳制结果。
3. raw `Mech` 与 active `simMech` 在转向（20° vs 35°）、ARB（600 vs 290）、ride height（0.06 vs 0.10）、downforce（20,200 vs 8,200）均不一致。
4. Formula 类双叉臂/扭杆+第三弹簧是类别先验误用；ATV 的独立前悬+整体后桥/摇臂与真实弹簧形式未核实。
5. 质量 250 kg、真实配重、真实轮距/轴距、真实轮角限位均 unknown。

---

## irlx — Dallara IRLOVAL PRO SIM / GEF, INF / Dallara

### 身份/真实原型与年份
- 资产名 `Dallara IRLOVAL`（simMech `Dallara IRLOVAL PRO SIM`）；model_code `Dallara`；两个 GLB：`GEF`、`INF`；`type.ini` 内容为 `inf`；`int.ini` ModelName 为空字符串；GLB `extras.source` 分别为 `TOCARD/gamedata/cardata/irlx/GEF.p3d` 与 `.../INF.p3d`，paint_pack `irlx_19.big` / `irlx_08.big`。
- 推断原型：**Dallara IRL（Indy Racing League / IndyCar）椭圆赛道赛车**，约 2003–2006 年 IRL 时代；资产只写 “IRLOVAL”，**无法确定是 Dallara IR-03 还是 IR-05、具体年份/空气动力学套件/发动机版本**。GEF 与 INF 两个 mesh 同属一个 car ID，可能代表两套模型/配置，但关系未证实。车型族置信度中高，具体底盘年款低/unknown。
- 本地旁证：`/home/cyan/rd3/docs/PLAN.md:392` 将资产名写作 `Dallara IRL OVAL`；`PLAN.md:263` 记录 `data/cars/irlx.json` 有裸 `Infinity` 数据坑；`PARTS_AND_MATERIALS.md:568` 记录 `type.ini` 值 `inf` 为数据坑。

### 真车参考参数（逐项）
| 字段 | 真车参考 | 置信度 | 说明 |
|---|---|---|---|
| 整备/干重 | IRL 时代 Dallara 椭圆车常见最低质量约 **680 kg（1,500 lb）**量级；**口径（是否含车手/燃油）未核实**，干重/整备精确值 unknown | 中低 | 不是本地存档证据；当前游戏 695 kg 与量级接近但不足以认证 |
| 轴距 | IRL Dallara 椭圆车常见 **约 3,048 mm（120 in）** | 中 | 公开常识参考，未在线复核 |
| 前轮距 | 约 **1.9–2.0 m** 量级（公开系列规格常见值），精确值/左右 stagger 设置未核实，记 **low confidence / 不能当精确真值** | 低 | 当前构造器 1.880 m |
| 后轮距 | 同上，约 1.9–2.0 m 量级；具体窄于/等于前轮距未核实 | 低 | 当前构造器 1.814 m |
| 前轴静态载荷占比 | **unknown**（椭圆车设置偏置/左右不对称，无可靠单值；当前 0.50 是默认） | unknown | — |
| 前/后悬挂拓扑 | 公开常识为前后双叉臂、推杆/内藏式减振的赛车布局，但本地无法核实具体连杆/推杆布置 | 低中 | 当前 `DoubleWishbone/DoubleWishbone` 与该方向相符但不构成证据 |
| 前/后弹簧类型 | **unknown/低置信**：常见为绞牙/推杆驱动螺旋弹簧减振（或扭转元件，需按底盘年款核实）；当前游戏 `TorsionBar + 第三减振弹簧` 属 Formula 类别先验，不是该车实测 | unknown | — |

### 当前游戏值与对比
- 无 `vehicles.toml` 覆盖；active = `simMech`。
- 当前 CSV/mech：质量 **695 kg**；`wheelbase_mm` **1,265.81 mm**；`front_track_width_mm` **1,111.95 mm**；`front_left_wheel_x_m` = −0.94；simMech 弹簧 1,560/1,850 N/mm；ARB 1,893.45/1,893.45（raw Mech 为 2,650/2,650，冲突）；camber −0.04 rad（raw Mech −0.09，冲突）；ride_height 0.06 m；downforce 78,595.8 N 前后（raw Mech 45,500/45,500，冲突）；扭矩 223.45 N·m；驱动 Rear/Inline；转向 sin 0.309017 → 18.0°（真实轮角限位 unknown）。
- 构造器当前生效/派生：质量 695 kg；轴距 **1.600 m**（CSV 1.2658 m 被几何/回退钳到 1.6 m；`geometry_raw_axle_z_m` = null）；前/后轮距 **1.880/1.814 m**；前轴占比 0.50；Class `Formula`、DW/DW、运动比 0.75、`TorsionBar`+第三弹簧；主弹簧静态切线约 105,132 / 124,288 N/m；车轮半径前 **0.3554 m**、后 **0.3329 m**（前大于后）；胎宽前 0.3529 m、后 0.2512 m（与椭圆形赛车常见前后胎配置需进一步核对）。
- 模型尺寸：`GEF` 宽 2.035 × 高 1.117 × 长 4.874 m；`INF` 宽 2.035 × 高 1.162 × 长 4.946 m（P3D bounds）；构造器按首个 GLB `GEF` 取 body 几何 [半宽 0.7927, 长 4.6766, 高 1.3299]。资产只有一套物理参数服务两个 GLB（审计标记 `MULTIPLE_MODELS_SHARE_ONE_CAR_ID`）。
- 对比结论：当前质量 695 kg 与常引用的 ~680 kg 最低质量同一量级，但口径未知；轴距 1.6 m 比 IRL 常见约 3.05 m 短约 48%，明显失真；轮距 1.88/1.814 m 与 IRL 常见约 1.9–2.0 m 量级尚接近但无认证；两个 GLB 共享一套参数、GEF/INF 具体版本关系开放；Formula 类弹簧/第三弹簧为类别先验。审计标记含 `MULTIPLE_MODELS_SHARE_ONE_CAR_ID`、`WHEELBASE_CLAMPED_TO_1_6_M`、`CLASS_PRIORS_NOT_MEASURED_SUSPENSION`、`NO_VERIFIED_REAL_ROAD_WHEEL_LOCK`。

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:49-54`
- `assets/rd3/baked/data/cars/irlx.json`（`mech`/`simMech`、`int.General.ModelName=""`、`type.info.type=inf`、`models` GEF/INF 尺寸、warnings `missing member num.ini`）
- `assets/rd3/baked/cars/irlx/GEF.glb`、`assets/rd3/baked/cars/irlx/INF.glb` JSON `extras`
- `docs/vehicle-audit/inventory.json` `irlx` 条目；`docs/vehicle-audit/ALL_VEHICLES.md:45`；`/home/cyan/rd3/docs/PLAN.md:263,392`；`/home/cyan/rd3/docs/PARTS_AND_MATERIALS.md:568`；`vendor/rd3-core/src/tuning.rs:113-171`

### Conflicts / open questions
1. 具体 Dallara IRL 底盘年款（IR-03/IR-05 等）与发动机/空气动力套件无法由资产名 “IRLOVAL” 判定；2003–2006 只是 ToCA RD3 年代范围推断。
2. GEF/INF 两个 GLB 尺寸不同且共享同一物理表/ID，哪个是主版本、是否对应不同年份/赛道套件 unknown。
3. CSV 轴距 1.2658 m 与真实 ~3.048 m 数量级不符，被钳到 1.6 m；轮距/前配重/悬挂弹簧均无认证。
4. raw `Mech` 与 active `simMech` 在 camber（−0.09 vs −0.04）、ARB（2650 vs 1893.45）、downforce（45,500 vs 78,596）冲突。
5. 当前车轮半径前>后（0.355/0.333 m）且前后胎宽差异大，需结合真实 IRL 椭圆轮胎配置核对；真实轮角限位/转向比 unknown。
6. `type.ini = inf`、`int ModelName` 空值、`num.ini` 缺失等数据异常记录在案。

---

## mgra — MG Rally Car RALLY / MGZ / MgRally

### 身份/真实原型与年份
- 资产名 `MG Rally Car RALLY`；model_code `MgRally`；GLB/type.ini = `MGZ`；`int.ini` ModelName = `int_ml`；GLB `extras.source` = `TOCARD/gamedata/cardata/mgra/MGZ.p3d`，`paint_pack` = `mgra_00.big`；mesh 纹理名 `mgr_n.dds`, `mgr_wh01.dds` 等。
- 本地尺寸强匹配 **MG ZR（Rover 25 平台，2001–2005）**：P3D `MGZ` 尺寸 宽 **1.719 m** × 高 **1.431 m** × 长 **4.012 m**，与 MG ZR 公路车常见尺寸（约 1.69 × 1.40 × 3.99–4.00 m）非常接近；model_code/type 也直接为 `MGZ`。因此推断其为 **MG ZR 基础拉力赛车**（可能是 Super 1600 或 1.8 拉力改装，具体版本/年份 unknown）；这不是 MG Metro 6R4 的证据（6R4 车长显著短于 4 m 且资产 code 不符）。
- 置信度：车型族 MG ZR 中高（code+type+本地 mesh 尺寸一致）；具体拉力规格/年份低/unknown。

### 真车参考参数（逐项）
| 字段 | 真车参考 | 置信度 | 说明 |
|---|---|---|---|
| 整备/干重 | MG ZR 公路车公开整备约 **1,000–1,150 kg**（随 1.4/1.8 等发动机/配置不同）；具体拉力赛车准备质量/最低重量 unknown | 中低 | 非本地存档；当前游戏 1000 kg 在公路量级内但非认证 |
| 轴距 | MG ZR 生产车常见 **2,500 mm** | 中 | 公开常识参考，未在线复核；本地 mesh 尺寸支持 MG ZR 身份但未直接量轴距 |
| 前轮距 | MG ZR 生产车常见约 **1,470 mm** 量级（具体版本/轮毂可能略异；未精确核实） | 低中 | 当前构造器 1.930 m 明显偏宽 |
| 后轮距 | MG ZR 生产车常见约 **1,465 mm** 量级（精确值未核实） | 低中 | 当前构造器 1.862 m（前×0.965，非独立测量） |
| 前轴静态载荷占比 | **unknown**（前置前驱车通常前轴偏重，常见约 60% 量级但无该车实测；当前构造器 0.5472 是几何/先验派生） | unknown | 不把 0.5472 当真值 |
| 前/后悬挂拓扑 | MG ZR 生产车通常为 **前麦弗逊、后多连杆**（Rover 25 平台架构，常见公开描述）；拉力改装版是否改动 unknown | 低中 | 当前游戏 `DoubleWishbone/DoubleWishbone` 属 GT 类别先验，无逐车证据 |
| 前/后弹簧类型 | 生产车常见螺旋弹簧（前麦弗逊、后多连杆）；当前游戏 GT 类 `Linear` 弹簧（无第三弹簧）是类别先验；拉力改装弹簧规格 unknown | 低 | — |

### 当前游戏值与对比
- 无 `vehicles.toml` 覆盖；active = `simMech`（raw Mech 在多项上不同，见下）。
- 当前 CSV/mech：质量 **1,000 kg**；`wheelbase_mm` **1,455.27 mm**；`front_track_width_mm` **1,307.19 mm**；`front_left_wheel_x_m` = −0.965；simMech 弹簧 875/1,350 N/mm（raw Mech 875/875，冲突）；ARB simMech 1,550/1,150（raw Mech 2,850/1,250，冲突）；camber −0.14 rad；ride_height simMech 0.31 m（raw Mech 0.34 m，冲突）；downforce simMech 前 30,700 / 后 40,700 N（raw Mech 前 40,700 / 后 30,700，前后对调，冲突）；扭矩 418.98 N·m；驱动 Front/Inline；转向 sin 0.406737 → 24.0°（真实限位 unknown）。
- 构造器当前生效/派生：质量 1000 kg；轴距 **2.650 m**（来自 `geometry_raw_axle_z_m` = [1.2, −1.45]，忽略 CSV 1.455 m）；前/后轮距 **1.930/1.862 m**；前轴占比 **0.5472**；Class = `GT`、`DoubleWishbone/DoubleWishbone`、运动比 0.85、`Linear` 弹簧、无第三弹簧；前/后主弹簧静态切线约 37,051 / 32,549 N/m；车轮半径 0.3074 m（两轴）、胎宽 0.1604 m（两轴）。
- 几何：P3D `MGZ` 宽 1.719 × 高 1.431 × 长 4.012 m；构造器 body [半宽 0.8596, 长 3.814, 高 1.9828]（高度字段与 P3D 差异大，记录待查）。
- 对比结论：真实 MG ZR 生产车轴距约 2.50 m，当前构造器 2.65 m 偏长约 6%，CSV 1.455 m 是明显坏值；当前构造器轮距 1.93/1.862 m 比 MG ZR 约 1.47 m 宽约 30%；当前质量 1000 kg 在 MG ZR 公路整备量级内但精确值/拉力口径 unknown；当前前轴 54.7% 与 GT 类 DW/DW/Linear 均无真车证据，生产架构更可能前麦弗逊/后多连杆螺旋弹簧（低中置信，待核）。审计标记 `CLASS_PRIORS_NOT_MEASURED_SUSPENSION`、`NO_VERIFIED_REAL_ROAD_WHEEL_LOCK`。

### Sources / local paths
- `docs/vehicle-audit/research/dossier-06.md:56-61`
- `assets/rd3/baked/data/cars/mgra.json`（`mech`/`simMech`、`int.General.ModelName=int_ml`、`type.info.type=MGZ`、`models[0].size` = 1.719 × 1.431 × 4.012 m、纹理名 `mgr_*`）
- `assets/rd3/baked/cars/mgra/MGZ.glb` JSON `extras`（source `.../mgra/MGZ.p3d`, paint_pack `mgra_00.big`）
- `docs/vehicle-audit/inventory.json` `mgra` 条目；`docs/vehicle-audit/ALL_VEHICLES.md:47`；`vendor/rd3-core/src/tuning.rs:113-171`

### Conflicts / open questions
1. 具体 MG ZR 拉力规格（Super 1600 / 1.8 / 自製游戏车）与年份 unknown；身份结论基于 MGZ code + ~4 m 级 mesh 尺寸，尚需外部资料/更多网格特征确认（但可排除 6R4 方向）。
2. CSV 轴距 1.455 m 与 geometry 推导 2.65 m、真实 MG ZR ~2.50 m 三者冲突；轮距 CSV 1.307 m、geometry 1.93/1.862 m、真实 ~1.47 m 三方冲突。
3. raw `Mech` 与 active `simMech` 在弹簧后 875 vs 1,350、ARB 2,850/1,250 vs 1,550/1,150、downforce 前后对调、ride height 0.34 vs 0.31 均冲突。
4. 当前 GT 类 DW/DW + Linear 弹簧与 MG ZR 生产车（前麦弗逊/后多连杆+螺旋弹簧）不一致；真实拉力改装悬挂未核实。
5. 真实前轴配重、轮角限位、转向比 unknown；当前 54.7% 前轴占比与 24° 等效轮角均非实测。

---

## 汇总表

| car_id | 资产名/模型 | 推断真车原型（年款） | 真车整备/干重 | 真车轴距 | 真车前/后轮距 | 真车前配重 | 真车前/后悬挂与弹簧 | 当前游戏质量/轴距/前/后轮距（生效派生） | 当前游戏悬挂/弹簧（类别先验） | 置信度 | 主要开放问题 |
|---|---|---|---|---:|---|---|---|---|---|---|---|---|
| hral | Lancia StratosRALLY / STR | Lancia Stratos HF Group 4 拉力（1970s；具体年款 unknown） | 约 980 kg（公路 HF，中低）；拉力口径 unknown | 约 2,180 mm（中） | unknown（~1.4 m 量级未核实） | unknown | unknown/低：独立悬挂，具体拓扑/弹簧未核实 | 895 kg / 2.400 m / 1.841 / 1.841 m | Formula：DW/DW，TorsionBar + 第三弹簧 | 车型中；年份/数值低 | CSV 轴距 1.309 m 与 geometry 2.40 m、真实 ~2.18 m 冲突；轮距/配重/拓扑/弹簧无证据；Mech simMech 前弹簧冲突 |
| htrx | Honda QuadDIRT PRO SIM / QAD | Honda Quad/ATV（具体 TRX 型号与年份 unknown） | unknown | unknown | unknown | unknown | unknown/低（典型 ATV 前双叉臂后摇臂，未核实） | 250 kg / 1.600 m（钳制） / 1.062 / 1.025 m | Formula：DW/DW，TorsionBar + 第三弹簧 | 类型中；具体型号/数值 unknown | CSV 轴距 0.2 m、轮距 0.15 m 坏值；Formula 先验误用；Mech/simMech 转向、ARB、downforce、ride 冲突 |
| irlx | Dallara IRLOVAL PRO SIM / GEF, INF | Dallara IRL 椭圆赛车（约 2003–2006；IR-03/IR-05 年款 unknown） | ~680 kg（1,500 lb 最低质量量级，口径 unknown，中低） | ~3,048 mm（120 in，中） | 约 1.9–2.0 m 量级（低/未核实） | unknown | 低中：前后双叉臂赛车布局（未核实）；弹簧类型 unknown/低 | 695 kg / 1.600 m（钳制） / 1.880 / 1.814 m | Formula：DW/DW，TorsionBar + 第三弹簧 | 车型中高；年款/数值低 | 轴距 1.6 m vs 真实 ~3.05 m 严重失真；GEF/INF 两 GLB 共享一台车参数；Mech/simMech 冲突；type.ini `inf` 异常 |
| mgra | MG Rally Car RALLY / MGZ | MG ZR 基础拉力赛车（2001–2005 平台；具体拉力规格/year unknown） | 约 1,000–1,150 kg（MG ZR 公路常见，中低）；拉力口径 unknown | 约 2,500 mm（中） | 约 1,470/1,465 mm 量级（低中） | unknown（当前派生 0.547） | 低中：前麦弗逊/后多连杆螺旋弹簧（生产 MG ZR，未在线复核） | 1000 kg / 2.650 m / 1.930 / 1.862 m | GT：DW/DW，Linear 弹簧，无第三弹簧 | 车型族中高；具体规格/数值低 | CSV 轴距 1.455 m vs geometry 2.65 vs 真实 ~2.50 m；轮距几何宽约 30%；Mech/simMech 多处冲突；拉力悬挂改装未核实 |

### 批次交付边界
- 本批次 4 车的真车身份与尺寸目前只有“资产/网格/车型常识”级别的证据，除 Lancia Stratos、Dallara IRL、MG ZR 的车型族级判断外，没有任何一辆完成逐字段的厂家/存档级核验；htrx 连具体车型都未确定。
- 本报告不写入任何运行时配置；`vehicles.toml` 未改动，所有“真实参考”均保留低/中置信与开放问题。
