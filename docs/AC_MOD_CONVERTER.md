# Assetto Corsa 车辆模组转换器（rd3_ac_export）

`crates/rd3-vehicle-data/src/bin/rd3_ac_export.rs` 可以把一份**明文** Assetto Corsa 车辆模组转换成 RD3 的独立车辆资产包：`pack.toml` + `cars/<id>/car.toml` + 由 KN5 转换的 `cars/<id>/model.glb`。它只依赖 AC 车辆目录，与具体模组解耦；换一辆车只需改 `--car` / `--out` / `--car-id`。不会向包内加入赛道。

## 用法

```bash
cargo run -p rd3-vehicle-data --bin rd3_ac_export -- \
  --car <AC车辆目录> \
  --out packs/<pack-id> \
  [--pack-id <id>] [--pack-name <name>] \
  [--car-id <id>] [--car-name <name>] \
  [--class formula|gt|touring|heavy] \
  [--model <kn5>] [--skin <name>] [--kn5-to-gltf <exe>] [--no-model]
```

`--car` 指向包含 `data/`、`ui/` 和 KN5 的车辆根目录，不是 `data/` 本身。加密的 `.acd` 不解析；使用前应让 AC 生成/解密明文 `data/`。默认会自动选取车辆目录中最大的非 `collider*.kn5` 作为视觉模型，并调用外部 `kn5-to-gltf` 生成带内嵌贴图的 `cars/<id>/model.glb`；可用 `--skin` 选择车漆（`none` 保留 KN5 内嵌贴图），`--no-model` 跳过模型，或用 `--kn5-to-gltf` / `KN5_TO_GLTF` 指定工具路径。转换结束后工具会自动通过标准 `PackRoot::open()` + `car()` 加载校验。

## 已映射字段

- 视觉模型：车辆根目录下的主 `.kn5` 通过 `kn5-to-gltf --glb` 转为 `cars/<id>/model.glb`，默认选择第一个 skin 并将几何、材质与贴图打包进 GLB；支持 `--skin` / `none` / `--no-model`。转换后会检查 GLB 中 `WHEEL_LF/RF/LR/RR` 节点是否存在（缺失仅告警）。
- 基本尺寸/质量：`car.ini TOTALMASS`、`suspensions.ini [BASIC] WHEELBASE`、`[FRONT]/[REAR] TRACK`、`CG_LOCATION`（前后配重）；`GRAPHICS_OFFSET.y` 作为 CG 高度，`TYRES.INI RADIUS` 作为轮半径。
- 引擎：`engine.ini [ENGINE_DATA] MINIMUM/LIMITER`、`power.lut`（按 idle..limiter 128 点均匀重采样）；`peak_torque_nm` 取 LUT 峰值，loader 会归一化曲线形状。
- 传动：`drivetrain.ini [TRACTION] TYPE`、`[GEARS] FINAL` 与各档位（已乘主减速比）、`[DIFFERENTIAL] POWER/COAST/PRELOAD`（仅按 `POWER` 取锁止率，`PRELOAD` 取预载荷）。
- 气动：`aero.ini` 各翼面的 `CHORD/SPAN/ANGLE` 与 `LUT_AOA_CL/CD`，在 80 m/s 参考速度换算 `drag_area_m2` 与前后轴下压力；按翼面 `POSITION.z` 相对轴距分配前后比例。`downforce_max_n` 取换算总下压的 102%。
- 悬挂：`SPRING_RATE` 直接作为轮心等效刚度；阻尼比由 `(DAMP_BUMP + DAMP_REBOUND)/2` 对静载簧上质量临界阻尼估算；`ARB`、`BUMPSTOP_UP/DN`；轮胎垂向挠度由 `corner_mass·g / TYRE RATE` 计算。未提供的项留给 pack 的悬挂类别先验。
- 双叉臂硬点：AC 轴段为 DWB/双叉臂且 `WBCAR_TOP/BOTTOM_FRONT/REAR`、`WBTYRE_TOP/BOTTOM`、`WBCAR_STEER`、`WBTYRE_STEER` 齐全时，写入 `suspension_tier = "hardpoint"` 与 `[suspension.<axle>.hardpoint]`。AC 硬点以轮心为原点、X 向车内为正且只定义左侧；转换器按右轮设计帧映射为 `[half_track - ac_x, ac_y, ac_z]`，轮心写 `[half_track, 0, 0]`。AC 没有独立减振器/摇臂点时，`damper_lower` 取 `WBTYRE_BOTTOM`（下球头/推杆端），`damper_chassis` 取 `WBCAR_TOP_FRONT` 与 `WBCAR_TOP_REAR` 的中点作为等效底盘/摇臂安装点；这是从现有叉臂几何推导的估计值，不是 AC 原厂减振器坐标。`BASEY`/`ROD_LENGTH` 是车高/推杆长度调整，不作为硬点坐标叠加。硬点缺失、拓扑不支持或运行期求解/标定失败时回退 linearized。
- 轮胎：`NAME` 决定 tire class（slick/semi_slick/street/rally/offroad 等），`WIDTH`、`RADIUS`/`RIM_RADIUS`（换算扁平比）、`RELAXATION_LENGTH`、`DX0/DY0`（峰值 μ 与横向系数）；其余 Pacejka 参数交回 pack 的 tire class 标定。
- 转向：`STEER_LOCK / STEER_RATIO` 换算 `max_steer_deg`；前后静态 camber 直接写入。

## 未映射/限制

- 不转换 UI 图片、AC 专属动画/特效和内饰交互脚本；视觉模型只取主 KN5（默认跳过 `collider*.kn5`），不改写纯物理/碰撞几何。
- 生成模型需要本机安装 `kn5-to-gltf`，并可通过 PATH、`--kn5-to-gltf` 或 `KN5_TO_GLTF` 指定；转换器本身不包含 KN5 解析实现。
- 不套用 AC Pacejka 全参数和原厂 roll center/bump steer/TOE 曲线；DWB 硬点会转换为 RD3 hardpoint 层级并由求解器从几何推导运动比/侧倾中心，但减震器/摇臂安装点是从叉臂几何估计，MacPherson/多连杆等未支持拓扑仍回退 linearized，因此不是逐参数 1:1 复刻。
- 差速器仅映射 `POWER` 锁止率与 `PRELOAD`，`COAST` 锁止不写入（pack 当前差分模型为单锁止率）。
- 刹车、燃油、热模型、电子辅助（除 traction_control 布尔）未映射。
- AC 的 units 约定：`SPRING_RATE` 按 AC 无 motion ratio 的轮心等效处理；如果某模组的 `SPRING_RATE` 实际写在弹簧端，需要手动按运动比换算后再生成。

## 在 RD3 中运行生成的车辆包

生成的 pack 是纯车辆层，不会复制赛道。RD3 支持按顺序叠加多个 pack 层（Unix 用 `:`，Windows 用 `;` 分隔），因此用基础 pack 提供赛道和 AI 车辆即可：

```bash
RD3_ASSETS="$PWD/packs/asw_er_domaltazor:$PWD/packs/rd3" \
RD3_CAR=er_domaltazor ./scripts/run-rd3.sh
```

只把 `RD3_ASSETS` 指向 `packs/asw_er_domaltazor` 时，`rd3_pack_has` 会因为该层没有赛道而返回 0，app 报错 `Asset pack does not declare the selected track or car`；这不是转换失败，而是纯车辆包需要叠加赛道/基础车辆层。包内 `cars/<id>/model.glb` 会由 app 直接导入，`WHEEL_LF/RF/LR/RR` 节点会被用作四个车轮枢轴。
