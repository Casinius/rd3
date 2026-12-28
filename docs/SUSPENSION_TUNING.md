# 逐车车辆与悬挂配置（`data/vehicles.toml`）

`crates/rd3-vehicle-data/data/vehicles.toml` 是逐车配置的唯一运行时入口，
统一承载原型身份/动力/轮胎（原 `data/prototypes.json`）、量产尺寸/质量（原 `tuning.rs::stock_axles`/`stock_mass`）与悬挂组件覆盖（原 `data/suspension.toml`）。
由 `crates/rd3-vehicle-data/src/vehicle_config.rs` 用 `include_str!` 内嵌并在首次访问时解析
（编译期即把文件打进二进制，不依赖运行目录下的文件系统）。

优先级：

1. `vehicles.toml` 中显式写出的字段（逐车、逐轴；没写的字段为空，不会清零）；
2. `tuning.rs` 的车型类别先验（`CarClass` 推导）；
3. `AxleTuning::PRIOR` 常量兜底。

文件格式版本为 `schema_version = 1`，未知字段、非法数值区间、版本不符都会在加载时报错。

## 字段

每轴（`[cars."<car_id>".front]` / `.rear`）可选字段：

| 字段 | 单位 | 含义 |
|---|---|---|
| `topology` | 枚举 | `macpherson` / `double_wishbone` / `multi_link` / `solid_axle` / `rigid`，决定 `sim::suspension::Geometry` 与默认外倾增益 |
| `spring_kind` | 枚举 | `linear` / `progressive` / `torsion_bar` / `leaf`，决定主弹簧的力函数 |
| `spring_n_per_m` | N/m | 轮心等效弹簧刚度（`AxleTuning::spring_n_per_m`） |
| `damper_critical_ratio` | 无量纲 | 阻尼比；基础阻尼 `c = 2ζ√(m_sprung·k)` |
| `arb_n_per_m` | N/m | 防倾杆刚度 |
| `camber_gain_per_m` | rad/m | 外倾增益（正压缩方向补偿） |
| `roll_center_m` | m | 侧倾中心高度 |
| `bump_steer_per_m` | rad/m | 压缩转向 |
| `motion_ratio` | 无量纲 | 轮心位移 / 弹簧位移（Linearized 兼容标定；Hardpoint 由几何表实时给出） |
| `bump_travel_m` | m | 相对静平衡的压缩行程（同时是 Hardpoint 表格压缩端点） |
| `droop_travel_m` | m | 相对静平衡的回弹行程（同时是 Hardpoint 表格回弹端点） |
| `tire_deflection_m` | m | 静载轮胎垂直挠度，决定 `tire_rate = m·g / deflection` |
| `suspension_tier` | 枚举 | `linearized`（默认）/ `hardpoint` / `rigid`；Hardpoint 必须同时给出匹配的拓扑与硬点几何 |
| `hardpoint` | 表 | 右轮设计位硬点几何（`kind` = `double_wishbone` / `macpherson`；坐标约定 `+X` 外、`+Y` 上、`+Z` 前，原点在设计轮心高度，地面在 `y - tire_radius`） |

所有字段都是可选的；只覆盖显式写出的字段，其余仍用类别先验。
注意 `topology` 还会影响外倾增益先验：若同时写 `topology` 和 `camber_gain_per_m`，
两者都生效（显式 `camber_gain_per_m` 最后写入）。

### tier / topology 允许矩阵

| tier \ topology | `macpherson` | `double_wishbone` | `multi_link` | `solid_axle` | `torsion_beam` | `rigid` |
|---|---|---|---|---|---|---|
| `linearized` | 允许 | 允许 | 允许 | 允许 | 允许 | 允许（旧刚性语义） |
| `hardpoint` | 仅匹配 MacPherson kind | 仅匹配 DoubleWishbone kind | 拒绝 | 拒绝 | 拒绝 | 拒绝 |
| `rigid` | 允许（覆盖拓扑） | 允许 | 允许 | 允许 | 允许 | 允许 |

`hardpoint` 配置校验额外要求：`suspension_tier = "hardpoint"` 时必须有显式
匹配的 `topology` 和合法 `hardpoint` 几何；硬点 `wheel_center.x` / `tire_radius`
必须与解析后的半轮距/轮半径一致（容差 2cm 或 3%）；给错 kind 的 `upper_*` /
`strut_*` 字段、退化几何（零长摆臂轴、球头落在轴上、减振器端点重合、坐标越界）
都会被明确报错。程序化构造不合法组合时数据层显式降级到 Linearized 并在
`Axle::degraded_reason` 记录原因，不会静默丢弃。

### 行程/静态下沉约定

* 运动学 `q`（包括硬点表）是**相对静态设计位置**的轮跳；车辆状态
  `compression_m` 是**相对完全伸展/弹簧零位**的坐标，静平衡在 `static_sag_m`。
* 物理限位在相对静态坐标下就是 `[-droop_travel, +bump_travel]`；因此
  `Axle::limits()` 返回 `(static_sag_m - droop, static_sag_m + bump)`。
  `sag > droop` 时下界为正（弹簧在下止点前仍有压缩），仍落在硬点表有效域内。
* Hardpoint 弹簧/阻尼标定使用实际硬点运动比：弹簧坐标用减振器长度差
  `∫mr dq`，静态轮端力 = 静态角载荷，静态轮心刚度匹配 `spring_n_per_m`，
  阻尼阀系数换算到减振器坐标后在运行时再换算回轮端力。Linearized 保持旧标定数值。
* 硬点 `HardpointSolver` 若部分采样 Newton 失败会标记 `HardpointStatus::PartialSolve`
  并把有效行程收窄到连续成功区间；静态失败/非法几何返回显式状态，数据层降级。
  不产生 NaN 或荒谬侧倾中心/侧视瞬心（近平行与越界几何返回中性 0）。

## 当前已迁移的条目

原先散落在 `tuning.rs` / `sim/suspension/mod.rs` 的逐车硬编码分支已迁入本文件：

- `goka`：前后 `rigid`，`motion_ratio = 1.0`，`bump_travel_m = droop_travel_m = 0.0`，`tire_deflection_m = 0.008`；
- `hs2k`、`hnsx`：前后 `double_wishbone`；
- `hc06`：前 `macpherson`，后 `double_wishbone`；
- `doff`：前 `double_wishbone`，后 `multi_link`，前后 `spring_kind = "progressive"`；
- `jtra`、`msv3`：前后 `multi_link`。

## 新增一台车的覆盖

在 `data/vehicles.toml` 的 `[cars."<car_id>"]` 下（或 `.["<car_id>".suspension.front/rear]`）加：

```toml
[cars."mycar".front]
topology = "double_wishbone"
spring_kind = "progressive"
motion_ratio = 0.85

[cars."mycar".rear]
topology = "multi_link"
```

不需要改 Rust 代码。`tests/suspension_toml.rs` 验证覆盖进入 `CarTuning`，
`src/vehicle_config.rs` 的单元测试验证解析与字段应用。

## 尚未暴露的参数（下一批）

这一版只覆盖“组件级”结构字段和原 6 个标量，以下仍是类别先验或公式固定：

- 减振器低/高速阀系数与拐点（目前由 `damper_critical_ratio` 按固定倍率生成）；
- 渐进弹簧二次项系数（目前固定 `rate * 2.5`）；
- `dual_rate` / `helper` / `air` 等弹簧种类（`spring.rs` 已有类型但未暴露）；
- 第三弹簧（互通弹簧）的存在与刚度比（当前仅 Formula 非刚性轴默认 `0.4k`）；
- 硬点/杆长等真实几何目前通过 `suspension_tier = "hardpoint"` + `hardpoint` 表逐轴配置；
  资产本身仍无可靠硬点数据，默认车辆继续使用参数化轮迹族。

这些字段可在后续版本按同样的逐车覆盖机制加入。
