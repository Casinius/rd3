# 逐车车辆与悬挂配置（`data/vehicles.toml`）

`vendor/rd3-core/data/vehicles.toml` 是逐车配置的唯一运行时入口，
统一承载原型身份/动力/轮胎（原 `data/prototypes.json`）、量产尺寸/质量（原 `tuning.rs::stock_axles`/`stock_mass`）与悬挂组件覆盖（原 `data/suspension.toml`）。
由 `vendor/rd3-core/src/vehicle_config.rs` 用 `include_str!` 内嵌并在首次访问时解析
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
| `motion_ratio` | 无量纲 | 轮心位移 / 弹簧位移 |
| `bump_travel_m` | m | 静平衡起的压缩行程 |
| `droop_travel_m` | m | 静平衡起的回弹行程 |
| `tire_deflection_m` | m | 静载轮胎垂直挠度，决定 `tire_rate = m·g / deflection` |

所有字段都是可选的；只覆盖显式写出的字段，其余仍用类别先验。
注意 `topology` 还会影响外倾增益先验：若同时写 `topology` 和 `camber_gain_per_m`，
两者都生效（显式 `camber_gain_per_m` 最后写入）。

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
- 悬挂硬点、杆长等真实几何（资产中没有可靠数据，仍为参数化轮迹族）。

这些字段可在后续版本按同样的逐车覆盖机制加入。
