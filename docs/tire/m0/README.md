# M0 · 旧模型迁移基线（非实胎数据）

基线 `62c4f5a2505434205134a47a4739a794692e6709`，采样前的 `git status --porcelain` 见 `worktree.txt`。已有自动换挡改动等 24 个跟踪文件（+75/-4），未纳入本提交；本机完整差异 `.tmp/lag-m0/base.diff`（`git diff --binary HEAD`，SHA256 `bf63d9c18035d93a6b93e80d06e99aa52be6e8d3daeac40ff74bb57710ed16cd`）。改动前按计划顺序运行四组 debug 回归：106、42、10、23 通过，无失败。原始日志 `.tmp/lag-m0/before{1..4}.log`。加入夹具后 sim 109 通过、1 个手动采集用例。

```sh
TIRE_OUT="$PWD/target/tire-m0" cargo test --release -p rd3-sim --lib capture_legacy_tire -- --ignored
diff docs/tire/m0/curves.csv target/tire-m0/curves.csv
diff docs/tire/m0/metrics.csv target/tire-m0/metrics.csv
cargo run --release -p rd3-core --example tire_step_bench
```

`crates/rd3-sim/src/sim/tire/bench.rs` 的 `Frame` 序列以 m/s 指定 Vx、Vy、ωR；R 和宽度取 `tests.rs::profile_for_class`，Street 0.29545/0.205、Slick 0.3352/0.240、Rally 0.36675/0.235 m。名义 3500 N，dt=1 ms，外倾、偏航率为零，路面和温度倍率各 1。Analytic 用 `step_patch`（含集总松弛），Distributed 用五条等载 lane，Mixed 是旧整车分支在平地上的简化，复用驻留权重；不把三者当作同一真值。`free` 从静止轮开始，惯量 1.2 kg·m²，零外力矩，三次试算后记录提交轮速；其他均指定轮速。`p_proxy_W` 为不含滚阻的合力模乘滑速，不是局部滑动热。

- `curves.csv`：每条稳态滑移从零状态跑 200 步，保存末值；反向阶跃及特殊工况保存选定步。用带符号的 Mz，不除以 Fy。
- `metrics.csv`：纵、侧、联合 (0.8,0.6) 均沿激励方向投影，滑移向量 `(ωR−Vx,−Vy)/|Vx|`。斜率取 ±0.001 中心差分，峰值在 0..0.2 每 0.005 取样，峰后取 0.5；+0.04→−0.04 阶跃以后 200 步末值为目标，首次达到变化量 63% 的步末读数。Vx=20 m/s。
- `wheel.csv`：指定轮速，每工况预热 250 步后计时 1000 步；含计时开销，不含轮速试算。

Street 3500 N 过零第 21 步，解析/分布式 Fx 为 1975.7/2802.2 N；抱死第一步 −3489.6/−2802.2 N，烧胎第一步 3497.7/2802.2 N，250 步后二者幅值均约 2802 N。300 km/h 联合滑移时 Mz 为 29.09/1.65 N·m。Mixed 在这些低速点同分布式，高速点同解析。

## 单车（本机，不是 Sandy Bridge 验收）

Intel Core i7-9750H，rustc 1.100.1 x86_64-unknown-linux-gnu，默认目标指令集，release thin LTO、codegen-units=1。`FlatGround`，1 kHz，每工况 64×32 个预热后样本，整车 `Vehicle::step`，测量窗口分配和重新分配次数均为 0。

| 工况 | p50 µs | p95 µs |
|---|---:|---:|
| 直线 |82.639|125.300|
| 联合滑移 |97.385|138.530|
| 后轮抱死 |87.507|135.739|
| 烧胎 |56.339|93.619|
| 高速 |232.077|333.341|
