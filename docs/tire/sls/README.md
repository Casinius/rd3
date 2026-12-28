# SLS-C-v1 轮胎迁移验收

**已接入，暂缓发布。** 单轮台架已执行的数值比较通过；整车耗时明显超出预算，没有 i5-2500 复测和独立实胎数据。[原计划](../../TIRE_SLS_PLAN.md)的门槛不变，不保留旧算法开关。

## M6–M7：唯一执行路径

- [冻结输入、旧工作区重建及三组基线](../m6/README.md)。M6 分两次提交材料和界面。B 的收敛序列在隔离副本失败，未插值补齐。`elastic_limit_matches_frozen_small_slip` 用 B 的 Street 小滑移数据核对同核 `K₁=0` 的力和矩。屈服前用均值、滑动用末值，例如单轴 1 ms 内从零加载到两倍屈服位移，冲量是 75 Pa·s，不是全段取末值的 100 Pa·s。边界收缩的释放不再作为滑移热。
- `Vehicle` 必有四个 `MaterialWheel`。手动和 AI 在 `DriveSession` 共用 `Vehicle::step`，桥接走该会话，回放从相同初态重放输入。轮相位只提交到 `WheelState.spin`。接地和腾空均只向每轮热模型传一次 `(Df + Dv) / dt`，离斑内耗包含在 `Dv` 中。`place` 丢弃的储能单记，保留历史和温度。旧 pack 的松弛长度只保留读写兼容，不参与计算。
- 默认 5 × 96 个 ID。若单轮半径过大、最短接触斑不足以归一化，初始化时只加密该轮。状态及系数用 `f64`：`h/τ=10⁻⁸` 时 `f32` 衰减因子会舍入成 1，十万次后丢失约 0.1% 的松弛。每 lane 独立结算库存，重入时恢复零牵引，再提交候选触及的全部 ID。
- 轮速残差使用与车身同一切向冲量。切线贯穿驻留时长、相位、压力归一化、材料和返回；切线失效、制动过零或需要重新线性化时用同核差分或加密。沿用一期制动约束，制动热按绝对角行程，不是过零前后两个独立制动力矩解。加密耗尽返回错误，整车报告轮号，不替换力。

## M8：标定和迁移差异

[数值汇总](summary.md)列出 legacy、A、B、C 的九组名义比较。按 `20 m/s` 驻留刚度匹配后，斜率最大偏差 1.25%，扫描峰值最大偏差 0.97%，不再额外缩放。选用 **C，ρ=0.25，τ=4 ms** 作为工程起点，不是拟合得到的实胎参数。[24 组扫参](sweep.csv)中 Street 纵向斜率仅在 89335–89744 N 之间变化，而反向后 200 ms 内耗为 7.94–129.84 J。单靠旧力曲线不能确定松弛谱。

C 不模拟峰后弱化。Street 纵向滑移 0.5 时 legacy 为 2802 N，A 为 3001 N，B 为 3496 N，C 为 3485 N。C 在深滑仍接近 B，**0–0.20 的扫描峰值不是全局峰值**。没有独立峰后或反向实测来约束额外的界面状态，因此没有引入 D；这项差异仍需实测核对。TC 的有效载荷、路面与温度各计一次，按 [7 类胎 × 3 档载荷 × 3 档速度](traction.csv) 更新峰值比例和上升段 99% 目标。

- [矩阵](matrix.csv)：三类胎 × 四档载荷 × 三个方向，先定温再开反馈，含峰位、深滑、回正矩、63% 响应和反向分项热。[工况](cases.csv)含抱死、烧胎、高速、倒车、五路面与变宽。[单轮抱死](locked_stop.csv)不是整车刹停。
- 同一整车 100 km/h 刹至低于 0.1 m/s：1 kHz 为 26.937 m（旧 26.918 m），600 Hz 为 26.924 m（旧 26.905 m）。整车沉降后静止窗口仍有小于 0.37 N 的切向分量；未变形无偏置单轮台架为零。
- [时间和空间](convergence.csv)、[分项热](energy.csv)、[循环](cycles.csv)、[短预热](phase.csv)、[多圈](periodic.csv)沿用同一名义尺度。96 点滑动循环的绝对残差从 600 到 1000 Hz 略升，随后到 4/8 kHz 连续下降。不能把通过有限网格比较当成严格收敛证明。多圈判据检查可观测量，非逐 ID 周期证明。

## M9–M10：性能阻塞

i7-9750H，x86_64，rustc 1.100.1，release、thin LTO、单 codegen unit。下表是 p95，单位 **µs / 1 ms 物理步**。旧版来自 [M6](../m6/old.bench)；[计时原文](performance.txt)中 pre 是已有稀疏库存和共享系数的 SLS，post 加轮速切线，final 再加单调首次屈服定位及后续正确性修正。独立四轮台架使用规定轮心速度和载荷，含隐式求解，不能从整车时间直接相减。各阶段分开运行，未锁频。

| 工况 | 旧整车 | pre | post | final 整车 | final 四轮 |
|---|---:|---:|---:|---:|---:|
| 直行 | 119 | 763 | 426 | 421 | 304 |
| 联合 | 138 | 6011 | 3375 | 2486 | 2007 |
| 后轮锁死 | 127 | 1920 | 637 | 450 | 314 |
| 烧胎 | 83 | 3053 | 1759 | 1499 | 1128 |
| 高速 | 328 | 2303 | 1163 | 1573 | 1102 |

- 每工况 64 × 32 步，计时段分配及重分配均为 0。整车四轮平均试算从 16 次降到 8 次（锁死 6 次）。独立四轮五工况各 8192 次求解，差分触发均为 0，另有制动过零测试强制覆盖差分重试。联合滑动每整车步仍约 20798 次局部返回迭代、1749 次接受路径细分。高速尾延迟比 post 差；尚未完成黏着批处理、进一步的逐项计时与优化。
- 本机五工况均超过四轮 200 µs、整车 410 µs 和旧版 1.5 倍的目标。指定 i5-2500 未测。`don1/rai` 四辆 45gt、预热 120 帧、600 帧 `RaceField` 更新（不含渲染）：旧均值 4.239 ms、p99 5.697 ms；新均值 21.443 ms、p95 35.501 ms、p99 38.559 ms。仅仿真已超过 60 fps 预算。
- `cargo check --workspace --all-targets --all-features` 通过。三种工作区测试均仅 `vendor/rd3-core/tests/wheel_centers.rs:198` 的 `wheel_centers_45gt_arch_positions` 失败：45gt 前轴 z=1.175，期望约 +1.35。用同一 baked 目录在冻结快照重现，未修改资产或放宽断言。后续修正复测 `rd3-sim` 三种构建各 113 通过；`rd3-core` 轮胎、热、回放七个目标共 50 通过，两个忽略的采集入口另行执行。

## 复现

仓库根目录执行。`report.py` 只检查单轮数值，不批准发布。`curves.csv` 沿用 M5 列名，C 的 `p_slip_W` 是两类热功率之和；其他输入见 [run.txt](run.txt)。

```sh
export RD3_ASSETS=/home/cyan/rd3/baked  # 换成本机的 baked 目录
cargo check --workspace --all-targets --all-features
for features in --no-default-features --all-features ''; do
  CARGO_PROFILE_TEST_OPT_LEVEL=2 cargo test --workspace --no-fail-fast $features
done
TIRE_OUT="$PWD/target/tire-sls/m7" cargo test --release -p rd3-sim --lib capture_lagrangian -- --ignored
python3 docs/tire/sls/report.py target/tire-sls/m7
cmp docs/tire/sls/traction.csv target/tire-sls/m7/traction.csv
cargo test --release -p rd3-core --test tire_material migration_car -- --ignored --nocapture
cargo run --release -p rd3-core --example tire_step_bench
cargo run --release -p rd3-core --example sim_bench -- don1/rai 600
```
