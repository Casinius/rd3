# M6 改造前冻结（仿真回归，不是实测）

基线 `dbb35cd0cb18cc25356297a690f8419b7e7d6753` 加当时工作区。仓库外 `/home/cyan/rd3-sls-baseline-20261228-220928/` 的 `src` 由 `git archive`、`git apply worktree.patch` 和 `tar xf untracked.tar` 重建；除独立 rbfx 子模块外所有跟踪和非忽略未跟踪文件逐个 `sha256sum -c ../SHA256SUMS` 通过。补丁 SHA256 `43d92895e3b21941aafac870b12336ec26a3ebdcded72322f26759de3cdf6187`，未跟踪归档 `5c5c39e7b6de3b5ad350d7211f30e8f16b74626cd5961ed81e8c354d0343ff40`。复现依赖此快照，不是单独的提交。原始命令、编译和测试输出见快照 `log`。sim 两种构建各 129 通过，core 回放、热和材料集成共 9 通过。

- legacy：`capture_legacy_tire` 的曲线和统计与 [M0](../m0/README.md) 逐字节一致，重新计时见 `legacy-wheel.csv`。默认整车见 `old.bench`。
- A：原实验构建整车见 `A.bench`。`capture_lagrangian` 五份 CSV 与 `../m5/` 逐字节一致，直接引用。包括三类胎的名义斜率、峰值、反向阶跃、分辨率与相位对照。
- B：仅在隔离副本 `constant/` 的台架 `Rig::new` 对同一全周轮调用一期恒 μ 构造器。先采 TC、标定、相位，再采收敛；`B/` 保存前三项，CSV 中的 Lagrangian 仅表示全周输运。原求解器在收敛序列报 `Material(NoConvergence)`，不使用部分文件，不修改原算法补值。见快照 `B2.log`。

`captures.sha256` 是快照根下三组有效输出清单。i7-9750H，rustc 1.100.1 x86_64-unknown-linux-gnu，默认指令集，release thin LTO，codegen-units=1。台架输入协议沿用 M0、M5，64×32 次整车定时不包含准备窗口。旧例未输出细分次数；不是指定基准机验收。
