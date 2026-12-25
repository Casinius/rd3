# rd3 → rbfx 迁移计划（评估稿，未写代码）

> 状态：计划/评估。`/home/cyan/rd3`（Bevy 版）保持不动、继续可用；本目录（`rd3_rbfx`）只承载移植实验。
> 结论先行：**可行，推荐"Rust 内核桥接 + rbfx 渲染壳"方案**。性能预期大体持平（GPU ±15% 以内），主要收益在编辑器/资产管线/烘焙 GI，主要风险在引擎不稳定性和 app 层重做工作量。

---

## 1. rd3 现状盘点（迁移的东西到底是什么）

rd3 的价值几乎全部在 `rd3-core`（纯 Rust，无引擎依赖），渲染壳是可替换的：

| 模块 | 依赖 | 迁移处置 |
| --- | --- | --- |
| `core::assets`（.fxo/.p3d/GLB/JSON 解析校验） | 无 | **原样保留** |
| `core::geom`（BVH + 射线） | 无 | **原样保留** |
| `core::sim`（1kHz 车辆动力学、brush 胎、悬挂、传动、气动） | 无 | **原样保留** |
| `core::racing`（DriveSession/RaceField/AI pursuit/计圈/覆盖率） | 无 | **原样保留** |
| `tools/bake`（decompiled→baked：KTX2 BC1/BC3、GLB 改写） | 无（Rust 工具） | **原样保留** |
| `app::*`（Bevy：流式、整轨合并、切轮、天空、HUD、相机、曝光） | Bevy 0.20/wgpu | **需要用 rbfx 重写**（迁移的全部工作量在这层） |

关键实测数据（来自 `rd3/docs/ARCHITECTURE.md`）：

- 物理 1kHz 子步：**0.44–0.60 ms/帧**（60fps 预算的 2.6–3.6%）→ 计算放在哪边都行，FFI 开销可忽略。
- 整轨合并后 draw call：don1 **1135→128**，uk11 **707→69**。
- 确定性：sim 无墙钟/随机 → 逐位回放是既有验收手段，**迁移不能破坏它**。
- 资产：`baked/` 已是 BC 压缩 KTX2 + mip，6.6 GB GLB 全量读是 Bevy 侧加载问题。

## 2. rbfx 现状（官方 README/文档 + 中间版公告，2025-12 核实）

- C++17、MIT、Urho3D 实验分支；**无稳定版**，明确声明会有破坏性变更；主要开发者单一（bus factor 低）。
- 图形后端矩阵（README 原文）：**Linux: Vulkan 1.0 ✔ / OpenGL 4.1 ✔**；Windows 另有 D3D11/12；macOS 经 MoltenVK。→ Linux 桌面 Vulkan 可用，与 wgpu 同级。
- 渲染：重写过统一着色器（DX/GL 一套）、可用的 PBR、球谐环境光、**光照贴图烘焙器 + light probe baker、反射探针（带混合）**、compute shader、图形化粒子系统。
- 资产：原生 glTF 导入（AssImp 已移除），Blend/FBX 部分支持；WYSIWYG 编辑器（Dear ImGUI），**编辑器内直接跑游戏**、自动资产导入。
- 脚本：Lua/AS 已移除，C# 绑定为实验性；正式路径是 C++ 组件。
- 物理：自带引擎物理仍是 Bullet 系（公告中"换 Jolt/PhysX"仍是计划项）——对本项目**无所谓**，见 §3。
- UI：编辑器 ImGUI，游戏内 RmlUI（WIP）。网络：重写的底层复制（无 Urho 场景复制）。

## 3. 策略选择

| | 方案 A：Rust 内核桥接（推荐） | 方案 B：rd3-core 全量重写为 C++ |
| --- | --- | --- |
| 做法 | rd3-core 编成 cdylib（C ABI），rbfx 游戏工程通过 FFI 每 帧 喂输入/取快照、驱动物理 | 轮胎/悬挂/AI/计圈全部译成 C++，做成 rbfx 插件 |
| 物理/比赛语义 | 零改动，确定性/回放/lap_probe 全保 | 全部重验：1kHz 胎面 stick-slip、逐位回放、调校成果全部有翻译回归风险 |
| 工作量 | 桥接层 2–4 天 + app 壳重写（见 §6） | 壳重写 + 数月级内核翻译与标定 |
| 引擎耦合 | core 不碰引擎（现行 ARCHITECTURE 硬规则延续） | 深度绑定 rbfx API |
| 判定 | **选 A**。以后若 FFI/工具链真的成为瓶颈再议 B，目前没有任何证据支持付这个代价 | 否 |

碰撞说明：rd3 的 OBB 碰撞用 Parry 只做几何/流形，刚体积分与轮胎全自写。桥接方案里 Parry 留在 Rust 侧，**不用** rbfx/Bullet 做车体动力学（会破坏 1kHz 固定顺序求解的确定性）。

## 4. 性能评估

### 4.1 相对现状（Bevy 0.20 + wgpu/Vulkan）的预期优势

| 项 | 说明 | 预期量级 |
| --- | --- | --- |
| 烘焙 GI | rbfx 光照贴图 + light probe + SH 环境光：静态赛道光照离线烘焙，替代现在"程序天空 cubemap + 1 级联动态阴影"的组合；画质上台阶的同时**省每帧开销**（少动态光/阴影级联） | 画质显著↑；帧开销 -0.5~2 ms（待基准） |
| 迭代速度（开发性能） | C++ 增量编译 + 编辑器内直接跑/热更资产，对比 cargo 全量重编（Bevy 升版即大改）+ 手写 --shot 截图验收 | 改一轮动效从"分钟级重编"降到"秒级重载" |
| 剔除 | Urho 系 Octree 场景剔除 + 批处理；现在整轨合并是手工保 128 draw，rbfx 可作为第二道保险，未来不合并也能跑 | 打平或更省 CPU |
| 资产管线 | 编辑器自动导入 glTF；`tools/bake` 产物直接喂 | 加载路径更短（待验证 KTX2，见 §7） |
| 后端 | Linux Vulkan 1.0 ✔，与 wgpu 同 API 级别；D3D12 已在（未来 Windows 无忧） | 打平 |
| 多人潜力 | rbfx 新网络层（低层、可靠） | 远期选项 |

### 4.2 预期劣势 / 风险

| 项 | 说明 | 缓解 |
| --- | --- | --- |
| 渲染器成熟度 | Bevy 0.20 渲染图现代且在快速优化；rbfx 渲染器是小团队手写管线，同场景帧时间未必占优，需基准说话 | M3 基准门：同机同轨 A/B，退化 >15% 即回退 |
| 引擎无稳定版 | API 破坏性变更；上游单人主导 | 固定 commit 子模块 + 壳层薄封装（沿用 app/core 边界纪律） |
| app 层全部重做 | 流式/合并/切轮/天空/HUD/相机/present 兼容（PRESENTATION_HANG 那类坑要重踩一遍，好在 SDL 系通常好于裸 winit/Wayland） | 这是主要成本，§6 排期 |
| KTX2 支持未证实 | baked/ 全是 KTX2 BC1/BC3；Urho 系传统吃 DDS/KTX，rbfx 具体版本支持面要在 M0 验证 | 最坏情况：bake 工具加一路 DDS 输出（半小时级改动） |
| HUD/UI 重写 | Bevy 文本 HUD → RmlUI/ImGUI 叠层 | 排期内 |
| C# 无关紧要 | 我们逻辑在 Rust，不走 C# | 忽略 |
| 2 核构建 | 首次全量编引擎+编辑器用 `-j2` 会久（一次性的） | ccache + 固定 commit，只付一次 |

### 4.3 明确不变化的量（迁移不影响的性能项）

- 物理耗时：0.44–0.60 ms/帧在 Rust 侧原样保留；FFI 每帧一个快照（几百字节）+ 一份输入，**< 0.01 ms**。
- 确定性/回放/lap_probe 验收链：core 未动，全部成立。
- 加载大头仍是纹理显存/解码，baked/ 压缩格式两侧同待遇。

## 5. 目录规划（rd3_rbfx）

```
rd3_rbfx/
├── rbfx/            # 固定 commit 的 rbfx 子模块
├── rd3-core-ffi/    # Rust: rd3-core + 薄 C ABI 层（cbindgen 出头文件），cdylib
├── plugin/          # C++: rbfx 游戏工程——Rd3Vehicle 组件、输入采样、HUD、场景装载
├── assets -> /home/cyan/rd3/baked   # 只读引用，不复制
└── docs/MIGRATION_PLAN.md
```

## 6. 分阶段计划与验收门

| 阶段 | 内容 | 验收门 | 粗估（业余节奏） |
| --- | --- | --- | --- |
| M0 技术探针 | 克隆固定 commit，`-j2`+ccache 编引擎与编辑器；跑样例；核实：本机 Vulkan 驱动稳定性、KTX2/DDS 纹理格式支持、物理库版本、SDL/Wayland 表现、空场景 720p 帧率 | 样例在 1280×720 窗口流畅运行 | 1–2 天 |
| M1 内核桥接 | rd3-core cdylib + C ABI（`DriveSession` 生命周期/输入/快照/遥测 dump）；rbfx 插件无渲染先跑物理 | `lap_probe` 同输入圈速与 Bevy 版一致（遥测 JSON diff 逐位对齐） | 2–4 天 |
| M2 渲染壳对齐 | 装载 don1（GLB+KTX2）、合并等价物、追尾相机、天空/环境、FXAA、1 级联阴影、基础 HUD | 1280×720 截图与 Bevy 版对照可接受；60fps@低画质 | 1–2 周 |
| M3 比赛功能 | 4 车 + AI + 切轮 + 材质修补 + 流式（如仍需要）+ `--bench` 等价物 | 同机 A/B 基准：帧时间/加载时长/内存，退化 ≤15% 才继续 | 1–2 周 |
| M4 GI 升级与决策 | don1 烘焙光照贴图 + probe；画质/帧耗对照；最终 go/no-go | 有数据后定夺：rbfx 转正 or Bevy 继续主力 | 3–5 天 |

回退策略：`/home/cyan/rd3` 全程不动、始终可跑；rd3_rbfx 整目录可随时删除重来（符合"派生产物隔离"的既有纪律）。

## 7. M0 必须回答的问题清单

1. 本机 Intel iGPU + 该 Vulkan 驱动下 rbfx 样例稳不稳（wgpu 曾踩 Wayland/present 坑，SDL 是否避开了）。
2. KTX2（BC1/BC3 + mip）直读支持；不支持则 bake 加 DDS 路径。
3. 引擎自带物理当前实际是 Bullet 还是已换 Jolt（仅记录，不影响车体动力学路线）。
4. 空场景/样例场景帧率基线（720p，本机双核）。
5. 首次全量构建耗时（-j2 + ccache 冷/热）。

## 8. 总判定

- **能不能迁**：能。rd3 的架构纪律（core 零引擎依赖）恰好是为这种迁移预留的口子，桥接成本很低；代价集中在 app 壳重写（约 5–7 周业余节奏到 M4 决策点）。
- **性能上不上算**：运行时帧率预期打平（±15% 待基准确认）；**画质/毫秒比**因烘焙 GI 预期上升；真正的硬收益是编辑器迭代速度、资产管线和 D3D12/Vulkan 双后端的平台面。若 M3 基准退化明显，回退无沉没成本。
