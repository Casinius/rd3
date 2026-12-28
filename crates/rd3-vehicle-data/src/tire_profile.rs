//! 每台车的轮胎档案解析：把「GLB 量到的几何」+「型号对应的真实轮胎规格」落成刷子模型参数。
//!
//! 纯物理数据结构 `TireProfile`/`TireClass`/`TireSource` 由叶子仿真库 `rd3-sim`
//! 持有（刷子轮胎模型直接消费），数据层在这里保留旧路径并负责逐车规格表与
//! `build_profile` 解析。`resolve` 会在解析 `VehicleSpec` 时调用 `build_profile`
//! 与逐车 `apply_tire` 覆盖。
//!
//! # 来源等级
//!
//! * [`TireSource::Measured`]：直接从 GLB 量出（半径、宽度）。
//! * [`TireSource::Spec`]：按真实车型的轮胎规格（断面宽/扁平比/轮辋直径）。
//! * [`TireSource::Class`]：只知道类别（F1 / GT / 拉力 / 卡车），用该类的典型值。
//!
//! 标定时优先动 [`TireSource::Class`] 的项，`Spec` 与 `Measured` 不要动。

pub use rd3_sim::tire_profile::*;

trait ClassDefaults {
    fn brush_params(self) -> (f32, f32, f32, f32);
    fn relaxation_lengths(self) -> (f32, f32);
    fn load_sensitivity(self) -> f32;
    fn lat_mu_scale(self) -> f32;
    fn camber_gain_per_rad(self) -> f32;
    fn camber_thrust_coeff(self) -> f32;
}

impl ClassDefaults for TireClass {
    /// 刷子模型的核心形状参数。
    ///
    /// 返回 `(μ_peak, 纵向刷子刚度 Cx 系数, 侧向刷子刚度 Cy 系数, 松弛长度 m)`。
    ///
    /// * `μ_peak`：**最佳滑移率处的峰值附着系数**（干沥青）。
    ///   这是轮胎最敏感的参数，取值依据真实台架/实车数据：
    ///
    ///   | 类别 | μ_peak | 依据 |
    ///   | --- | --- | --- |
    ///   | 光头胎（F1/方程式） | 1.85 | 干地光头胎峰值 1.7–2.0，排位胎更高 |
    ///   | 半热熔（赛道日） | 1.45 | R888 / A048 级别 1.3–1.6 |
    ///   | 高性能街胎 | 1.15 | PS4S / PSS 级别 1.05–1.25 |
    ///   | 普通街胎 | 1.00 | 经济/舒适胎 0.9–1.1 |
    ///   | 拉力（松散路面） | 0.75 | 砾石面明显低于柏油 |
    ///   | 越野大胎 | 0.85 | 大块花纹在硬地上不如光头胎，但比砾石好 |
    ///   | 卡丁 | 1.35 | 小型光头胎，胎压高、升温快 |
    ///
    ///   **注意**：这里的 μ 是峰值（粘着），曲线在 P2 处取到 `μ·Fz`；
    ///   滑动摩擦由 P3 的纵坐标体现（μs/μk ≈ 1.10–1.20）。
    /// * `Cx / Cy` 系数：刷子模型的胎面刚度，乘以 `(μ·Fz)` 得到无量纲化刚度。
    ///   值越大 → 峰值出现在越小滑移 → 越"咬"。光头胎胎壁硬，峰值靠前。
    /// * `松弛长度`：轮胎变形滞后，典型 0.1–0.6 m。光头胎最短。
    fn brush_params(self) -> (f32, f32, f32, f32) {
        match self {
            // μ_peak（粘着峰）, Cx,   Cy,   松弛长度 m
            TireClass::Slick => (1.85, 12.0, 11.0, 0.12),
            TireClass::SemiSlick => (1.45, 10.5, 9.5, 0.18),
            TireClass::PerformanceStreet => (1.15, 9.0, 8.0, 0.28),
            TireClass::Street => (1.00, 8.0, 7.0, 0.35),
            TireClass::Rally => (0.75, 6.5, 5.5, 0.50),
            TireClass::OffRoad => (0.85, 5.5, 5.0, 0.60),
            TireClass::Small => (1.35, 9.5, 8.5, 0.10),
        }
    }

    /// 纵/侧向松弛长度（m），返回 `(longitudinal, lateral)`。
    ///
    /// 侧向松弛长度通常比纵向长：侧向变形要经过胎体/带束层的大变形，
    /// 而纵向由胎面刚性主导收敛更快。侧向保留原类别值，纵向取约 0.6×。
    fn relaxation_lengths(self) -> (f32, f32) {
        match self {
            // (纵向 m, 侧向 m)
            TireClass::Slick => (0.08, 0.12),
            TireClass::SemiSlick => (0.12, 0.18),
            TireClass::PerformanceStreet => (0.18, 0.28),
            TireClass::Street => (0.22, 0.35),
            TireClass::Rally => (0.32, 0.50),
            TireClass::OffRoad => (0.40, 0.60),
            TireClass::Small => (0.07, 0.10),
        }
    }

    /// 载荷敏感指数：`μ_eff = μ_peak · (Fz/Fz_nom)^-k`。
    ///
    /// 越大 → 越容易“载荷转移过多导致总抓地下降”。真实轮胎 k 约 0.15–0.25
    /// （光头胎/越野大胎胎面宽、压力分布更均匀反而对超载更敏感）。
    /// 旧值 0.05–0.11 明显偏低，会让载荷转移后的总侧向抓地偏高。
    /// 注意：静态载荷处仍有 `μ_eff = μ_peak`；提高 k 会改变 skidpad/制动
    /// 对载荷转移的敏感度，**不要**再用改 `μ_peak`/`lat_mu_scale` 去抵消。
    fn load_sensitivity(self) -> f32 {
        match self {
            TireClass::Slick => 0.20,
            TireClass::SemiSlick => 0.18,
            TireClass::PerformanceStreet => 0.16,
            TireClass::Street => 0.14,
            TireClass::Rally => 0.18,
            TireClass::OffRoad => 0.22,
            TireClass::Small => 0.10,
        }
    }

    /// 侧向峰值相对纵向峰值的比例 `μ_lat/μ_long`。
    ///
    /// 真实轮胎的侧向峰值**总是低于**纵向峰值：纵向力由整个胎面宽度上的
    /// 剪切共同承担，侧向力要经过胎面花纹的横向沟槽与胎肩，花纹越粗犷
    /// 损失越大。文献量级（Pacejka 干沥青、相同载荷）：
    ///
    /// * 光头胎 0.92-0.96（胎面无沟槽，各向异性主要来自接地印迹长宽比）
    /// * 高性能街胎 0.88-0.92
    /// * 普通街胎 0.88-0.93
    /// * 拉力块状花纹 0.85-0.90、越野大胎 0.80-0.87
    /// * 卡丁小胎 0.94-0.97（胎压高、接地印迹接近方形）
    ///
    /// 这里取每类的中间值；`vehicles.toml` 的 `tire.lat_mu_scale`
    /// 可以逐车覆盖。
    ///
    /// # 标定依据
    ///
    /// 用定速慢打方向的 skidpad（`examples/proto_bench`）对三台有实测
    /// skidpad 数据的车做三角定位：0.90 时 hc06 1.02 / hs2k 0.93 /
    /// jtra 0.92，与实车 1.02 / 0.92 / 0.92 全部吻合；0.95 则系统性高 5%。
    ///
    /// 注意：这组数字是在旧的低载荷敏感指数（k ≈ 0.05–0.11）下标定的。
    /// 后来 `load_sensitivity` 提高至真实量级（0.10–0.22）后，
    /// skidpad/制动会因载荷转移重分布产生漂移（见本轮标定报告）；
    /// 故意**不用**改 `mu_peak` 或这里的 `lat_mu_scale` 去抵消，保留此表为
    /// 历史基准，后续如有需要应重新做三角定位。
    fn lat_mu_scale(self) -> f32 {
        match self {
            TireClass::Slick => 0.94,
            TireClass::SemiSlick => 0.92,
            TireClass::PerformanceStreet => 0.90,
            TireClass::Street => 0.90,
            TireClass::Rally => 0.87,
            TireClass::OffRoad => 0.83,
            TireClass::Small => 0.95,
        }
    }

    /// camber 对**侧向峰值附着**的增益系数（每 rad camber 增加多少相对 μ）。
    ///
    /// 两种效应是不同的东西：
    /// * camber thrust：侧倾本身直接产生侧向力（`C_γ`，见下）；
    /// * camber gain：负 camber 让轮胎在侧偏时更"抗滑"——接地印迹的
    ///   压力分布被拉平，侧偏刚度与峰值侧向附着都上升。这是悬挂几何
    ///   在转弯时白送抓地的来源（双叉臂比麦弗逊明显，越野胎几乎没有）。
    ///
    /// 量级：-1°（0.0175 rad）约 +1.5%~2.5% 侧向峰值，取 ~1.5%/度
    /// ⇒ 2.6/rad 一档。文献（Milliken, *Race Car Vehicle Dynamics* §2.5、
    /// Pacejka §4.3.2）给的 camber 敏感度在 0.5-3%/度之间，随胎种上升。
    fn camber_gain_per_rad(self) -> f32 {
        match self {
            // 每 rad 的相对增量。文献（Milliken §2.5、Pacejka §4.3.2）给的
            // camber 敏感度是 **0.5-2%/度**，取偏保守的 1%/度左右：
            // 0.6/rad ≈ 1.05%/度。越野/拉力胎花纹块刚度低，取更小。
            TireClass::Slick => 1.0,
            TireClass::SemiSlick => 0.85,
            TireClass::PerformanceStreet => 0.7,
            TireClass::Street => 0.6,
            TireClass::Rally => 0.5,
            TireClass::OffRoad => 0.35,
            TireClass::Small => 0.45,
        }
    }

    /// camber thrust 系数 `C_γ`：侧向力 `Fy_γ = -C_γ·γ·Fz`，
    /// γ 为轮胎 camber 角（rad）。即每 rad camber 产生的 Fy/Fz。
    ///
    /// 量级参考（Pacejka §3.2.4 / MECA0525）：radial 胎
    /// `CC_γ ≈ 0.46/rad`，bias-ply 约 `1.1–1.7/rad`；
    /// `C_γ ≈ 5–10%` 的侧偏刚度。光头胎/半热熔胎壁硬、
    /// camber 刚度高；越野胎花纹块刚度低、camber thrust 弱。
    /// >5–10° camber 后该线性项饱和失效——本模型只取线性段，
    /// 大 camber 时由摩擦圆裁剪兜底。
    fn camber_thrust_coeff(self) -> f32 {
        match self {
            // 每 rad camber → Fy/Fz
            TireClass::Slick => 0.50,
            TireClass::SemiSlick => 0.45,
            TireClass::PerformanceStreet => 0.40,
            TireClass::Street => 0.30,
            TireClass::Rally => 0.20,
            TireClass::OffRoad => 0.15,
            TireClass::Small => 0.30,
        }
    }
}

/// 一台车的轮胎推断输入。
pub struct TireHint {
    pub car_id: &'static str,
    pub class: TireClass,
    /// 真实轮胎规格（断面宽 mm / 扁平比 / 轮辋英寸）。未知时给 `None`。
    pub section_mm: Option<f32>,
    pub aspect: Option<f32>,
    pub rim_inch: Option<f32>,
    pub note: &'static str,
}

/// 66 台车的轮胎类别与真实规格。
///
/// 依据是游戏里的 `model_name` 精确车型名（见 `data/cars/*.json` 的 `modelName`）。
/// 规格给 `None` 时用 GLB 量到的几何 + 类别典型值。
pub fn tire_hint(car_id: &str) -> Option<TireHint> {
    use TireClass::*;
    // (class, 断面宽 mm, 扁平比, 轮辋 inch, 说明)
    let (class, sec, asp, rim, note): (
        TireClass,
        Option<f32>,
        Option<f32>,
        Option<f32>,
        &'static str,
    ) = match car_id {
        // ---- 光头胎：F1 / 方程式 / 椭圆 ----
        "90gp" | "for1" => (Slick, None, None, None, "F1 2005 光头胎"),
        "80gp" | "forw" => (Slick, None, None, None, "F1 1960s 光头胎"),
        "for3" => (Slick, Some(200.0), Some(0.55), Some(13.0), "F3 光头胎"),
        "fbmw" => (Slick, Some(180.0), Some(0.55), Some(13.0), "FBMW 光头胎"),
        "ffor" => (
            Slick,
            Some(165.0),
            Some(0.70),
            Some(13.0),
            "FFord 165/70R13",
        ),
        "fjed" => (Slick, Some(180.0), Some(0.55), Some(13.0), "Formula Jedi"),
        "irlx" => (
            Slick,
            Some(280.0),
            Some(0.36),
            Some(15.0),
            "IRL 椭圆赛光头胎",
        ),
        "60gp" => (
            Slick,
            Some(235.0),
            Some(0.60),
            Some(15.0),
            "Lotus 49 光头胎",
        ),
        "vigp" => (Slick, Some(200.0), Some(0.55), Some(16.0), "W25 光头胎"),
        "45gt" => (Slick, Some(240.0), Some(0.55), Some(16.0), "W196 光头胎"),
        "gtli" => (SemiSlick, Some(185.0), Some(0.60), Some(13.0), "GT Light"),
        "spri" => (
            Slick,
            Some(300.0),
            Some(0.45),
            Some(15.0),
            "Sprint 右后巨胎",
        ),
        // ---- 赛道日 / 半热熔 ----
        "haat" => (
            SemiSlick,
            Some(195.0),
            Some(0.50),
            Some(15.0),
            "Atom 195/50R15",
        ),
        "ulti" => (SemiSlick, Some(245.0), Some(0.40), Some(17.0), "Ultima"),
        "bgtx" => (
            SemiSlick,
            Some(205.0),
            Some(0.50),
            Some(16.0),
            "VX220 205/50R16",
        ),
        "msv1" | "pcch" => (
            SemiSlick,
            Some(185.0),
            Some(0.60),
            Some(13.0),
            "Caterham 185/60R13",
        ),
        "msv2" | "pjp1" => (SemiSlick, Some(195.0), Some(0.50), Some(15.0), "JP1"),
        "fpau" | "msv4" => (
            SemiSlick,
            Some(240.0),
            Some(0.45),
            Some(17.0),
            "Palmer Audi",
        ),
        "gttu" => (SemiSlick, Some(235.0), Some(0.40), Some(18.0), "Koenig 360"),
        // ---- 高性能街胎 ----
        "4wdr" | "gnra" | "sech" => (
            PerformanceStreet,
            Some(205.0),
            Some(0.50),
            Some(16.0),
            "Impreza 205/50R16",
        ),
        "gara" => (
            PerformanceStreet,
            Some(225.0),
            Some(0.45),
            Some(17.0),
            "EVO 225/45R17",
        ),
        "hnsx" => (
            PerformanceStreet,
            Some(205.0),
            Some(0.50),
            Some(15.0),
            "NSX 205/50R15",
        ),
        "hs2k" => (
            PerformanceStreet,
            Some(225.0),
            Some(0.50),
            Some(16.0),
            "S2000 225/50R16",
        ),
        "jtra" | "msv3" => (
            PerformanceStreet,
            Some(225.0),
            Some(0.45),
            Some(18.0),
            "350Z 225/45R18",
        ),
        "ecir" | "ralx" => (
            PerformanceStreet,
            Some(205.0),
            Some(0.50),
            Some(17.0),
            "Clio V6 205/50R17",
        ),
        "dtmx" | "test" => (
            SemiSlick,
            Some(245.0),
            Some(0.645),
            Some(18.0),
            "DTM 245/645R18",
        ),
        "hira" => (
            PerformanceStreet,
            Some(205.0),
            Some(0.50),
            Some(15.0),
            "Quattro 拉力",
        ),
        "hral" => (
            PerformanceStreet,
            Some(205.0),
            Some(0.60),
            Some(15.0),
            "Stratos",
        ),
        "rarx" | "rral" => (Street, Some(165.0), Some(0.80), Some(13.0), "A110 165R13"),
        "70gt" => (
            PerformanceStreet,
            Some(195.0),
            Some(0.50),
            Some(15.0),
            "Beta Turbo 195/50R15",
        ),
        "60gt" => (
            PerformanceStreet,
            Some(255.0),
            Some(0.60),
            Some(15.0),
            "Corvette 255/60R15",
        ),
        "musc" | "dist" => (
            PerformanceStreet,
            Some(235.0),
            Some(0.60),
            Some(15.0),
            "Firebird",
        ),
        "mgre" => (
            PerformanceStreet,
            Some(225.0),
            Some(0.50),
            Some(16.0),
            "MG XPower",
        ),
        // ---- 街胎 ----
        "msv0" | "rccu" => (
            Street,
            Some(205.0),
            Some(0.45),
            Some(16.0),
            "Clio 205/45R16",
        ),
        "hc06" | "typ2" | "typr" => (
            Street,
            Some(205.0),
            Some(0.45),
            Some(17.0),
            "Civic EP3 205/45R17",
        ),
        "mgra" => (Street, Some(185.0), Some(0.55), Some(15.0), "MG 拉力"),
        "nicp" | "v8hp" | "v8su" => (
            PerformanceStreet,
            Some(235.0),
            Some(0.40),
            Some(17.0),
            "V8 Supercar 控制胎",
        ),
        // ---- 拉力 / 越野 ----
        "bamo" | "babu" => (Rally, Some(235.0), Some(0.75), Some(15.0), "Baja 拉力胎"),
        "pada" => (OffRoad, Some(265.0), Some(0.65), Some(17.0), "Dakar 越野胎"),
        "doff" => (
            OffRoad,
            Some(265.0),
            Some(0.65),
            Some(16.0),
            "Pajero EVO 越野胎",
        ),
        "srai" => (OffRoad, Some(235.0), Some(0.75), Some(15.0), "Buggy 越野胎"),
        "mtru" => (
            OffRoad,
            Some(420.0),
            Some(0.85),
            Some(25.0),
            "Monster Truck 66x43-25",
        ),
        "stru" => (OffRoad, Some(300.0), Some(0.80), Some(22.5), "Stranna 卡车"),
        "ctru" => (
            OffRoad,
            Some(280.0),
            Some(0.75),
            Some(15.0),
            "Craftsman 沙地椭圆胎",
        ),
        "dodg" => (
            PerformanceStreet,
            Some(275.0),
            Some(0.60),
            Some(15.0),
            "Charger",
        ),
        // ---- 小型机械 ----
        "goka" => (Small, Some(115.0), Some(0.55), Some(5.0), "卡丁 10x4.5-5"),
        "hlaw" => (Small, Some(90.0), Some(0.70), Some(8.0), "割草机"),
        "htrx" => (Small, Some(180.0), Some(0.55), Some(10.0), "ATV 22x7-10"),
        _ => return None,
    };

    Some(TireHint {
        car_id: Box::leak(car_id.to_string().into_boxed_str()),
        class,
        section_mm: sec,
        aspect: asp,
        rim_inch: rim,
        note,
    })
}

/// 组装一台车的完整轮胎档案。
///
/// `measured` 是 GLB 量到的 `(半径, 宽度)`；缺失时用轮胎规格算。
pub fn build_profile(car_id: &str, measured: Option<(f32, f32)>) -> TireProfile {
    let hint = tire_hint(car_id);
    let class = hint.as_ref().map_or(TireClass::Street, |h| h.class);
    let (mu, cx, cy, _) = class.brush_params();
    let (relax_long, relax_lat) = class.relaxation_lengths();
    let load_sens = class.load_sensitivity();

    let (geom_radius, geom_width, geom_src) = match measured {
        Some((r, w)) => (r, w, TireSource::Measured),
        None => {
            // 用规格算：半径 = 轮辋半径 + 断面宽 × 扁平比
            let (sec, asp, rim) = hint
                .as_ref()
                .and_then(|h| Some((h.section_mm?, h.aspect?, h.rim_inch?)))
                .unwrap_or((205.0, 0.50, 16.0));
            let sidewall = sec * asp / 1000.0;
            let r = rim * 0.0254 * 0.5 + sidewall;
            (r, sec / 1000.0, TireSource::Spec)
        }
    };

    // 规格里的断面宽与 GLB 量到的胎宽通常一致（±5%）。不一致时以 GLB 为准——
    // GLB 是这台车实际用的模型，规格是"这台车应该是"。
    let spec_aspect = hint.as_ref().and_then(|h| h.aspect);
    let spec_width = hint.as_ref().and_then(|h| h.section_mm).map(|s| s / 1000.0);
    let aspect_ratio = spec_aspect
        .map(|a| if a > 1.5 { a / 100.0 } else { a })
        .unwrap_or(0.5);

    let _ = spec_width;

    TireProfile {
        radius_m: geom_radius,
        width_m: geom_width,
        aspect_ratio,
        class,
        mu_peak: mu,
        brush_stiffness_long: cx,
        brush_stiffness_lat: cy,
        lat_mu_scale: class.lat_mu_scale(),
        relaxation_length_long_m: relax_long,
        relaxation_length_lat_m: relax_lat,
        load_sensitivity: load_sens,
        camber_thrust_coeff: class.camber_thrust_coeff(),
        camber_gain: class.camber_gain_per_rad(),
        provenance: TireProvenance {
            geometry: geom_src,
            class: if hint.is_some() {
                TireSource::Spec
            } else {
                TireSource::Class
            },
            shape: TireSource::Class,
        },
        spec_note: hint.as_ref().map_or("未知型号", |h| h.note),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_car_id_has_a_hint() {
        // 66 台车必须全部覆盖，否则会静默退化成 Street
        let ids = [
            "goka", "htrx", "fjed", "hlaw", "srai", "gtli", "haat", "msv1", "pcch", "ffor", "fbmw",
            "for3", "irlx", "rarx", "rral", "msv2", "pjp1", "vigp", "45gt", "fpau", "msv4", "hral",
            "90gp", "for1", "70gt", "bgtx", "ulti", "mgra", "bamo", "msv0", "rccu", "gttu", "60gp",
            "80gp", "forw", "hira", "dtmx", "test", "spri", "babu", "hc06", "typ2", "typr", "hs2k",
            "4wdr", "gnra", "sech", "hnsx", "gara", "nicp", "v8hp", "v8su", "ecir", "ralx", "mgre",
            "dodg", "60gt", "ctru", "jtra", "msv3", "pada", "doff", "dist", "musc", "mtru", "stru",
        ];
        assert_eq!(ids.len(), 66);
        for id in ids {
            assert!(tire_hint(id).is_some(), "{id} 缺轮胎档案");
        }
    }

    #[test]
    fn classes_have_ordered_mu() {
        assert!(TireClass::Slick.brush_params().0 > TireClass::SemiSlick.brush_params().0);
        assert!(TireClass::SemiSlick.brush_params().0 > TireClass::Street.brush_params().0);
        assert!(TireClass::Street.brush_params().0 > TireClass::Rally.brush_params().0);
    }

    #[test]
    fn slick_peaks_sooner_than_street() {
        // 刷子刚度越大，峰值滑移越小
        assert!(TireClass::Slick.brush_params().1 > TireClass::Street.brush_params().1);
    }

    #[test]
    fn measured_geometry_beats_spec() {
        let p = build_profile("45gt", Some((0.383, 0.251)));
        assert_eq!(p.provenance.geometry, TireSource::Measured);
        assert!((p.radius_m - 0.383).abs() < 1e-6);
        // 没有几何时用规格算，结果应在同一量级
        let q = build_profile("45gt", None);
        assert!(
            (q.radius_m - 0.383).abs() < 0.08,
            "规格推的半径 {}",
            q.radius_m
        );
    }

    #[test]
    fn small_machines_are_small() {
        for id in ["goka", "hlaw", "htrx"] {
            let p = build_profile(id, None);
            assert!(p.radius_m < 0.30, "{id} 半径 {}", p.radius_m);
            assert_eq!(p.class, TireClass::Small);
        }
    }
}

/// 按轮胎类别返回中性包默认的形状参数
/// `(mu_peak, Cx, Cy, 纵向松弛, 侧向松弛, 载荷敏感, 侧向峰值比例, 外倾增益, 外倾推力)`。
pub fn class_shape_defaults(class: TireClass) -> (f32, f32, f32, f32, f32, f32, f32, f32, f32) {
    let (mu, cx, cy, _rl) = class.brush_params();
    let (relax_long, relax_lat) = class.relaxation_lengths();
    (
        mu,
        cx,
        cy,
        relax_long,
        relax_lat,
        class.load_sensitivity(),
        class.lat_mu_scale(),
        class.camber_gain_per_rad(),
        class.camber_thrust_coeff(),
    )
}
