//! 把 Assetto Corsa 车辆模组的明文 `data/`（car.ini / suspensions.ini /
//! drivetrain.ini / engine.ini / aero.ini / tyres.ini / electronics.ini /
//! 扭矩与气动 LUT）以及车辆 KN5 视觉模型转换为 RD3 资产包中的一台车辆。
//!
//! 用法示例：
//! ```text
//! cargo run -p rd3-vehicle-data --bin rd3_ac_export -- \
//!   --car /tmp/mod/content/cars/er_domaltazor \
//!   --out packs/asw_er_domaltazor \
//!   --pack-id asw_er_domaltazor \
//!   --pack-name "ASW ER Domaltazor" \
//!   --car-id er_domaltazor \
//!   --car-name "ESTÜ Racing ER_Domaltazor" \
//!   --class formula
//! ```
//!
//! 该工具只读 AC 的明文 data 目录（不处理加密的 `data.acd`）；KN5 模型通过
//! 外部 `kn5-to-gltf` 转成 `cars/<car-id>/model.glb`。转换结束后会立刻用
//! `PackRoot` 重新打开生成的包并加载车辆做一次校验。

use std::collections::{BTreeMap, HashMap};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};

use rd3_vehicle_data::pack::PackRoot;

const RHO: f32 = 1.225;
const DOWNFORCE_REF_SPEED: f32 = 80.0;
const SPRUNG_FRACTION: f32 = 0.9; // 与 rd3_vehicle_data::tuning::SPRUNG_FRACTION 一致
const GRAVITY: f32 = 9.81;
const TORQUE_SAMPLES: usize = 128;

// ---------------------------------------------------------------------------
// 命令行
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Cli {
    car_dir: PathBuf,
    out_dir: PathBuf,
    pack_id: Option<String>,
    pack_name: Option<String>,
    pack_description: Option<String>,
    car_id: Option<String>,
    car_name: Option<String>,
    class: Option<String>,
    model: Option<PathBuf>,
    no_model: bool,
    skin: Option<String>,
    kn5_to_gltf: Option<PathBuf>,
}

fn print_usage() {
    eprintln!(
        "用法: rd3_ac_export --car <AC车辆目录> --out <pack输出目录> [选项]\n\
         \n\
         必填:\n\
         \x20 --car <dir>            Assetto Corsa 车辆目录（包含 data/ 与 ui/；不是 data/ 本身）\n\
         \x20 --out <dir>            输出资产包目录（会写入 pack.toml 与 cars/<car-id>/car.toml）\n\
         选项:\n\
         \x20 --pack-id <id>         资产包 id（默认 ac_<car-id>）\n\
         \x20 --pack-name <name>     资产包显示名（默认 \"AC <car-name>\"）\n\
         \x20 --pack-description <s> 资产包描述\n\
         \x20 --car-id <id>          车辆 id（默认取车辆目录名）\n\
         \x20 --car-name <name>      车辆显示名（默认取 ui_car.json 的 brand + name）\n\
         \x20 --class <formula|gt|touring|heavy>  显式车辆类别（缺省由质量/尺寸自动判定）\n\
         \x20 --model <kn5>          显式指定要转换的 KN5（默认取车辆目录中最大的非 collider .kn5）\n\
         \x20 --no-model             跳过 KN5 视觉模型转换（只生成物理数据）\n\
         \x20 --skin <name>          传给 kn5-to-gltf 的车漆 skin（默认工具默认第一个；none 保留内嵌贴图）\n\
         \x20 --kn5-to-gltf <exe>    kn5-to-gltf 可执行文件路径（默认读 KN5_TO_GLTF 环境变量或 PATH）\n\
         \x20 -h, --help             显示帮助\n"
    );
}

fn parse_args() -> Result<Cli, String> {
    let mut car_dir = None;
    let mut out_dir = None;
    let mut pack_id = None;
    let mut pack_name = None;
    let mut pack_description = None;
    let mut car_id = None;
    let mut car_name = None;
    let mut class = None;
    let mut model = None;
    let mut no_model = false;
    let mut skin = None;
    let mut kn5_to_gltf = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut next_value = |name: &str| -> Result<String, String> {
            args.next().ok_or_else(|| format!("参数 {name} 需要一个值"))
        };
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "--car" => car_dir = Some(PathBuf::from(next_value("--car")?)),
            "--out" => out_dir = Some(PathBuf::from(next_value("--out")?)),
            "--pack-id" => pack_id = Some(next_value("--pack-id")?),
            "--pack-name" => pack_name = Some(next_value("--pack-name")?),
            "--pack-description" => pack_description = Some(next_value("--pack-description")?),
            "--car-id" => car_id = Some(next_value("--car-id")?),
            "--car-name" => car_name = Some(next_value("--car-name")?),
            "--class" => class = Some(next_value("--class")?),
            "--model" => model = Some(PathBuf::from(next_value("--model")?)),
            "--no-model" => no_model = true,
            "--skin" => skin = Some(next_value("--skin")?),
            "--kn5-to-gltf" => kn5_to_gltf = Some(PathBuf::from(next_value("--kn5-to-gltf")?)),
            other => return Err(format!("未知参数: {other}")),
        }
    }

    let car_dir = car_dir.ok_or("缺少必填参数 --car")?;
    let out_dir = out_dir.ok_or("缺少必填参数 --out")?;
    if !car_dir.is_dir() {
        return Err(format!("--car 不是目录: {}", car_dir.display()));
    }
    if let Some(class) = &class {
        if !matches!(class.as_str(), "formula" | "gt" | "touring" | "heavy") {
            return Err(format!(
                "--class 只能是 formula/gt/touring/heavy，收到 {class:?}"
            ));
        }
    }
    if no_model && model.is_some() {
        return Err("--model 与 --no-model 不能同时使用".into());
    }
    Ok(Cli {
        car_dir,
        out_dir,
        pack_id,
        pack_name,
        pack_description,
        car_id,
        car_name,
        class,
        model,
        no_model,
        skin,
        kn5_to_gltf,
    })
}

// ---------------------------------------------------------------------------
// INI / LUT 解析
// ---------------------------------------------------------------------------

#[derive(Debug, Default, Clone)]
struct IniFile {
    /// section(大写) -> key(大写) -> value(原始字符串 trim 后)
    sections: HashMap<String, BTreeMap<String, String>>,
}

impl IniFile {
    fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("读取 {} 失败: {e}", path.display()))?;
        Ok(Self::parse(&text))
    }

    fn load_optional(path: &Path) -> Result<Option<Self>, String> {
        if !path.is_file() {
            return Ok(None);
        }
        Ok(Some(Self::load(path)?))
    }

    fn parse(text: &str) -> Self {
        let mut sections: HashMap<String, BTreeMap<String, String>> = HashMap::new();
        let mut current = String::new();
        for (line_no, raw_line) in text.lines().enumerate() {
            let mut line = raw_line.trim();
            if line_no == 0 {
                line = line.trim_start_matches('\u{feff}');
            }
            if line.is_empty() || line.starts_with(';') || line.starts_with('#') || line.starts_with("//") {
                continue;
            }
            // 去掉行尾注释（AC data 文件中 `;`/`#` 不会出现在有效值里）
            if let Some(pos) = line.find([';', '#']) {
                line = line[..pos].trim();
                if line.is_empty() {
                    continue;
                }
            }
            if line.starts_with('[') && line.ends_with(']') {
                current = line[1..line.len() - 1].trim().to_ascii_uppercase();
                sections.entry(current.clone()).or_default();
                continue;
            }
            if current.is_empty() {
                continue;
            }
            if let Some((key, value)) = line.split_once('=') {
                let key = key.trim().to_ascii_uppercase();
                let value = value.trim().to_string();
                if !key.is_empty() {
                    sections
                        .entry(current.clone())
                        .or_default()
                        .insert(key, value);
                }
            }
        }
        Self { sections }
    }

    fn get(&self, section: &str, key: &str) -> Option<&str> {
        self.sections
            .get(&section.to_ascii_uppercase())?
            .get(&key.to_ascii_uppercase())
            .map(|s| s.as_str())
    }

    fn get_any(&self, sections: &[&str], key: &str) -> Option<&str> {
        sections.iter().find_map(|s| self.get(s, key))
    }

    fn section_names(&self) -> Vec<String> {
        let mut names: Vec<String> = self.sections.keys().cloned().collect();
        names.sort();
        names
    }
}

fn parse_f32(text: &str) -> Option<f32> {
    let t = text.trim().trim_end_matches(',').trim();
    t.parse::<f32>().ok().filter(|v| v.is_finite())
}

fn get_f32(ini: &IniFile, section: &str, key: &str) -> Option<f32> {
    ini.get(section, key).and_then(parse_f32)
}

fn get_vec3(ini: &IniFile, section: &str, key: &str) -> Option<[f32; 3]> {
    let raw = ini.get(section, key)?;
    let mut vals = raw
        .split(',')
        .filter_map(|p| parse_f32(p))
        .collect::<Vec<_>>();
    vals.truncate(3);
    if vals.len() == 3 {
        Some([vals[0], vals[1], vals[2]])
    } else {
        None
    }
}

fn round_to(v: f32, decimals: i32) -> f32 {
    let m = 10f32.powi(decimals);
    (v * m).round() / m
}

/// 读取 AC 的 `.lut`（`x|y` 每行，支持 `;`/`#` 注释，按 x 排序）。
fn parse_lut(path: &Path) -> Result<Vec<(f32, f32)>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("读取 LUT {} 失败: {e}", path.display()))?;
    let mut pts: Vec<(f32, f32)> = Vec::new();
    for raw in text.lines() {
        let mut line = raw.trim();
        if line.is_empty() || line.starts_with(';') || line.starts_with('#') || line.starts_with("//") {
            continue;
        }
        if let Some(pos) = line.find([';', '#']) {
            line = line[..pos].trim();
        }
        let parsed = if let Some((a, b)) = line.split_once('|') {
            parse_f32(a).zip(parse_f32(b))
        } else if let Some((a, b)) = line.split_once('=') {
            parse_f32(a).zip(parse_f32(b))
        } else if let Some((a, b)) = line.split_once(',') {
            parse_f32(a).zip(parse_f32(b))
        } else {
            None
        };
        if let Some(p) = parsed {
            pts.push(p);
        }
    }
    if pts.len() < 2 {
        return Err(format!(
            "LUT {} 有效采样点不足（至少 2 个，实际 {}）",
            path.display(),
            pts.len()
        ));
    }
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(pts)
}

fn sample_lut(pts: &[(f32, f32)], x: f32) -> f32 {
    if x <= pts[0].0 {
        return pts[0].1;
    }
    let last = pts[pts.len() - 1];
    if x >= last.0 {
        return last.1;
    }
    let idx = pts.partition_point(|p| p.0 < x);
    let lo = pts[idx - 1];
    let hi = pts[idx];
    let dx = hi.0 - lo.0;
    if dx.abs() < 1e-12 {
        lo.1
    } else {
        lo.1 + (hi.1 - lo.1) * (x - lo.0) / dx
    }
}

fn resolve_data_file(data_dir: &Path, name: &str) -> PathBuf {
    let normalized = name.replace('\\', "/");
    let p = Path::new(&normalized);
    if p.is_absolute() {
        p.to_path_buf()
    } else {
        data_dir.join(p)
    }
}

// ---------------------------------------------------------------------------
// AC 数据提取
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct TyreData {
    name: Option<String>,
    width: Option<f32>,
    radius: Option<f32>,
    rim_radius: Option<f32>,
    relaxation_length: Option<f32>,
    vertical_rate: Option<f32>,
    dx0: Option<f32>,
    dy0: Option<f32>,
}

impl TyreData {
    fn from_ini(ini: &IniFile, section: &str) -> Self {
        Self {
            name: ini.get(section, "NAME").map(|s| s.to_string()),
            width: get_f32(ini, section, "WIDTH"),
            radius: get_f32(ini, section, "RADIUS"),
            rim_radius: get_f32(ini, section, "RIM_RADIUS"),
            relaxation_length: get_f32(ini, section, "RELAXATION_LENGTH"),
            vertical_rate: get_f32(ini, section, "RATE"),
            dx0: get_f32(ini, section, "DX0"),
            dy0: get_f32(ini, section, "DY0"),
        }
    }
}

#[derive(Debug)]
struct AeroData {
    drag_area_m2: f32,
    downforce_front_n: Option<f32>,
    downforce_rear_n: Option<f32>,
    downforce_max_n: Option<f32>,
}

fn convert_aero(data_dir: &Path, wheelbase_m: f32) -> Result<AeroData, String> {
    let Some(ini) = IniFile::load_optional(&data_dir.join("aero.ini"))? else {
        return Ok(AeroData {
            drag_area_m2: 0.40,
            downforce_front_n: None,
            downforce_rear_n: None,
            downforce_max_n: None,
        });
    };

    let q_ref = 0.5 * RHO * DOWNFORCE_REF_SPEED * DOWNFORCE_REF_SPEED;
    let mut total_cd_area = 0.0f32;
    let mut front_downforce = 0.0f32;
    let mut rear_downforce = 0.0f32;
    let mut wing_count = 0usize;

    for section in ini.section_names() {
        if !section.starts_with("WING_") {
            continue;
        }
        let chord = get_f32(&ini, &section, "CHORD");
        let span = get_f32(&ini, &section, "SPAN");
        let angle = get_f32(&ini, &section, "ANGLE");
        let Some(cl_name) = ini.get(&section, "LUT_AOA_CL") else {
            continue;
        };
        let (Some(chord), Some(span), Some(angle)) = (chord, span, angle) else {
            continue;
        };
        if chord <= 0.0 || span <= 0.0 {
            continue;
        }
        let area = chord * span;
        let cl_gain = get_f32(&ini, &section, "CL_GAIN").unwrap_or(1.0);
        let cd_gain = get_f32(&ini, &section, "CD_GAIN").unwrap_or(1.0);

        let cl_pts = parse_lut(&resolve_data_file(data_dir, cl_name))?;
        let cl = sample_lut(&cl_pts, angle) * cl_gain;
        let cd = match ini.get(&section, "LUT_AOA_CD") {
            Some(cd_name) => {
                let pts = parse_lut(&resolve_data_file(data_dir, cd_name))?;
                sample_lut(&pts, angle) * cd_gain
            }
            None => 0.0,
        };
        // 尾翼/前翼面积上的有效系数；q_ref 下即为参考速度处的力
        let downforce = (q_ref * area * cl).max(0.0);
        total_cd_area += area * cd.max(0.0);

        let z = get_vec3(&ini, &section, "POSITION").map(|v| v[2]);
        let front_fraction = match z {
            Some(z) if wheelbase_m > 1e-6 => {
                // 车身局部 +Z 向前，前后轴在 ±wheelbase/2；按杠杆距离分到前后轴
                ((z + wheelbase_m * 0.5) / wheelbase_m).clamp(0.0, 1.0)
            }
            _ => 0.5,
        };
        front_downforce += downforce * front_fraction;
        rear_downforce += downforce * (1.0 - front_fraction);
        wing_count += 1;
    }

    let drag_area_m2 = total_cd_area.clamp(0.05, 5.0);
    let total_downforce = front_downforce + rear_downforce;
    if wing_count == 0 || total_downforce <= 1e-3 {
        return Ok(AeroData {
            drag_area_m2,
            downforce_front_n: None,
            downforce_rear_n: None,
            downforce_max_n: None,
        });
    }
    // 自动挡位不从中间截断 AC 气动：留 2% 余量，使 pack 验证器不再缩放参考值
    let cap = (total_downforce * 1.02).clamp(1.0, 50_000.0);
    Ok(AeroData {
        drag_area_m2: round_to(drag_area_m2, 4),
        downforce_front_n: Some(round_to(front_downforce, 2)),
        downforce_rear_n: Some(round_to(rear_downforce, 2)),
        downforce_max_n: Some(round_to(cap, 2)),
    })
}

#[derive(Debug)]
struct EngineData {
    idle_rpm: f32,
    redline_rpm: f32,
    peak_torque_nm: f32,
    torque_curve: Vec<f32>,
    traction_control: bool,
}

fn convert_engine(data_dir: &Path) -> Result<EngineData, String> {
    let path = data_dir.join("engine.ini");
    let ini = IniFile::load(&path)?;
    let idle_rpm = get_f32(&ini, "ENGINE_DATA", "MINIMUM")
        .or_else(|| get_f32(&ini, "ENGINE_DATA", "MIN_RPM"))
        .unwrap_or(1000.0);
    let redline_rpm = get_f32(&ini, "ENGINE_DATA", "LIMITER")
        .or_else(|| get_f32(&ini, "ENGINE_DATA", "REDLINE"))
        .unwrap_or(8000.0);
    if redline_rpm <= idle_rpm {
        return Err(format!(
            "engine.ini 的 LIMITER({redline_rpm}) 必须大于 MINIMUM({idle_rpm})"
        ));
    }

    let lut_name = ini
        .get_any(&["HEADER", "ENGINE_DATA"], "POWER_CURVE")
        .unwrap_or("power.lut");
    let lut_path = resolve_data_file(data_dir, lut_name);
    let pts = parse_lut(&lut_path)?;

    let peak_torque_nm = pts
        .iter()
        .filter(|(rpm, _)| *rpm >= idle_rpm && *rpm <= redline_rpm)
        .map(|(_, t)| *t)
        .fold(0.0f32, f32::max);
    let peak_torque_nm = if peak_torque_nm > 0.0 {
        peak_torque_nm
    } else {
        pts.iter().map(|(_, t)| *t).fold(0.0f32, f32::max)
    };
    if peak_torque_nm <= 0.0 {
        return Err(format!("{} 中没有正扭矩值", lut_path.display()));
    }

    // pack 的 torque_curve 是在 [idle,redline] 上均匀线性采样，不含 RPM 轴
    let mut torque_curve = Vec::with_capacity(TORQUE_SAMPLES);
    for i in 0..TORQUE_SAMPLES {
        let t = i as f32 / (TORQUE_SAMPLES - 1) as f32;
        let rpm = idle_rpm + (redline_rpm - idle_rpm) * t;
        let torque = sample_lut(&pts, rpm).max(0.0);
        torque_curve.push(round_to(torque / peak_torque_nm, 6));
    }
    let max_shape = torque_curve.iter().copied().fold(0.0f32, f32::max);
    if max_shape <= 0.0 {
        return Err("重采样后扭矩曲线全为 0".into());
    }

    let traction_control = if let Some(elec) = IniFile::load_optional(&data_dir.join("electronics.ini"))? {
        let present = get_f32(&elec, "TRACTION_CONTROL", "PRESENT").unwrap_or(0.0);
        let active = get_f32(&elec, "TRACTION_CONTROL", "ACTIVE").unwrap_or(0.0);
        present >= 0.5 && active >= 0.5
    } else {
        false
    };

    Ok(EngineData {
        idle_rpm,
        redline_rpm,
        peak_torque_nm: round_to(peak_torque_nm, 3),
        torque_curve,
        traction_control,
    })
}

#[derive(Debug)]
struct DrivetrainData {
    layout: String,
    gear_ratios: Vec<f32>,
    reverse_ratio: Option<f32>,
    differential: Option<DiffOut>,
}

fn convert_drivetrain(data_dir: &Path) -> Result<DrivetrainData, String> {
    let ini = IniFile::load(&data_dir.join("drivetrain.ini"))?;
    let layout = match ini
        .get("TRACTION", "TYPE")
        .unwrap_or("RWD")
        .trim()
        .to_ascii_uppercase()
        .as_str()
    {
        "FWD" | "FRONT" => "fwd",
        "AWD" | "ALL" => "awd",
        _ => "rwd",
    }
    .to_string();

    let final_drive = get_f32(&ini, "GEARS", "FINAL")
        .or_else(|| get_f32(&ini, "DRIVETRAIN", "FINAL"))
        .unwrap_or(1.0);
    if final_drive <= 0.0 {
        return Err("drivetrain.ini 的 FINAL 必须为正数".into());
    }
    let count = get_f32(&ini, "GEARS", "COUNT")
        .map(|v| v.round() as usize)
        .unwrap_or_else(|| {
            (1..=20)
                .take_while(|i| ini.get("GEARS", &format!("GEAR_{i}")).is_some())
                .count()
        });
    let mut gear_ratios = Vec::new();
    for i in 1..=count.max(1) {
        if let Some(g) = get_f32(&ini, "GEARS", &format!("GEAR_{i}")) {
            if g > 0.0 {
                gear_ratios.push(round_to(g.abs() * final_drive, 5));
            }
        }
    }
    if gear_ratios.is_empty() {
        return Err("drivetrain.ini 中没有找到 GEAR_1..GEAR_COUNT".into());
    }
    let reverse_ratio = get_f32(&ini, "GEARS", "GEAR_R")
        .map(|g| round_to(g.abs() * final_drive, 5))
        .filter(|v| *v > 0.0);

    let power = get_f32(&ini, "DIFFERENTIAL", "POWER");
    let coast = get_f32(&ini, "DIFFERENTIAL", "COAST");
    let preload = get_f32(&ini, "DIFFERENTIAL", "PRELOAD");
    let differential = match (power, coast, preload) {
        (None, None, None) => None,
        (Some(p), _, Some(pre)) if p > 0.0 || pre > 0.0 => Some(DiffOut {
            kind: "lsd".to_string(),
            lock_ratio: Some(round_to(p.clamp(0.0, 1.0), 4)),
            preload_nm: Some(round_to(pre.max(0.0).min(5000.0), 3)),
            front_bias: None,
        }),
        (Some(c), _, Some(pre)) if c > 0.0 || pre > 0.0 => Some(DiffOut {
            kind: "lsd".to_string(),
            lock_ratio: Some(round_to(c.clamp(0.0, 1.0), 4)),
            preload_nm: Some(round_to(pre.max(0.0).min(5000.0), 3)),
            front_bias: None,
        }),
        _ => Some(DiffOut {
            kind: "open".to_string(),
            lock_ratio: None,
            preload_nm: None,
            front_bias: None,
        }),
    };

    Ok(DrivetrainData {
        layout,
        gear_ratios,
        reverse_ratio,
        differential,
    })
}

#[derive(Debug)]
struct AxleData {
    topology: String,
    spring_kind: String,
    spring_n_per_m: Option<f32>,
    damper_critical_ratio: Option<f32>,
    arb_n_per_m: Option<f32>,
    bump_travel_m: Option<f32>,
    droop_travel_m: Option<f32>,
    tire_deflection_m: Option<f32>,
    suspension_tier: Option<String>,
    hardpoint: Option<HardpointOut>,
}

fn topology_from_ac(kind: Option<&str>) -> (String, Option<String>) {
    let raw = kind.unwrap_or("DWB").trim().to_ascii_uppercase();
    let mapped = match raw.as_str() {
        "DWB" | "SLA" | "DOUBLE_WISHBONE" | "WISHBONE" => ("double_wishbone", None),
        "STRUT" | "MACPHERSON" | "MAC_PHERSON" => ("macpherson", None),
        "MULTILINK" | "MULTI_LINK" | "ML" => ("multi_link", None),
        "TORSION" | "TORSION_BEAM" | "TWISTBEAM" => ("torsion_beam", None),
        "RIGID" | "SOLID" | "SOLID_AXLE" | "AXLE" => ("solid_axle", None),
        _ => (
            "double_wishbone",
            Some(format!("{raw} 未识别，回退为 double_wishbone")),
        ),
    };
    let (name, warn) = mapped;
    (name.to_string(), warn)
}

/// AC 悬挂硬点以轮心为原点：x 朝车身内侧为正、y 向上、z 向前，且只定义左侧；
/// RD3 硬点表是右轮设计位：`+X` 向右/外侧，轮心在 `[half_track, 0, 0]`。
/// 因此内侧偏移 `x` 映射为 `half_track - x`，y/z 保持不变。
fn ac_wheel_local_to_rd3_right(half_track: f32, p: [f32; 3]) -> [f32; 3] {
    [
        round_to(half_track - p[0], 5),
        round_to(p[1], 5),
        round_to(p[2], 5),
    ]
}

/// 解析 AC 双叉臂硬点。AC 只给叉臂/转向点，没有独立减振器或推杆摇臂安装坐标；
/// 缺键时返回 `None`，由调用方回退到 linearized，而不是猜一套不完整几何。
fn build_dwb_hardpoint(
    ini: &IniFile,
    section: &str,
    half_track: f32,
    tire_radius: f32,
) -> Option<HardpointOut> {
    let get = |key: &str| get_vec3(ini, section, key);
    let (
        ac_upper_chassis_front,
        ac_upper_chassis_rear,
        ac_lower_chassis_front,
        ac_lower_chassis_rear,
        ac_upper_ball_joint,
        ac_lower_ball_joint,
        ac_tie_rod_inner,
        ac_tie_rod_outer,
    ) = match (
        get("WBCAR_TOP_FRONT"),
        get("WBCAR_TOP_REAR"),
        get("WBCAR_BOTTOM_FRONT"),
        get("WBCAR_BOTTOM_REAR"),
        get("WBTYRE_TOP"),
        get("WBTYRE_BOTTOM"),
        get("WBCAR_STEER"),
        get("WBTYRE_STEER"),
    ) {
        (Some(a), Some(b), Some(c), Some(d), Some(e), Some(f), Some(g), Some(h)) => {
            (a, b, c, d, e, f, g, h)
        }
        _ => return None,
    };

    let map = |p: [f32; 3]| ac_wheel_local_to_rd3_right(half_track, p);
    let lower_chassis_front = map(ac_lower_chassis_front);
    let lower_chassis_rear = map(ac_lower_chassis_rear);
    let lower_ball_joint = map(ac_lower_ball_joint);
    let upper_chassis_front = map(ac_upper_chassis_front);
    let upper_chassis_rear = map(ac_upper_chassis_rear);
    let upper_ball_joint = map(ac_upper_ball_joint);
    let tie_rod_inner = map(ac_tie_rod_inner);
    let tie_rod_outer = map(ac_tie_rod_outer);

    // RD3 的 DWB 运动学假定减振器下支点固定在下摆臂上。AC 没有单独的减振器/摇臂点，
    // 下点取外侧下叉臂球头/推杆端；上点取上叉臂两个车身侧支点的中点，作为底盘/摇臂
    // 等效安装点。这是从现有叉臂几何推导的估计值，不是 AC 原厂减振器安装坐标。
    let damper_lower = lower_ball_joint;
    let damper_chassis = [
        round_to((upper_chassis_front[0] + upper_chassis_rear[0]) * 0.5, 5),
        round_to((upper_chassis_front[1] + upper_chassis_rear[1]) * 0.5, 5),
        round_to((upper_chassis_front[2] + upper_chassis_rear[2]) * 0.5, 5),
    ];

    Some(HardpointOut {
        kind: "double_wishbone".to_string(),
        wheel_center: [round_to(half_track, 5), 0.0, 0.0],
        tire_radius: round_to(tire_radius, 5),
        lower_chassis_front,
        lower_chassis_rear,
        lower_ball_joint,
        upper_chassis_front,
        upper_chassis_rear,
        upper_ball_joint,
        tie_rod_inner,
        tie_rod_outer,
        damper_chassis,
        damper_lower,
    })
}

fn convert_suspension(
    data_dir: &Path,
    mass_kg: f32,
    wheelbase_m: f32,
    front_bias: f32,
    tyre_front: &TyreData,
    tyre_rear: &TyreData,
) -> Result<(AxleData, AxleData), String> {
    let ini = IniFile::load(&data_dir.join("suspensions.ini"))?;
    let mut warnings = Vec::new();
    let mut convert = |section: &str, is_front: bool, tyre: &TyreData| -> Result<AxleData, String> {
        let spring = get_f32(&ini, section, "SPRING_RATE");
        let progressive = get_f32(&ini, section, "PROGRESSIVE_SPRING_RATE").unwrap_or(0.0);
        let spring_kind = if progressive > 0.0 {
            "progressive"
        } else {
            "linear"
        };
        let (topology, warn) = topology_from_ac(ini.get(section, "TYPE"));
        if let Some(w) = warn {
            warnings.push(format!("{section}: {w}"));
        }
        let arb = get_f32(&ini, "ARB", if is_front { "FRONT" } else { "REAR" });
        let bump = get_f32(&ini, section, "BUMPSTOP_UP");
        let droop = get_f32(&ini, section, "BUMPSTOP_DN");

        let damper_critical_ratio = if let Some(k) = spring {
            let damping = match (
                get_f32(&ini, section, "DAMP_BUMP"),
                get_f32(&ini, section, "DAMP_REBOUND"),
            ) {
                (Some(b), Some(r)) => Some((b + r) * 0.5),
                (Some(b), None) => Some(b),
                (None, Some(r)) => Some(r),
                _ => None,
            };
            damping.and_then(|c_avg| {
                let corner_fraction = if is_front { front_bias } else { 1.0 - front_bias };
                let corner_total = mass_kg * 0.5 * corner_fraction;
                let corner_sprung = corner_total * SPRUNG_FRACTION;
                let c_crit = 2.0 * (corner_sprung * k.max(1.0)).sqrt();
                if c_crit.is_finite() && c_crit > 0.0 {
                    Some(round_to((c_avg / c_crit).clamp(0.05, 1.5), 4))
                } else {
                    None
                }
            })
        } else {
            None
        };

        let tire_deflection_m = tyre.vertical_rate.and_then(|rate| {
            if rate <= 0.0 {
                return None;
            }
            let corner_fraction = if is_front { front_bias } else { 1.0 - front_bias };
            let corner_total = mass_kg * 0.5 * corner_fraction;
            let deflection = corner_total * GRAVITY / rate;
            if deflection.is_finite() {
                Some(round_to(deflection.clamp(0.001, 0.2), 5))
            } else {
                None
            }
        });

        let track = get_f32(&ini, section, "TRACK")
            .ok_or_else(|| format!("suspensions.ini [{section}] 缺少 TRACK"))?;
        if track <= 0.0 {
            return Err(format!("suspensions.ini [{section}] TRACK 必须为正数"));
        }
        let half_track = track * 0.5;
        let tire_radius = tyre
            .radius
            .or_else(|| if is_front { None } else { tyre_front.radius })
            .ok_or_else(|| format!("suspensions.ini [{section}] 缺少轮胎 RADIUS"))?;

        let mut suspension_tier = None;
        let mut hardpoint = None;
        if topology == "double_wishbone" {
            match build_dwb_hardpoint(&ini, section, half_track, tire_radius) {
                Some(hp) => {
                    suspension_tier = Some("hardpoint".to_string());
                    hardpoint = Some(hp);
                }
                None => warnings.push(format!(
                    "{section}: DWB 硬点键不完整，保留 linearized 悬挂层级"
                )),
            }
        }

        let _ = wheelbase_m;
        Ok(AxleData {
            topology,
            spring_kind: spring_kind.to_string(),
            spring_n_per_m: spring.map(|v| round_to(v, 2)),
            damper_critical_ratio,
            arb_n_per_m: arb.map(|v| round_to(v, 2)),
            bump_travel_m: bump.filter(|v| *v > 0.0).map(|v| round_to(v.clamp(0.0, 0.5), 4)),
            droop_travel_m: droop.filter(|v| *v > 0.0).map(|v| round_to(v.clamp(0.0, 0.5), 4)),
            tire_deflection_m,
            suspension_tier,
            hardpoint,
        })
    };

    let front = convert("FRONT", true, tyre_front)?;
    let rear = convert("REAR", false, tyre_rear)?;
    for w in &warnings {
        eprintln!("警告: {w}");
    }
    Ok((front, rear))
}

// ---------------------------------------------------------------------------
// 输出结构（对应 pack.rs 的 car.toml 字段）
// ---------------------------------------------------------------------------

#[derive(Serialize)]
struct PackOut {
    schema_version: u32,
    id: String,
    name: String,
    description: String,
    cars: Vec<EntryOut>,
}

#[derive(Debug, Clone, Serialize)]
struct EntryOut {
    id: String,
}

#[derive(Serialize)]
struct CarOut {
    #[serde(skip_serializing_if = "Option::is_none")]
    name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    class: Option<String>,
    mass_kg: f32,
    wheelbase_m: f32,
    axle_front_z_m: f32,
    axle_rear_z_m: f32,
    half_track_front_m: f32,
    half_track_rear_m: f32,
    wheel_radius_front_m: f32,
    wheel_radius_rear_m: f32,
    wheel_width_front_m: f32,
    wheel_width_rear_m: f32,
    cog_height_m: f32,
    cg_z_m: f32,
    body_origin_height_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    body_dims_m: Option<[f32; 3]>,
    tire_shoulder_radius_front_m: Option<f32>,
    tire_shoulder_radius_rear_m: Option<f32>,
    steering: SteeringOut,
    alignment: AlignmentOut,
    drivetrain: DrivetrainOut,
    engine: EngineOut,
    aero: AeroOut,
    suspension: SuspensionOut,
    tire: TireOut,
}

#[derive(Serialize)]
struct SteeringOut {
    #[serde(skip_serializing_if = "Option::is_none")]
    max_steer_deg: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ackermann_factor: Option<f32>,
}

#[derive(Serialize)]
struct AlignmentOut {
    #[serde(skip_serializing_if = "Option::is_none")]
    camber_front_deg: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    camber_rear_deg: Option<f32>,
}

#[derive(Serialize)]
struct DrivetrainOut {
    layout: String,
    gear_ratios: Vec<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    reverse_ratio: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    differential: Option<DiffOut>,
    #[serde(skip_serializing_if = "Option::is_none")]
    center_differential: Option<DiffOut>,
}

#[derive(Debug, Serialize)]
struct DiffOut {
    kind: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    lock_ratio: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    preload_nm: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    front_bias: Option<f32>,
}

#[derive(Serialize)]
struct EngineOut {
    idle_rpm: f32,
    redline_rpm: f32,
    peak_torque_nm: f32,
    torque_curve: Vec<f32>,
    traction_control: bool,
}

#[derive(Serialize)]
struct AeroOut {
    drag_area_m2: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    downforce_front_n: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    downforce_rear_n: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    downforce_max_n: Option<f32>,
}

#[derive(Serialize)]
struct SuspensionOut {
    front: AxleOut,
    rear: AxleOut,
}

#[derive(Serialize)]
struct AxleOut {
    topology: String,
    spring_kind: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    spring_n_per_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    damper_critical_ratio: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    arb_n_per_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    bump_travel_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    droop_travel_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    tire_deflection_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    suspension_tier: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    hardpoint: Option<HardpointOut>,
}

#[derive(Debug, Clone, Serialize)]
struct HardpointOut {
    kind: String,
    wheel_center: [f32; 3],
    tire_radius: f32,
    lower_chassis_front: [f32; 3],
    lower_chassis_rear: [f32; 3],
    lower_ball_joint: [f32; 3],
    upper_chassis_front: [f32; 3],
    upper_chassis_rear: [f32; 3],
    upper_ball_joint: [f32; 3],
    tie_rod_inner: [f32; 3],
    tie_rod_outer: [f32; 3],
    damper_chassis: [f32; 3],
    damper_lower: [f32; 3],
}

#[derive(Serialize)]
struct TireOut {
    class: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    mu_peak: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    width_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    aspect_ratio: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    relaxation_length_long_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    relaxation_length_lat_m: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    lat_mu_scale: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    spec_note: Option<String>,
}

impl From<AxleData> for AxleOut {
    fn from(a: AxleData) -> Self {
        Self {
            topology: a.topology,
            spring_kind: a.spring_kind,
            spring_n_per_m: a.spring_n_per_m,
            damper_critical_ratio: a.damper_critical_ratio,
            arb_n_per_m: a.arb_n_per_m,
            bump_travel_m: a.bump_travel_m,
            droop_travel_m: a.droop_travel_m,
            tire_deflection_m: a.tire_deflection_m,
            suspension_tier: a.suspension_tier,
            hardpoint: a.hardpoint,
        }
    }
}

// ---------------------------------------------------------------------------
// UI JSON（仅用于显示名/兜底）
// ---------------------------------------------------------------------------

#[derive(Debug, Deserialize)]
struct UiCar {
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    brand: Option<String>,
}

fn load_ui(car_dir: &Path) -> Option<UiCar> {
    let text = fs::read_to_string(car_dir.join("ui").join("ui_car.json")).ok()?;
    serde_json::from_str::<UiCar>(&text).ok()
}

fn sanitize_id(raw: &str) -> String {
    let mut out = String::new();
    for c in raw.chars() {
        if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
            out.push(c.to_ascii_lowercase());
        } else {
            out.push('_');
        }
    }
    while out.starts_with('_') {
        out.remove(0);
    }
    while out.ends_with('_') {
        out.pop();
    }
    out
}

fn find_kn5(car_dir: &Path) -> Result<Option<PathBuf>, String> {
    fn visit(dir: &Path, depth: u32, best: &mut Option<(u64, PathBuf)>) -> Result<(), String> {
        if depth > 2 {
            return Ok(());
        }
        for entry in
            fs::read_dir(dir).map_err(|e| format!("读取目录 {} 失败: {e}", dir.display()))?
        {
            let entry = entry.map_err(|e| format!("遍历 {} 失败: {e}", dir.display()))?;
            let path = entry.path();
            let file_type = entry
                .file_type()
                .map_err(|e| format!("读取 {} 类型失败: {e}", path.display()))?;
            if file_type.is_dir() {
                visit(&path, depth + 1, best)?;
                continue;
            }
            if !file_type.is_file() {
                continue;
            }
            let is_kn5 = path
                .extension()
                .and_then(|ext| ext.to_str())
                .map(|ext| ext.eq_ignore_ascii_case("kn5"))
                .unwrap_or(false);
            if !is_kn5 {
                continue;
            }
            let lower_name = path
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            if lower_name.contains("collider") {
                continue;
            }
            let len = entry
                .metadata()
                .map_err(|e| format!("读取 {} 元数据失败: {e}", path.display()))?
                .len();
            if best.as_ref().map(|(best_len, _)| len > *best_len).unwrap_or(true) {
                *best = Some((len, path));
            }
        }
        Ok(())
    }

    let mut best = None;
    visit(car_dir, 0, &mut best)?;
    Ok(best.map(|(_, path)| path))
}

fn resolve_kn5_to_gltf(cli: &Cli) -> PathBuf {
    if let Some(path) = &cli.kn5_to_gltf {
        return path.clone();
    }
    if let Ok(path) = env::var("KN5_TO_GLTF") {
        if !path.trim().is_empty() {
            return PathBuf::from(path);
        }
    }
    PathBuf::from("kn5-to-gltf")
}

fn glb_node_names(path: &Path) -> Result<Vec<String>, String> {
    let data = fs::read(path).map_err(|e| format!("读取 {} 失败: {e}", path.display()))?;
    if data.len() < 20 || &data[0..4] != b"glTF" {
        return Err(format!("{} 不是有效的 GLB 文件", path.display()));
    }
    let version = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
    if version != 2 {
        return Err(format!("{} 的 GLB 版本为 {version}，只支持 glTF 2.0", path.display()));
    }
    let json_len = u32::from_le_bytes([data[12], data[13], data[14], data[15]]) as usize;
    let json_type = u32::from_le_bytes([data[16], data[17], data[18], data[19]]);
    if json_type != 0x4E4F534A {
        return Err(format!("{} 的 GLB JSON chunk 无效", path.display()));
    }
    let end = 20usize
        .checked_add(json_len)
        .ok_or_else(|| format!("{} 的 GLB JSON chunk 长度溢出", path.display()))?;
    if end > data.len() {
        return Err(format!("{} 的 GLB JSON chunk 被截断", path.display()));
    }
    let json: serde_json::Value = serde_json::from_slice(&data[20..end])
        .map_err(|e| format!("解析 {} 的 GLB JSON 失败: {e}", path.display()))?;
    let mut names = Vec::new();
    if let Some(nodes) = json.get("nodes").and_then(|v| v.as_array()) {
        for node in nodes {
            if let Some(name) = node.get("name").and_then(|v| v.as_str()) {
                names.push(name.to_string());
            }
        }
    }
    Ok(names)
}

struct ModelInfo {
    glb: PathBuf,
    kn5: PathBuf,
    size_bytes: u64,
    missing_wheels: Vec<String>,
}

fn convert_model(
    kn5: &Path,
    output_car_dir: &Path,
    tool: &Path,
    skin: Option<&str>,
) -> Result<ModelInfo, String> {
    fs::create_dir_all(output_car_dir)
        .map_err(|e| format!("创建输出车辆目录 {} 失败: {e}", output_car_dir.display()))?;
    let glb = output_car_dir.join("model.glb");
    if glb.exists() {
        fs::remove_file(&glb).map_err(|e| format!("删除旧模型 {} 失败: {e}", glb.display()))?;
    }
    let mut command = Command::new(tool);
    command
        .arg(kn5)
        .arg(output_car_dir)
        .arg("--name")
        .arg("model")
        .arg("--glb");
    if let Some(skin) = skin {
        command.arg("--skin").arg(skin);
    }
    let output = command.output().map_err(|e| {
        format!(
            "无法运行 kn5-to-gltf（{}）: {e}；请安装到 PATH，或用 --kn5-to-gltf / KN5_TO_GLTF 指定路径",
            tool.display()
        )
    })?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        return Err(format!(
            "kn5-to-gltf 转换失败（{}）：{}{}",
            output.status,
            stderr.trim(),
            if stdout.trim().is_empty() {
                String::new()
            } else {
                format!("\n{}", stdout.trim())
            }
        ));
    }
    if !output.stdout.is_empty() {
        print!("{}", String::from_utf8_lossy(&output.stdout));
    }
    let meta = fs::metadata(&glb).map_err(|e| {
        format!(
            "kn5-to-gltf 返回成功，但没有生成 {}: {e}",
            glb.display()
        )
    })?;
    if meta.len() <= 20 {
        return Err(format!("生成的模型 {} 为空或过小", glb.display()));
    }
    let names = glb_node_names(&glb)?;
    let missing_wheels = ["WHEEL_LF", "WHEEL_RF", "WHEEL_LR", "WHEEL_RR"]
        .iter()
        .filter(|expected| !names.iter().any(|name| name == *expected))
        .map(|name| (*name).to_string())
        .collect::<Vec<_>>();
    Ok(ModelInfo {
        glb,
        kn5: kn5.to_path_buf(),
        size_bytes: meta.len(),
        missing_wheels,
    })
}

fn write_toml<T: Serialize>(path: &Path, value: &T) -> Result<(), String> {
    let text = toml::to_string_pretty(value)
        .map_err(|e| format!("序列化 {} 失败: {e}", path.display()))?;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("创建目录 {} 失败: {e}", parent.display()))?;
    }
    fs::write(path, text).map_err(|e| format!("写入 {} 失败: {e}", path.display()))
}

// ---------------------------------------------------------------------------
// 主转换
// ---------------------------------------------------------------------------

fn convert(cli: &Cli) -> Result<(), String> {
    let car_dir = &cli.car_dir;
    let data_dir = car_dir.join("data");
    if !data_dir.is_dir() {
        if data_dir.join("data.acd").is_file() || car_dir.join("data.acd").is_file() {
            return Err(format!(
                "{} 只有加密的 data.acd，没有明文 data/；本工具暂只支持明文 data 目录",
                car_dir.display()
            ));
        }
        return Err(format!(
            "{} 中找不到 data/ 目录（--car 应指向 AC 车辆根目录，而不是 data 目录）",
            car_dir.display()
        ));
    }

    let ui = load_ui(car_dir);
    let car_addr_id_raw = cli
        .car_id
        .clone()
        .or_else(|| {
            car_dir
                .file_name()
                .and_then(|n| n.to_str())
                .map(|s| s.to_string())
        })
        .ok_or("无法从 --car 目录名推断 car-id，请显式提供 --car-id")?;
    let car_id = sanitize_id(&car_addr_id_raw);
    if car_id.is_empty() {
        return Err(format!("无效的 car-id: {car_addr_id_raw:?}"));
    }
    let pack_id = cli
        .pack_id
        .clone()
        .unwrap_or_else(|| format!("ac_{car_id}"));
    let pack_id = sanitize_id(&pack_id);
    if pack_id.is_empty() {
        return Err("无效的 pack id".into());
    }

    let screen_name = IniFile::load(&data_dir.join("car.ini"))?;
    let ui_name = ui.as_ref().and_then(|u| u.name.clone());
    let ui_brand = ui.as_ref().and_then(|u| u.brand.clone());
    let car_name = cli.car_name.clone().or_else(|| match (ui_brand, ui_name) {
        (Some(brand), Some(name)) if !name.starts_with(&brand) => {
            Some(format!("{brand} {name}"))
        }
        (_, Some(name)) => Some(name),
        (_, None) => screen_name
            .get("INFO", "SCREEN_NAME")
            .or_else(|| screen_name.get("BASIC", "NAME"))
            .map(|s| s.to_string()),
    });
    let pack_name = cli
        .pack_name
        .clone()
        .unwrap_or_else(|| format!("AC {}", car_name.clone().unwrap_or_else(|| car_id.clone())));
    let pack_description = cli.pack_description.clone().unwrap_or_else(|| {
        let source_label = car_dir
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("AC car");
        format!(
            "由 Assetto Corsa 车辆模组 {source_label} 的明文 data/ 转换生成的 RD3 资产包。由 rd3_ac_export 生成。"
        )
    });

    let mass_kg = get_f32(&screen_name, "BASIC", "TOTALMASS")
        .or_else(|| get_f32(&screen_name, "BASIC", "MASS"))
        .ok_or("car.ini 缺少 [BASIC] TOTALMASS")?;
    if mass_kg <= 0.0 {
        return Err(format!("car.ini TOTALMASS 无效: {mass_kg}"));
    }

    let susp = IniFile::load(&data_dir.join("suspensions.ini"))?;
    let wheelbase_m = get_f32(&susp, "BASIC", "WHEELBASE")
        .ok_or("suspensions.ini 缺少 [BASIC] WHEELBASE")?;
    if wheelbase_m <= 0.0 {
        return Err(format!("suspensions.ini WHEELBASE 无效: {wheelbase_m}"));
    }
    let front_bias = get_f32(&susp, "BASIC", "CG_LOCATION")
        .unwrap_or(0.5)
        .clamp(0.2, 0.8);
    let front_track = get_f32(&susp, "FRONT", "TRACK")
        .ok_or("suspensions.ini 缺少 [FRONT] TRACK")?;
    let rear_track = get_f32(&susp, "REAR", "TRACK")
        .ok_or("suspensions.ini 缺少 [REAR] TRACK")?;
    if front_track <= 0.0 || rear_track <= 0.0 {
        return Err("suspensions.ini 的 TRACK 必须为正数".into());
    }

    let camber_front = get_f32(&susp, "FRONT", "STATIC_CAMBER").map(|v| v.clamp(-12.0, 12.0));
    let camber_rear = get_f32(&susp, "REAR", "STATIC_CAMBER").map(|v| v.clamp(-12.0, 12.0));

    let tyre_ini = IniFile::load(&data_dir.join("tyres.ini"))?;
    let tyre_front = TyreData::from_ini(&tyre_ini, "FRONT");
    let tyre_rear = TyreData::from_ini(&tyre_ini, "REAR");
    let radius_front = tyre_front.radius.ok_or("tyres.ini [FRONT] 缺少 RADIUS")?;
    let radius_rear = tyre_rear.radius.unwrap_or(radius_front);
    let width_front = tyre_front.width.ok_or("tyres.ini [FRONT] 缺少 WIDTH")?;
    let width_rear = tyre_rear.width.unwrap_or(width_front);
    if radius_front <= 0.0 || radius_rear <= 0.0 || width_front <= 0.0 || width_rear <= 0.0 {
        return Err("tyres.ini 的 RADIUS/WIDTH 必须为正数".into());
    }

    let half_track_front_m = front_track * 0.5;
    let half_track_rear_m = rear_track * 0.5;
    let axle_front_z_m = wheelbase_m * 0.5;
    let axle_rear_z_m = -wheelbase_m * 0.5;
    let cg_z_m = axle_rear_z_m + front_bias * wheelbase_m;

    let graphics_offset = get_vec3(&screen_name, "BASIC", "GRAPHICS_OFFSET");
    let cog_height_m = graphics_offset
        .and_then(|v| {
            let h = -v[1];
            if (0.15..=2.5).contains(&h) {
                Some(h)
            } else {
                None
            }
        })
        .unwrap_or_else(|| (radius_front + 0.15).clamp(0.25, 1.2));

    let body_dims_m = if let Some(colliders) = IniFile::load_optional(&data_dir.join("colliders.ini"))? {
        get_vec3(&colliders, "COLLIDER_0", "SIZE").map(|size| {
            let half_width = (size[0] * 0.5).max(0.05);
            let length = size[2].max(0.05);
            let height = (cog_height_m * 2.4 + 0.45).clamp(0.6, 2.5);
            [round_to(half_width, 4), round_to(length, 4), round_to(height, 4)]
        })
    } else {
        None
    };

    let (steer_lock, steer_ratio) = (
        get_f32(&screen_name, "CONTROLS", "STEER_LOCK"),
        get_f32(&screen_name, "CONTROLS", "STEER_RATIO"),
    );
    let max_steer_deg = match (steer_lock, steer_ratio) {
        (Some(lock), Some(ratio)) if ratio > 0.0 => Some((lock / ratio).clamp(5.0, 45.0)),
        (Some(lock), _) => Some(lock.clamp(5.0, 45.0)),
        _ => None,
    };

    let aero = convert_aero(&data_dir, wheelbase_m)?;
    let engine = convert_engine(&data_dir)?;
    let drivetrain = convert_drivetrain(&data_dir)?;
    let (front_axle, rear_axle) = convert_suspension(
        &data_dir,
        mass_kg,
        wheelbase_m,
        front_bias,
        &tyre_front,
        &tyre_rear,
    )?;

    // 轮胎：用 AC 前/后平均值构造一个中性 tire profile；缺失项交给 pack 的
    // TireClass 默认值（不盲目映射 Pacejka 的 LS_EXPY/CAMBER_GAIN）。
    let avg_opt = |a: Option<f32>, b: Option<f32>| match (a, b) {
        (Some(x), Some(y)) => Some((x + y) * 0.5),
        (Some(x), None) | (None, Some(x)) => Some(x),
        (None, None) => None,
    };
    let tire_mu = avg_opt(tyre_front.dx0, tyre_rear.dx0);
    let tire_dy = avg_opt(tyre_front.dy0, tyre_rear.dy0);
    let lat_mu_scale = match (tire_mu, tire_dy) {
        (Some(dx), Some(dy)) if dx > 0.0 => Some(round_to((dy / dx).clamp(0.2, 1.5), 4)),
        _ => None,
    };
    let tire_width = avg_opt(tyre_front.width, tyre_rear.width);
    let tire_aspect = match (
        avg_opt(tyre_front.radius, tyre_rear.radius),
        avg_opt(tyre_front.rim_radius, tyre_rear.rim_radius),
        tire_width,
    ) {
        (Some(radius), Some(rim), Some(width)) if width > 0.0 => {
            let aspect = (radius - rim) / width;
            if (0.1..=1.2).contains(&aspect) {
                Some(round_to(aspect, 4))
            } else {
                None
            }
        }
        _ => None,
    };
    let relaxation = avg_opt(tyre_front.relaxation_length, tyre_rear.relaxation_length)
        .map(|v| round_to(v.clamp(0.0, 1.5), 4));
    let compound_lower = tyre_front
        .name
        .clone()
        .unwrap_or_default()
        .to_ascii_lowercase();
    let tire_class = if compound_lower.contains("semi") {
        "semi_slick"
    } else if compound_lower.contains("slick") {
        "slick"
    } else if compound_lower.contains("rally") {
        "rally"
    } else if compound_lower.contains("offroad") || compound_lower.contains("off-road") {
        "offroad"
    } else if compound_lower.contains("street") || compound_lower.contains("performance") {
        "performance_street"
    } else {
        "slick"
    }
    .to_string();

    let tire_note = match (&tyre_front.name, width_front, radius_front, tyre_front.rim_radius) {
        (Some(name), w, r, Some(rim)) => Some(format!(
            "AC {name}; width {:.0} mm, radius {:.3} m, rim radius {:.3} m; DY0/DX0 from tyres.ini",
            w * 1000.0,
            r,
            rim
        )),
        _ => Some("Converted from Assetto Corsa tyres.ini".to_string()),
    };

    let car = CarOut {
        name: car_name.clone(),
        class: cli.class.clone(),
        mass_kg: round_to(mass_kg, 2),
        wheelbase_m: round_to(wheelbase_m, 4),
        axle_front_z_m: round_to(axle_front_z_m, 4),
        axle_rear_z_m: round_to(axle_rear_z_m, 4),
        half_track_front_m: round_to(half_track_front_m, 4),
        half_track_rear_m: round_to(half_track_rear_m, 4),
        wheel_radius_front_m: round_to(radius_front, 4),
        wheel_radius_rear_m: round_to(radius_rear, 4),
        wheel_width_front_m: round_to(width_front, 4),
        wheel_width_rear_m: round_to(width_rear, 4),
        cog_height_m: round_to(cog_height_m, 4),
        cg_z_m: round_to(cg_z_m, 5),
        body_origin_height_m: Some(round_to((cog_height_m - 0.30).max(0.0), 4)),
        body_dims_m,
        tire_shoulder_radius_front_m: Some(0.0),
        tire_shoulder_radius_rear_m: Some(0.0),
        steering: SteeringOut {
            max_steer_deg: max_steer_deg.map(|v| round_to(v, 3)),
            ackermann_factor: None,
        },
        alignment: AlignmentOut {
            camber_front_deg: camber_front,
            camber_rear_deg: camber_rear,
        },
        drivetrain: DrivetrainOut {
            layout: drivetrain.layout,
            gear_ratios: drivetrain.gear_ratios,
            reverse_ratio: drivetrain.reverse_ratio,
            differential: drivetrain.differential,
            center_differential: None,
        },
        engine: EngineOut {
            idle_rpm: round_to(engine.idle_rpm, 2),
            redline_rpm: round_to(engine.redline_rpm, 2),
            peak_torque_nm: engine.peak_torque_nm,
            torque_curve: engine.torque_curve,
            traction_control: engine.traction_control,
        },
        aero: AeroOut {
            drag_area_m2: aero.drag_area_m2,
            downforce_front_n: aero.downforce_front_n,
            downforce_rear_n: aero.downforce_rear_n,
            downforce_max_n: aero.downforce_max_n,
        },
        suspension: SuspensionOut {
            front: front_axle.into(),
            rear: rear_axle.into(),
        },
        tire: TireOut {
            class: tire_class,
            mu_peak: tire_mu.map(|v| round_to(v.clamp(0.1, 3.0), 4)),
            width_m: tire_width.map(|v| round_to(v.clamp(0.05, 2.0), 4)),
            aspect_ratio: tire_aspect,
            relaxation_length_long_m: relaxation,
            relaxation_length_lat_m: relaxation,
            lat_mu_scale,
            spec_note: tire_note,
        },
    };

    let out_dir = &cli.out_dir;
    fs::create_dir_all(out_dir.join("cars").join(&car_id))
        .map_err(|e| format!("创建输出车辆目录失败: {e}"))?;
    let car_output_dir = out_dir.join("cars").join(&car_id);
    let car_path = car_output_dir.join("car.toml");
    write_toml(&car_path, &car)?;

    let model_info = if cli.no_model {
        let stale = car_output_dir.join("model.glb");
        if stale.is_file() {
            fs::remove_file(&stale)
                .map_err(|e| format!("删除旧模型 {} 失败: {e}", stale.display()))?;
        }
        None
    } else {
        let kn5 = match &cli.model {
            Some(path) => {
                if !path.is_file() {
                    return Err(format!("--model 不是文件: {}", path.display()));
                }
                path.clone()
            }
            None => find_kn5(car_dir)?.ok_or_else(|| {
                format!(
                    "{} 中找不到可转换的 .kn5 模型；如只需物理数据请加 --no-model",
                    car_dir.display()
                )
            })?,
        };
        let tool = resolve_kn5_to_gltf(cli);
        let info = convert_model(&kn5, &car_output_dir, &tool, cli.skin.as_deref())?;
        if !info.missing_wheels.is_empty() {
            eprintln!(
                "警告: model.glb 缺少标准轮节点 {}（模型仍会写入，但轮组动画需要对应节点）",
                info.missing_wheels.join(", ")
            );
        }
        Some(info)
    };

    let pack = PackOut {
        schema_version: 1,
        id: pack_id.clone(),
        name: pack_name.clone(),
        description: pack_description.clone(),
        cars: vec![EntryOut { id: car_id.clone() }],
    };
    write_toml(&out_dir.join("pack.toml"), &pack)?;

    let mut readme = String::new();
    readme.push_str(&format!("# {pack_name}\n\n"));
    readme.push_str(&format!("{pack_description}\n\n"));
    readme.push_str("## 内容\n\n");
    readme.push_str(&format!("- 车辆：`{car_id}`"));
    if let Some(name) = &car_name {
        readme.push_str(&format!("（{name}）"));
    }
    readme.push_str("\n");
    if let Some(info) = &model_info {
        readme.push_str(&format!(
            "- 视觉模型：`{}`（{:.1} MB，由 `kn5-to-gltf` 从 `{}` 转换）\n",
            info.glb
                .strip_prefix(out_dir)
                .unwrap_or(&info.glb)
                .display(),
            info.size_bytes as f64 / (1024.0 * 1024.0),
            info.kn5.display()
        ));
    }
    readme.push_str("\n## 转换说明\n\n");
    readme.push_str("- 由 `rd3_ac_export` 从 Assetto Corsa 明文 `data/` 生成。\n");
    if model_info.is_some() {
        readme.push_str("- 视觉模型：由 `kn5-to-gltf` 将 KN5 转为带内嵌贴图的 `model.glb`；可用 `--skin` 选择车漆，`--no-model` 跳过模型。\n");
    } else {
        readme.push_str("- 视觉模型：本次使用 `--no-model` 跳过，仅包含物理数据。\n");
    }
    readme.push_str("- 引擎扭矩来自 `power.lut`（按 idle..limiter 均匀重采样成 pack 的 `torque_curve`）。\n");
    readme.push_str("- 气动由 `aero.ini` 各翼面的 `CHORD/SPAN/ANGLE` 与 AOA CL/CD LUT 在 80 m/s 参考速度换算；前后分配按翼面 Z 位置与轴距的杠杆比。\n");
    readme.push_str("- 悬挂：AC SPRING_RATE 作为轮心等效刚度；阻尼比由 DAMP_BUMP/DAMP_REBOUND 平均值与静载簧上质量估算；ARB 取 `[ARB]`；行程取 `BUMPSTOP_UP/DN`。未使用 AC 硬点，pack 侧为 linearized 双叉臂。\n");
    readme.push_str("- 轮胎：`TYRES.INI` 的 WIDTH/RADIUS/RIM_RADIUS、RELAXATION_LENGTH、DX0/DY0 映射；AC Pacejka 其它参数未直接套用，交还给 pack 的 tire class 标定。\n");
    readme.push_str("- 未移植：AC 的 TOE/CAMBER 曲线、bump steer/roll center/硬点几何、COAST 差速锁止、燃油系统、刹车热模型等。\n");
    let readme_path = out_dir.join("README.md");
    fs::write(&readme_path, readme).map_err(|e| format!("写入 {} 失败: {e}", readme_path.display()))?;

    // 立刻用标准包加载器校验
    let pack_root = PackRoot::open(out_dir).map_err(|e| format!("生成的 pack 校验失败: {e}"))?;
    let _vehicle = pack_root
        .car(&car_id)
        .map_err(|e| format!("生成的车辆 {car_id} 加载失败: {e}"))?;

    println!("已生成资产包 {}", out_dir.display());
    println!("  pack id: {pack_id}");
    println!("  car id:  {car_id}");
    println!("  car:     {}", car_path.display());
    if let Some(info) = &model_info {
        println!("  model:   {} ({})", info.glb.display(), info.size_bytes);
    } else {
        println!("  model:   （已跳过，--no-model）");
    }
    println!("  PackRoot::open + car 加载校验通过");
    Ok(())
}

fn main() {
    let cli = match parse_args() {
        Ok(cli) => cli,
        Err(err) => {
            eprintln!("错误: {err}\n");
            print_usage();
            std::process::exit(2);
        }
    };
    if let Err(err) = convert(&cli) {
        eprintln!("转换失败: {err}");
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ini_parses_sections_and_values() {
        let ini = IniFile::parse("\u{feff}[BASIC]\nTOTALMASS = 318 ; kg\r\n[FRONT]\nTRACK=1.200\n");
        assert_eq!(ini.get("basic", "totalmass"), Some("318"));
        assert_eq!(get_f32(&ini, "FRONT", "TRACK"), Some(1.2));
        assert!(ini.get("MISSING", "X").is_none());
    }

    #[test]
    fn lut_interpolates_and_clamps() {
        let pts = vec![(-5.0, 0.45), (0.0, 0.68), (4.0, 0.86)];
        assert!((sample_lut(&pts, 2.0) - 0.77).abs() < 1e-6);
        assert_eq!(sample_lut(&pts, -100.0), 0.45);
        assert_eq!(sample_lut(&pts, 100.0), 0.86);
    }

    #[test]
    fn id_sanitize() {
        assert_eq!(sanitize_id("ER_Domaltazor"), "er_domaltazor");
        assert_eq!(sanitize_id("../a b"), "a_b");
    }
}
