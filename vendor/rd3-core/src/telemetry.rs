//! 遥测：定步长采样 → CSV。
//!
//! 存在的唯一理由是**标定**：没有它，任何“拟真”都是感觉。
//! 因此格式刻意固定小数位、无时间戳、无 locale 依赖，同一输入跑两次必须逐字节相同。

use std::io::Write;
use std::path::Path;

use crate::sim::VehicleState;

#[derive(Debug, Clone, Default)]
pub struct Telemetry {
    rows: Vec<Row>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Row {
    pub t: f64,
    pub position: [f32; 3],
    pub yaw: f32,
    pub speed_kmh: f32,
    pub forward_mps: f32,
    pub yaw_rate: f32,
    pub gear: i8,
    pub rpm: f32,
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub wheels: [WheelRow; 4],
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelRow {
    pub contact: bool,
    pub surface: u8,
    pub load_n: f32,
    pub slip_ratio: f32,
    pub slip_angle: f32,
    pub compression_m: f32,
    /// 胎面温度（°C）。
    pub tire_temp_c: f32,
    /// 刹车盘温度（°C）。
    pub brake_temp_c: f32,
}

pub const HEADER: &str = "t,x,y,z,yaw,speed_kmh,forward_mps,yaw_rate,gear,rpm,throttle,brake,steer,\
w0_contact,w0_surface,w0_load_n,w0_slip_ratio,w0_slip_angle,w0_comp,w0_tire_temp_c,w0_brake_temp_c,\
w1_contact,w1_surface,w1_load_n,w1_slip_ratio,w1_slip_angle,w1_comp,w1_tire_temp_c,w1_brake_temp_c,\
w2_contact,w2_surface,w2_load_n,w2_slip_ratio,w2_slip_angle,w2_comp,w2_tire_temp_c,w2_brake_temp_c,\
w3_contact,w3_surface,w3_load_n,w3_slip_ratio,w3_slip_angle,w3_comp,w3_tire_temp_c,w3_brake_temp_c";

impl Telemetry {
    pub fn new() -> Self {
        Self { rows: Vec::new() }
    }

    pub fn with_capacity(cap: usize) -> Self {
        Self {
            rows: Vec::with_capacity(cap),
        }
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    pub fn rows(&self) -> &[Row] {
        &self.rows
    }

    pub fn clear(&mut self) {
        self.rows.clear();
    }

    pub fn sample(&mut self, t: f64, state: &VehicleState) {
        let (_, yaw, _) = state.rotation.to_euler(glam::EulerRot::YXZ);
        let mut wheels = [WheelRow::default(); 4];
        for (i, w) in state.wheels.iter().enumerate() {
            wheels[i] = WheelRow {
                contact: w.contact,
                surface: w.surface,
                load_n: w.load_n,
                slip_ratio: w.slip_ratio,
                slip_angle: w.slip_angle,
                compression_m: w.compression_m,
                tire_temp_c: w.tire_temp_c,
                brake_temp_c: w.brake_temp_c,
            };
        }
        self.rows.push(Row {
            t,
            position: state.position.to_array(),
            yaw,
            speed_kmh: state.speed_mps * 3.6,
            forward_mps: state.forward_speed_mps,
            yaw_rate: state.yaw_rate,
            gear: state.gear,
            rpm: state.rpm,
            throttle: state.throttle,
            brake: state.brake,
            steer: state.steer,
            wheels,
        });
    }

    pub fn to_csv(&self) -> String {
        let mut out = String::with_capacity(HEADER.len() + self.rows.len() * 220);
        out.push_str(HEADER);
        out.push('\n');
        for r in &self.rows {
            out.push_str(&format!(
                "{:.6},{:.4},{:.4},{:.4},{:.5},{:.3},{:.4},{:.5},{},{:.1},{:.3},{:.3},{:.4}",
                r.t,
                r.position[0],
                r.position[1],
                r.position[2],
                r.yaw,
                r.speed_kmh,
                r.forward_mps,
                r.yaw_rate,
                r.gear,
                r.rpm,
                r.throttle,
                r.brake,
                r.steer
            ));
            for w in &r.wheels {
                out.push_str(&format!(
                    ",{},{},{:.1},{:.4},{:.5},{:.5},{:.1},{:.1}",
                    u8::from(w.contact),
                    w.surface,
                    w.load_n,
                    w.slip_ratio,
                    w.slip_angle,
                    w.compression_m,
                    w.tire_temp_c,
                    w.brake_temp_c
                ));
            }
            out.push('\n');
        }
        out
    }

    pub fn write_csv(&self, path: impl AsRef<Path>) -> std::io::Result<()> {
        let mut f = std::fs::File::create(path)?;
        f.write_all(self.to_csv().as_bytes())
    }
}
