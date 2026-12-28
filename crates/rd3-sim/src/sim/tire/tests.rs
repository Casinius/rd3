use super::*;
use crate::tire_profile::{TireClass, TireProvenance, TireSource};

#[path = "transport_tests.rs"]
mod transport;
#[path = "validation.rs"]
mod validation;

const FZ: f32 = 3500.0;

fn profile_for_class(class: TireClass) -> crate::tire_profile::TireProfile {
    use TireClass::*;
    let (radius_m, width_m, aspect_ratio, note) = match class {
        Slick => (0.3352, 0.240, 0.55, "slick"),
        SemiSlick => (0.3057, 0.205, 0.50, "semi-slick"),
        PerformanceStreet => (0.34, 0.225, 0.45, "performance street"),
        Street => (0.29545, 0.205, 0.45, "street"),
        Rally => (0.36675, 0.235, 0.75, "rally"),
        OffRoad => (0.37545, 0.265, 0.65, "off-road"),
        Small => (0.25, 0.18, 0.55, "small"),
    };
    crate::sim::synthetic_tire_profile(
        class,
        radius_m,
        width_m,
        aspect_ratio,
        TireProvenance {
            geometry: TireSource::Measured,
            class: TireSource::Class,
            shape: TireSource::Class,
        },
        note,
    )
}

fn tire(class: TireClass) -> BrushTire {
    BrushTire::new(profile_for_class(class), FZ)
}

fn input(v_long: f32, v_lat: f32, wheel_surface_speed: f32, fz: f32) -> TireInput {
    TireInput {
        v_long,
        v_lat,
        wheel_surface_speed,
        fz,
        surface_mu_scale: 1.0,
        camber_rad: 0.0,
    }
}

#[test]
fn load_sensitivity_reduces_mu() {
    let t = tire(TireClass::Slick);
    let mu1 = t.mu_for_load(3500.0);
    let mu2 = t.mu_for_load(7000.0);
    assert!(mu2 < mu1, "载荷翻倍后 μ 应下降: {mu1} → {mu2}");
    assert!(mu2 > mu1 * 0.8, "下降不应过头: {mu2}");
}

#[test]
fn nominal_stiffness_calibration() {
    use TireClass::*;
    // 一期合成轮胎在 3500 N 的单位面积参考刚度（N/m³），不是 SLS 瞬时刚度。
    for (class, x, y) in [
        (Slick, 25_596_940., 23_442_878.),
        (SemiSlick, 26_637_644., 24_033_014.),
        (PerformanceStreet, 13_638_248., 12_068_108.),
        (Street, 14_738_848., 12_818_253.),
        (Rally, 5_422_665., 4_573_478.),
        (OffRoad, 3_957_052., 3_592_301.),
        (Small, 35_832_412., 31_928_888.),
    ] {
        let t = tire(class);
        let reference = rubber::reference_stiffness(&t.profile, FZ, t.contact_half_length_m);
        assert!((reference - glam::DVec2::new(x, y)).abs().max_element() < 1.0);
        let expected = sls::Material::calibrated(
            reference,
            t.contact_half_length_m.into(),
            sls::RHO,
            sls::TAU_S,
        );
        assert_eq!(t.material.k, expected.k);
        assert_eq!(t.material.k1, expected.k1);
        assert_eq!(t.material.tau, sls::TAU_S);
    }
}

#[test]
fn interface_load_surface_and_camber_scaling() {
    let t = tire(TireClass::Slick);
    let (mu, bias) = t.interface(2.0 * FZ, 0.6, -0.04);
    let x = t.mu_for_load(2.0 * FZ) * 0.6;
    assert_eq!(mu.x, f64::from(x));
    assert_eq!(
        mu.y,
        f64::from(x * (t.profile.lat_mu_scale * (1.0 + t.profile.camber_gain * 0.04)))
    );
    assert_eq!(bias.x, 0.0);
    assert_eq!(bias.y, f64::from(t.profile.camber_thrust_coeff * 0.04));
    let (positive, opposite) = t.interface(2.0 * FZ, 0.6, 0.04);
    assert_eq!(positive.x, mu.x);
    assert!(positive.y < mu.y);
    assert_eq!(opposite, -bias);

    let (weak, limited) = t.interface(FZ, 0.001, 0.04);
    assert_eq!(limited.y, -f64::from(weak.y as f32 * 0.87));
    let (zero, unloaded) = t.interface(FZ, 0.0, 0.04);
    assert_eq!(zero, glam::DVec2::ZERO);
    assert_eq!(unloaded, glam::DVec2::ZERO);
}

#[test]
fn contact_half_length_tracks_load_and_clamps_extremes() {
    let t = tire(TireClass::Slick);
    assert_eq!(t.contact_half_length_at(FZ), t.contact_half_length_m);
    let light = t.contact_half_length_at(FZ / 4.0);
    let heavy = t.contact_half_length_at(FZ * 4.0);
    assert!(0.0 < light && light < t.contact_half_length_m && t.contact_half_length_m < heavy);
    assert_eq!(t.contact_half_length_at(0.0), light);
    assert_eq!(t.contact_half_length_at(8.0 * FZ), heavy);
}

#[test]
fn normal_contact_sums_lanes_but_keeps_deflection_when_unloaded() {
    let mut patch = DiscPatch::new(Vec3::Y * 0.31, Vec3::X, 0.33, 0.2);
    patch.ground(0.0, 2);
    let carcass = CarcassVertical {
        tire_rate_n_per_m: 175_000.0,
        tire_damping_n_s_per_m: 1000.0,
        preload_n: FZ,
        unsprung_kg: 30.0,
    };
    let c = resolve_normal_contact(&patch, &carcass, Vec3::ZERO);
    assert!(c.contact);
    assert_eq!(c.contact_samples, 5);
    assert!((c.load_n - FZ).abs() < 0.01);
    assert!(c.point.length() < 1e-6);
    assert!(c.normal.distance(Vec3::Y) < 1e-6);
    for slice in c.slices {
        assert_eq!(slice.surface, 2);
        assert!((slice.load_n - FZ / 5.0).abs() < 0.01);
    }
    let rising = resolve_normal_contact(&patch, &carcass, Vec3::Y * 5.0);
    assert!(!rising.contact);
    assert_eq!(rising.contact_samples, 0);
    assert_eq!(rising.load_n, 0.0);
    assert_eq!(rising.normal, Vec3::ZERO);
    assert!((rising.tire_deflection_m - 0.02).abs() < 1e-6);
}

#[test]
fn world_force_uses_forward_and_right_once() {
    let f = TireForce {
        fx: 120.0,
        fy: -30.0,
        mz: 7.0,
        ..Default::default()
    };
    assert_eq!(
        BrushTire::to_world(&f, -Vec3::Z, Vec3::X),
        Vec3::new(-30.0, 0.0, -120.0)
    );
}
