//! 逐车量产尺寸覆盖：构造期结果断言，不依赖资产路径以外的环境。
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::tuning::derive;

fn car(id: &str) -> CarData {
    CarData {
        car_id: id.into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1300.0),
                // 故意给离谱的 CSV 值，验证覆盖不被数据列拖回去。
                wheelbase_mm: Some(1974.37),
                front_track_width_mm: Some(1806.11),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

#[test]
fn hs2k_uses_stock_ap_dimensions() {
    // Honda 日本 auto-archive：AP1/AP2 轴距均 2.400 m，整轮距 1.470/1.510 m。
    let t = derive(&car("hs2k"), None);
    assert!((t.wheelbase_m - 2.4).abs() < 1e-4, "{}", t.wheelbase_m);
    let (f, r) = (t.axle_front_z_m.unwrap(), t.axle_rear_z_m.unwrap());
    assert!((f - 1.2).abs() < 1e-4 && (r + 1.2).abs() < 1e-4, "{f} {r}");
    // 半轮距：0.735 前、0.755 后。后比前宽是 S2000 真实特征，
    // 0.965 窄距先验方向相反，整字段覆盖而非乘系数。
    assert!(
        (t.half_track_front_m - 0.735).abs() < 1e-4,
        "{}",
        t.half_track_front_m
    );
    assert!(
        (t.half_track_rear_m - 0.755).abs() < 1e-4,
        "{}",
        t.half_track_rear_m
    );
}

#[test]
fn hnsx_uses_stock_na1_dimensions() {
    // 1991/1997/2005 OEM 规格页：轴距 99.6 in (2530 mm)、前距 1510 mm
    // 三页一致；后距 1530 mm 见 1991/1997 页（2005 页 1540，年份未定取
    // 族内多年度值）。
    let t = derive(&car("hnsx"), None);
    assert!((t.wheelbase_m - 2.53).abs() < 1e-4, "{}", t.wheelbase_m);
    let (f, r) = (t.axle_front_z_m.unwrap(), t.axle_rear_z_m.unwrap());
    assert!(
        (f - 1.265).abs() < 1e-4 && (r + 1.265).abs() < 1e-4,
        "{f} {r}"
    );
    assert!(
        (t.half_track_front_m - 0.755).abs() < 1e-4,
        "{}",
        t.half_track_front_m
    );
    assert!(
        (t.half_track_rear_m - 0.765).abs() < 1e-4,
        "{}",
        t.half_track_rear_m
    );
}

#[test]
fn hc06_uses_stock_ep3_dimensions() {
    // 本田官方 factbook（2001.10）与 auto-archive 停产版页（2005.08）：
    // 轴距 2.570 m、前后轮距均 1.470 m，全周期不变。
    let t = derive(&car("hc06"), None);
    assert!((t.wheelbase_m - 2.57).abs() < 1e-4, "{}", t.wheelbase_m);
    let (f, r) = (t.axle_front_z_m.unwrap(), t.axle_rear_z_m.unwrap());
    assert!(
        (f - 1.285).abs() < 1e-4 && (r + 1.285).abs() < 1e-4,
        "{f} {r}"
    );
    assert!(
        (t.half_track_front_m - 0.735).abs() < 1e-4,
        "{}",
        t.half_track_front_m
    );
    assert!(
        (t.half_track_rear_m - 0.735).abs() < 1e-4,
        "{}",
        t.half_track_rear_m
    );
}

#[test]
fn fpau_msv4_use_fpa_dimensions_and_mass() {
    // FPA 官方尺寸表（2010 站存档 + Wikipedia，全周期单一底盘）：轴距
    // 2667 mm、前轮距 1473 / 后轮距 1447 mm、干重 530 kg。fpau 与
    // msv4 是同一台车的重复条目，均需覆盖。
    for id in ["fpau", "msv4"] {
        let t = derive(&car(id), None);
        assert!(
            (t.wheelbase_m - 2.667).abs() < 1e-4,
            "{id} {}",
            t.wheelbase_m
        );
        let (f, r) = (t.axle_front_z_m.unwrap(), t.axle_rear_z_m.unwrap());
        assert!(
            (f - 1.3335).abs() < 1e-4 && (r + 1.3335).abs() < 1e-4,
            "{id} {f} {r}"
        );
        assert!(
            (t.half_track_front_m - 0.7365).abs() < 1e-4,
            "{id} {}",
            t.half_track_front_m
        );
        assert!(
            (t.half_track_rear_m - 0.7235).abs() < 1e-4,
            "{id} {}",
            t.half_track_rear_m
        );
        // 官方干重覆盖 CSV 890（差 68%）。
        assert!((t.mass_kg - 530.0).abs() < 1e-3, "{id} {}", t.mass_kg);
    }
}

#[test]
fn doff_uses_stock_pajero_evolution_dimensions() {
    // gazoo 目录 1997-10 日本型式道版 Pajero Evolution E-V55W：轴距
    // 2420 mm、前后轮距均 1590 mm、车重 1970 kg（CSV 2820/2560/1900 全错）。
    // 注意 1970 kg 仍是 Heavy 类（>1800），覆盖不改变类别先验。
    let t = derive(&car("doff"), None);
    assert!((t.wheelbase_m - 2.42).abs() < 1e-4, "{}", t.wheelbase_m);
    let (f, r) = (t.axle_front_z_m.unwrap(), t.axle_rear_z_m.unwrap());
    assert!(
        (f - 1.21).abs() < 1e-4 && (r + 1.21).abs() < 1e-4,
        "{f} {r}"
    );
    assert!(
        (t.half_track_front_m - 0.795).abs() < 1e-4,
        "{}",
        t.half_track_front_m
    );
    assert!(
        (t.half_track_rear_m - 0.795).abs() < 1e-4,
        "{}",
        t.half_track_rear_m
    );
    assert!((t.mass_kg - 1970.0).abs() < 1e-3, "{}", t.mass_kg);
}

#[test]
fn gt45_uses_w196_streamliner_dimensions() {
    // Mercedes 公共档案技术数据页（流线型 W196 R，1954）：轴距 2350 mm、
    // 前/后距 1330/1348 mm、829 kg ready-for-operation。网格交叉：车身
    // 半宽 0.841 ↔ 1680 mm、总长 4.336 ↔ 4360 mm、胎盘 r 0.3775 ↔
    // 后胎 7.00×16。来源 sources/mercedes-w196-1954-techdata.md。
    let t = derive(&car("45gt"), None);
    assert!((t.wheelbase_m - 2.35).abs() < 1e-4, "{}", t.wheelbase_m);
    let (f, r) = (t.axle_front_z_m.unwrap(), t.axle_rear_z_m.unwrap());
    assert!(
        (f - 1.175).abs() < 1e-4 && (r + 1.175).abs() < 1e-4,
        "{f} {r}"
    );
    assert!(
        (t.half_track_front_m - 0.665).abs() < 1e-4,
        "{}",
        t.half_track_front_m
    );
    assert!(
        (t.half_track_rear_m - 0.674).abs() < 1e-4,
        "{}",
        t.half_track_rear_m
    );
    assert!((t.mass_kg - 829.0).abs() < 1e-3, "{}", t.mass_kg);
}

#[test]
fn other_cars_keep_derived_dimensions() {
    let t = derive(&car("hs2k"), None);
    let other = derive(&car("test"), None);
    assert!(
        (other.wheelbase_m - 1.97437).abs() < 1e-3,
        "{}",
        other.wheelbase_m
    ); // CSV 兑底，覆盖不外溢
    assert_ne!(other.wheelbase_m, t.wheelbase_m);
    assert!(
        (other.half_track_front_m - 0.903055).abs() < 1e-3,
        "{}",
        other.half_track_front_m
    ); // 1806.11/2000
}
