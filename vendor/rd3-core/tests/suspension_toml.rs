//! 验证 `data/vehicles.toml` 的逐车悬挂组件覆盖真实进入 `CarTuning`。

use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::tuning::{AxleTopology, FieldSource, SpringKind, derive};

fn car(id: &str, mass_kg: f32) -> CarData {
    CarData {
        car_id: id.into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(mass_kg),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

#[test]
fn topology_overrides_come_from_suspension_toml() {
    for id in ["hs2k", "hnsx"] {
        let t = derive(&car(id, 1250.0), None);
        assert_eq!(t.front.topology, AxleTopology::DoubleWishbone, "{id} front");
        assert_eq!(t.rear.topology, AxleTopology::DoubleWishbone, "{id} rear");
    }

    let hc06 = derive(&car("hc06", 1270.0), None);
    assert_eq!(hc06.front.topology, AxleTopology::MacPherson);
    assert_eq!(hc06.rear.topology, AxleTopology::DoubleWishbone);

    let doff = derive(&car("doff", 1970.0), None);
    assert_eq!(doff.front.topology, AxleTopology::DoubleWishbone);
    assert_eq!(doff.rear.topology, AxleTopology::MultiLink);
    assert_eq!(doff.front.spring_kind, SpringKind::Progressive);
    assert_eq!(doff.rear.spring_kind, SpringKind::Progressive);

    for id in ["jtra", "msv3"] {
        let t = derive(&car(id, 1520.0), None);
        assert_eq!(t.front.topology, AxleTopology::MultiLink, "{id} front");
        assert_eq!(t.rear.topology, AxleTopology::MultiLink, "{id} rear");
    }

    let goka = derive(&car("goka", 150.0), None);
    assert_eq!(goka.front.topology, AxleTopology::Rigid);
    assert_eq!(goka.rear.topology, AxleTopology::Rigid);
    assert_eq!(goka.front.bump_travel_m, 0.0);
    assert_eq!(goka.rear.droop_travel_m, 0.0);
    assert_eq!(goka.front.motion_ratio, 1.0);
    assert_eq!(goka.front.tire_deflection_m, 0.008);
}

#[test]
fn cars_without_override_keep_class_priors_and_provenance() {
    let synthetic = derive(&car("test", 1400.0), None);
    assert_eq!(synthetic.front.topology, AxleTopology::MacPherson);
    assert_eq!(synthetic.rear.topology, AxleTopology::MultiLink);
    assert_eq!(synthetic.front.spring_kind, SpringKind::Progressive);
    assert_eq!(synthetic.front.motion_ratio, 0.95);
    assert_eq!(synthetic.provenance.damper_camber_roll, FieldSource::Prior);

    let hs2k = derive(&car("hs2k", 1250.0), None);
    assert_eq!(hs2k.provenance.damper_camber_roll, FieldSource::Override);
}
