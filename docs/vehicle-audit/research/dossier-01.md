# Vehicle research dossier — batch 01

Cars in this batch (8): hs2k, hnsx, hc06, doff, jtra, msv3, fpau, msv4

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## hs2k
- 资产模型名/代号/设置: Honda S2000TRACK PRO SIM / S2000 / Standard
- GLB 模型: 2KS (cars/hs2k/2KS.glb), S2K (cars/hs2k/S2K.glb)
- 当前 mech 数据: `{"model_name": "Honda S2000TRACK PRO SIM", "model_code": "S2000", "setup_name": "Standard", "engine_torque_nm": 1255.0, "mass_kg": 1341.0, "wheelbase_mm": 1974.369995, "front_track_width_mm": 1806.109985, "front_left_wheel_x_m": -0.875, "front_spring_rate_n_per_mm": 965.0, "rear_spring_rate_n_per_mm": 965.0, "front_arb_stiffness": 4650.0, "rear_arb_stiffness": 4650.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.28, "front_downforce_n": 93600.0, "rear_downforce_n": 93600.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Honda S2000 AP2", "year": 2004, "peak_torque_nm": 300.0, "confidence": "medium", "source": "F22C public specs, converted to N·m; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve; front weight 49/51 per 2001 AP1 and 2004 AP2 US spec tables (docs/vehicle-audit/sources/honda-s2000-2001.md)", "mass_kg": 1295, "front_weight_bias": 0.49, "drag_area_m2": 0.56, "gear_ratios": [15.52, 10.13, 7.33, 5.75, 4.67, 3.78], "torque_shape": [0.62, 0.7, 0.76, 0.81, 0.86, 0.89, 0.91, 0.93, 0.95, 0.96, 0.97, 0.98, 0.99, 1.0, 0.99, 0.94], "idle_rpm": 800, "redline_rpm": 8000, "wheelbase_m": 2.4, "axle_front_z_m": 1.2, "axle_rear_z_m": -1.2, "half_track_front_m": 0.735, "half_track_rear_m": 0.755, "tire": {"mu_peak": 1.09, "width_m": 0.235}, "suspension": {"front": {"topology": "double_wishbone"}, "rear": {"topology": "double_wishbone"}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION, CONFIRMED_WRONG_SUSPENSION_GEOMETRY

## hnsx
- 资产模型名/代号/设置: Honda NSXTRACK / NSX / Standard
- GLB 模型: NSX (cars/hnsx/NSX.glb)
- 当前 mech 数据: `{"model_name": "Honda NSXTRACK", "model_code": "NSX", "setup_name": "Standard", "engine_torque_nm": 474.135986, "mass_kg": 1385.0, "wheelbase_mm": 2326.120117, "front_track_width_mm": 2102.429932, "front_left_wheel_x_m": -0.905, "front_spring_rate_n_per_mm": 747.90001, "rear_spring_rate_n_per_mm": 1745.099976, "front_arb_stiffness": 2900.0, "rear_arb_stiffness": 2900.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.22, "front_downforce_n": 63880.0, "rear_downforce_n": 63880.0}`
- 当前 vehicles.toml 配置: `{"wheelbase_m": 2.53, "axle_front_z_m": 1.265, "axle_rear_z_m": -1.265, "half_track_front_m": 0.755, "half_track_rear_m": 0.765, "suspension": {"front": {"topology": "double_wishbone"}, "rear": {"topology": "double_wishbone"}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, CONFIRMED_WRONG_SUSPENSION_GEOMETRY

## hc06
- 资产模型名/代号/设置: Honda Current Civic Type R TRACK / Civic / Standard
- GLB 模型: HC2 (cars/hc06/HC2.glb)
- 当前 mech 数据: `{"model_name": "Honda Current Civic Type R TRACK", "model_code": "Civic", "setup_name": "Standard", "engine_torque_nm": 650.0, "mass_kg": 1270.0, "wheelbase_mm": 2000.0, "front_track_width_mm": 1850.0, "front_left_wheel_x_m": -0.99, "front_spring_rate_n_per_mm": 950.0, "rear_spring_rate_n_per_mm": 685.0, "front_arb_stiffness": 2650.0, "rear_arb_stiffness": 2550.0, "front_static_camber_rad": -0.18, "rear_static_camber_rad": -0.22, "ride_height_m": 0.3, "front_downforce_n": 57000.0, "rear_downforce_n": 63000.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Honda Civic Type R FL5", "year": 2022, "peak_torque_nm": 420.0, "confidence": "medium", "source": "2.0T public specs; mass/idle/redline/torque curve", "mass_kg": 1444, "front_weight_bias": 0.6, "drag_area_m2": 0.66, "gear_ratios": [14.21, 8.93, 6.38, 4.53, 3.7, 3.34], "torque_shape": [0.45, 0.72, 0.92, 1.0, 1.0, 1.0, 1.0, 1.0, 0.99, 0.98, 0.97, 0.95, 0.93, 0.9, 0.83, 0.72], "idle_rpm": 800, "redline_rpm": 8000, "wheelbase_m": 2.57, "axle_front_z_m": 1.285, "axle_rear_z_m": -1.285, "half_track_front_m": 0.735, "half_track_rear_m": 0.735, "tire": {"mu_peak": 1.32, "width_m": 0.245}, "suspension": {"front": {"topology": "macpherson"}, "rear": {"topology": "double_wishbone"}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION

## doff
- 资产模型名/代号/设置: Mitsubishi Pajero EVO DIRT PRO SIM / Pajero / Standard
- GLB 模型: PAJ (cars/doff/PAJ.glb), TRG (cars/doff/TRG.glb)
- 当前 mech 数据: `{"model_name": "Mitsubishi Pajero EVO DIRT PRO SIM", "model_code": "Pajero", "setup_name": "Standard", "engine_torque_nm": 3050.0, "mass_kg": 1900.0, "wheelbase_mm": 2820.0, "front_track_width_mm": 2560.0, "front_left_wheel_x_m": -0.99, "front_spring_rate_n_per_mm": 1350.0, "rear_spring_rate_n_per_mm": 1680.0, "front_arb_stiffness": 2400.0, "rear_arb_stiffness": 2300.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.2, "ride_height_m": 0.4, "front_downforce_n": 59000.0, "rear_downforce_n": 59000.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Mitsubishi Pajero Evolution", "year": 1997, "peak_torque_nm": 350.0, "confidence": "medium", "source": "3.5L V6 public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 1970.0, "front_weight_bias": 0.55, "drag_area_m2": 0.95, "gear_ratios": [18.32, 10.37, 6.48, 4.64, 3.8], "torque_shape": [0.7, 0.8, 0.88, 0.94, 0.98, 1.0, 0.99, 0.96, 0.93, 0.89, 0.85, 0.8, 0.75, 0.7, 0.65, 0.58], "idle_rpm": 700, "redline_rpm": 7000, "wheelbase_m": 2.42, "axle_front_z_m": 1.21, "axle_rear_z_m": -1.21, "half_track_front_m": 0.795, "half_track_rear_m": 0.795, "tire": {"mu_peak": 0.8, "width_m": 0.265}, "suspension": {"front": {"topology": "double_wishbone", "spring_kind": "progressive"}, "rear": {"topology": "multi_link", "spring_kind": "progressive"}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION

## jtra
- 资产模型名/代号/设置: Nismo 350Z TRACK / Nismo / Standard
- GLB 模型: NIS (cars/jtra/NIS.glb), NSX (cars/jtra/NSX.glb)
- 当前 mech 数据: `{"model_name": "Nismo 350Z TRACK", "model_code": "Nismo", "setup_name": "Standard", "engine_torque_nm": 1235.0, "mass_kg": 1666.0, "wheelbase_mm": 2800.0, "front_track_width_mm": 2280.0, "front_left_wheel_x_m": -0.91, "front_spring_rate_n_per_mm": 985.0, "rear_spring_rate_n_per_mm": 962.0, "front_arb_stiffness": 4250.0, "rear_arb_stiffness": 4250.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.27, "front_downforce_n": 68800.0, "rear_downforce_n": 68500.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Nissan 350Z Nismo", "year": 2007, "peak_torque_nm": 370.0, "confidence": "medium", "source": "VQ35HR public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 1520, "front_weight_bias": 0.52, "drag_area_m2": 0.72, "gear_ratios": [14.01, 8.58, 6.0, 4.69, 3.69, 2.93], "torque_shape": [0.62, 0.72, 0.8, 0.86, 0.9, 0.93, 0.95, 0.97, 0.99, 1.0, 0.99, 0.97, 0.95, 0.92, 0.88, 0.83], "idle_rpm": 750, "redline_rpm": 7500, "wheelbase_m": 2.649, "axle_front_z_m": 1.3245, "axle_rear_z_m": -1.3245, "half_track_front_m": 0.768, "half_track_rear_m": 0.773, "tire": {"mu_peak": 1.1, "width_m": 0.245}, "suspension": {"front": {"topology": "multi_link"}, "rear": {"topology": "multi_link"}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION

## msv3
- 资产模型名/代号/设置: Nismo 350Z TRACK / Nismo / Standard
- GLB 模型: NIS (cars/msv3/NIS.glb)
- 当前 mech 数据: `{"model_name": "Nismo 350Z TRACK", "model_code": "Nismo", "setup_name": "Standard", "engine_torque_nm": 1235.0, "mass_kg": 1666.0, "wheelbase_mm": 2800.0, "front_track_width_mm": 2280.0, "front_left_wheel_x_m": -0.91, "front_spring_rate_n_per_mm": 985.0, "rear_spring_rate_n_per_mm": 962.0, "front_arb_stiffness": 4250.0, "rear_arb_stiffness": 4250.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.27, "front_downforce_n": 68800.0, "rear_downforce_n": 68500.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Nissan 350Z Nismo", "year": 2007, "peak_torque_nm": 370.0, "confidence": "medium", "source": "VQ35HR public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 1520, "front_weight_bias": 0.52, "drag_area_m2": 0.72, "gear_ratios": [14.01, 8.58, 6.0, 4.69, 3.69, 2.93], "torque_shape": [0.62, 0.72, 0.8, 0.86, 0.9, 0.93, 0.95, 0.97, 0.99, 1.0, 0.99, 0.97, 0.95, 0.92, 0.88, 0.83], "idle_rpm": 750, "redline_rpm": 7500, "wheelbase_m": 2.649, "axle_front_z_m": 1.3245, "axle_rear_z_m": -1.3245, "half_track_front_m": 0.768, "half_track_rear_m": 0.773, "tire": {"mu_peak": 1.1, "width_m": 0.245}, "suspension": {"front": {"topology": "multi_link"}, "rear": {"topology": "multi_link"}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION

## fpau
- 资产模型名/代号/设置: Palmer Audi TRACK PRO SIM / FAudi / Standard
- GLB 模型: FPA (cars/fpau/FPA.glb)
- 当前 mech 数据: `{"model_name": "Palmer Audi TRACK PRO SIM", "model_code": "FAudi", "setup_name": "Standard", "engine_torque_nm": 383.831085, "mass_kg": 890.0, "wheelbase_mm": 2217.820801, "front_track_width_mm": 2029.608643, "front_left_wheel_x_m": -0.92, "front_spring_rate_n_per_mm": 1079.099995, "rear_spring_rate_n_per_mm": 1179.0, "front_arb_stiffness": 4500.970215, "rear_arb_stiffness": 4500.970215, "front_static_camber_rad": -0.08, "rear_static_camber_rad": -0.08, "ride_height_m": 0.12, "front_downforce_n": 135000.0, "rear_downforce_n": 135000.0}`
- 当前 vehicles.toml 配置: `{"mass_kg": 530.0, "wheelbase_m": 2.667, "axle_front_z_m": 1.3335, "axle_rear_z_m": -1.3335, "half_track_front_m": 0.7365, "half_track_rear_m": 0.7235}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## msv4
- 资产模型名/代号/设置: Palmer Audi TRACK PRO SIM / FAudi / Standard
- GLB 模型: FPA (cars/msv4/FPA.glb)
- 当前 mech 数据: `{"model_name": "Palmer Audi TRACK PRO SIM", "model_code": "FAudi", "setup_name": "Standard", "engine_torque_nm": 383.831085, "mass_kg": 890.0, "wheelbase_mm": 2217.820801, "front_track_width_mm": 2029.608643, "front_left_wheel_x_m": -0.92, "front_spring_rate_n_per_mm": 1079.099995, "rear_spring_rate_n_per_mm": 1179.0, "front_arb_stiffness": 4500.970215, "rear_arb_stiffness": 4500.970215, "front_static_camber_rad": -0.08, "rear_static_camber_rad": -0.08, "ride_height_m": 0.12, "front_downforce_n": 135000.0, "rear_downforce_n": 135000.0}`
- 当前 vehicles.toml 配置: `{"mass_kg": 530.0, "wheelbase_m": 2.667, "axle_front_z_m": 1.3335, "axle_rear_z_m": -1.3335, "half_track_front_m": 0.7365, "half_track_rear_m": 0.7235}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION
