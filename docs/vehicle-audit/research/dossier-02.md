# Vehicle research dossier — batch 02

Cars in this batch (8): 45gt, goka, babu, bamo, nicp, rarx, rral, v8hp

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## 45gt
- 资产模型名/代号/设置: W196TRACK / 196.0 / Standard
- GLB 模型: 196 (cars/45gt/196.glb)
- 当前 mech 数据: `{"model_name": "W196TRACK", "model_code": 196.0, "setup_name": "Standard", "engine_torque_nm": 620.0, "mass_kg": 890.0, "wheelbase_mm": 2360.0, "front_track_width_mm": 1860.0, "front_left_wheel_x_m": -0.885, "front_spring_rate_n_per_mm": 650.0, "rear_spring_rate_n_per_mm": 950.0, "front_arb_stiffness": 2250.0, "rear_arb_stiffness": 2250.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.27, "front_downforce_n": 72500.0, "rear_downforce_n": 72500.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Mercedes-Benz W196", "year": 1954, "peak_torque_nm": 250.0, "confidence": "low", "source": "M196 2.5L inline-8 public specs; crank torque estimated", "mass_kg": 829.0, "drag_area_m2": 0.9, "wheelbase_m": 2.35, "axle_front_z_m": 1.175, "axle_rear_z_m": -1.175, "half_track_front_m": 0.665, "half_track_rear_m": 0.674, "tire": {"mu_peak": 0.95, "width_m": 0.24}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## goka
- 资产模型名/代号/设置: Go Kart Mari Mk 9 / GoKart / Standard
- GLB 模型: MK9 (cars/goka/MK9.glb)
- 当前 mech 数据: `{"model_name": "Go Kart Mari Mk 9", "model_code": "GoKart", "setup_name": "Standard", "engine_torque_nm": 320.0, "mass_kg": 200.0, "wheelbase_mm": 585.0, "front_track_width_mm": 450.0, "front_left_wheel_x_m": -0.9, "front_spring_rate_n_per_mm": 150.0, "rear_spring_rate_n_per_mm": 150.0, "front_arb_stiffness": 2625.0, "rear_arb_stiffness": 2625.0, "front_static_camber_rad": -0.08, "rear_static_camber_rad": -0.08, "ride_height_m": 0.01, "front_downforce_n": 45000.0, "rear_downforce_n": 45000.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Go Kart Mari Mk 9", "peak_torque_nm": 30.0, "confidence": "low", "source": "kart engine torque estimated", "tire": {"mu_peak": 1.25, "width_m": 0.12}, "suspension": {"front": {"topology": "rigid", "motion_ratio": 1.0, "bump_travel_m": 0.0, "droop_travel_m": 0.0, "tire_deflection_m": 0.008}, "rear": {"topology": "rigid", "motion_ratio": 1.0, "bump_travel_m": 0.0, "droop_travel_m": 0.0, "tire_deflection_m": 0.008}}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M

## babu
- 资产模型名/代号/设置: Baja VW DIRT / VWBaja / Standard
- GLB 模型: VWB (cars/babu/VWB.glb)
- 当前 mech 数据: `{"model_name": "Baja VW DIRT", "model_code": "VWBaja", "setup_name": "Standard", "engine_torque_nm": 650.0, "mass_kg": 1260.0, "wheelbase_mm": 2345.0, "front_track_width_mm": 2050.0, "front_left_wheel_x_m": -0.91, "front_spring_rate_n_per_mm": 1560.0, "rear_spring_rate_n_per_mm": 1585.0, "front_arb_stiffness": 3250.0, "rear_arb_stiffness": 1250.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.4, "front_downforce_n": 65800.0, "rear_downforce_n": 65500.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Baja VW", "peak_torque_nm": 300.0, "confidence": "low", "source": "Baja VW build; torque estimated", "front_weight_bias": 0.55, "tire": {"mu_peak": 0.75, "width_m": 0.235}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## bamo
- 资产模型名/代号/设置: Baja DIRT / Baja / Standard
- GLB 模型: BAJ (cars/bamo/BAJ.glb)
- 当前 mech 数据: `{"model_name": "Baja DIRT", "model_code": "Baja", "setup_name": "Standard", "engine_torque_nm": 1350.0, "mass_kg": 1050.0, "wheelbase_mm": 2150.0, "front_track_width_mm": 1760.0, "front_left_wheel_x_m": -0.91, "front_spring_rate_n_per_mm": 1560.0, "rear_spring_rate_n_per_mm": 1585.0, "front_arb_stiffness": 2850.0, "rear_arb_stiffness": 2850.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.29, "front_downforce_n": 55800.0, "rear_downforce_n": 55500.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Baja DIRT", "peak_torque_nm": 500.0, "confidence": "low", "source": "Baja truck build; torque estimated", "front_weight_bias": 0.55, "tire": {"mu_peak": 0.75, "width_m": 0.235}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## nicp
- 资产模型名/代号/设置: Holden VY TRACK PRO SIM / Holden / Standard
- GLB 模型: CVY (cars/nicp/CVY.glb)
- 当前 mech 数据: `{"model_name": "Holden VY TRACK PRO SIM", "model_code": "Holden", "setup_name": "Standard", "engine_torque_nm": 1550.0, "mass_kg": 1420.0, "wheelbase_mm": 2300.0, "front_track_width_mm": 1755.0, "front_left_wheel_x_m": -0.88, "front_spring_rate_n_per_mm": 1450.0, "rear_spring_rate_n_per_mm": 1375.0, "front_arb_stiffness": 3550.0, "rear_arb_stiffness": 3500.0, "front_static_camber_rad": -0.16, "rear_static_camber_rad": -0.16, "ride_height_m": 0.3, "front_downforce_n": 96000.0, "rear_downforce_n": 96000.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Holden VY Commodore", "year": 2002, "peak_torque_nm": 475.0, "confidence": "medium", "source": "LS1 5.7L public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 1590, "front_weight_bias": 0.52, "drag_area_m2": 0.75, "gear_ratios": [10.41, 7.16, 4.95, 3.46, 2.91, 1.97], "torque_shape": [0.68, 0.78, 0.86, 0.92, 0.96, 0.98, 0.99, 1.0, 1.0, 1.0, 1.0, 0.98, 0.93, 0.88, 0.8, 0.7], "idle_rpm": 800, "redline_rpm": 6200, "tire": {"mu_peak": 1.1, "width_m": 0.235}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION

## rarx
- 资产模型名/代号/设置: Alpine A110 1600 STRACK / Alpine / Standard
- GLB 模型: ALP (cars/rarx/ALP.glb)
- 当前 mech 数据: `{"model_name": "Alpine A110 1600 STRACK", "model_code": "Alpine", "setup_name": "Standard", "engine_torque_nm": 650.0, "mass_kg": 790.0, "wheelbase_mm": 999.896973, "front_track_width_mm": 920.296021, "front_left_wheel_x_m": -0.775, "front_spring_rate_n_per_mm": 220.0, "rear_spring_rate_n_per_mm": 240.0, "front_arb_stiffness": 1450.0, "rear_arb_stiffness": 1450.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.235, "front_downforce_n": 20050.0, "rear_downforce_n": 20050.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Alpine A110 1600S", "year": 1971, "peak_torque_nm": 145.0, "confidence": "medium", "source": "1.6L public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 700, "front_weight_bias": 0.44, "drag_area_m2": 0.4, "gear_ratios": [12.85, 8.44, 6.05, 4.63, 3.67], "torque_shape": [0.6, 0.68, 0.75, 0.81, 0.86, 0.9, 0.93, 0.95, 0.97, 0.99, 1.0, 1.0, 0.98, 0.95, 0.92, 0.88], "idle_rpm": 800, "redline_rpm": 6500, "tire": {"mu_peak": 0.85, "width_m": 0.165}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## rral
- 资产模型名/代号/设置: Alpine A110 1600 S RALLY PRO SIM / Alpine / Standard
- GLB 模型: ALP (cars/rral/ALP.glb)
- 当前 mech 数据: `{"model_name": "Alpine A110 1600 S RALLY PRO SIM", "model_code": "Alpine", "setup_name": "Standard", "engine_torque_nm": 650.0, "mass_kg": 790.0, "wheelbase_mm": 999.896973, "front_track_width_mm": 920.296021, "front_left_wheel_x_m": -0.775, "front_spring_rate_n_per_mm": 1050.0, "rear_spring_rate_n_per_mm": 420.0, "front_arb_stiffness": 2250.0, "rear_arb_stiffness": 2250.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.28, "front_downforce_n": 43750.0, "rear_downforce_n": 43750.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Alpine A110 1600S", "year": 1971, "peak_torque_nm": 145.0, "confidence": "medium", "source": "1.6L public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 700, "front_weight_bias": 0.44, "drag_area_m2": 0.4, "gear_ratios": [12.85, 8.44, 6.05, 4.63, 3.67], "torque_shape": [0.6, 0.68, 0.75, 0.81, 0.86, 0.9, 0.93, 0.95, 0.97, 0.99, 1.0, 1.0, 0.98, 0.95, 0.92, 0.88], "idle_rpm": 800, "redline_rpm": 6500, "tire": {"mu_peak": 0.85, "width_m": 0.165}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## v8hp
- 资产模型名/代号/设置: Ford Falcon BU TRACK PRO SIM / Falcon / Standard
- GLB 模型: CVX (cars/v8hp/CVX.glb), CVY (cars/v8hp/CVY.glb), FAU (cars/v8hp/FAU.glb), FBA (cars/v8hp/FBA.glb)
- 当前 mech 数据: `{"model_name": "Ford Falcon BU TRACK PRO SIM", "model_code": "Falcon", "setup_name": "Standard", "engine_torque_nm": 1550.0, "mass_kg": 1420.0, "wheelbase_mm": 2300.0, "front_track_width_mm": 1755.0, "front_left_wheel_x_m": -0.88, "front_spring_rate_n_per_mm": 1350.0, "rear_spring_rate_n_per_mm": 850.0, "front_arb_stiffness": 3550.0, "rear_arb_stiffness": 3500.0, "front_static_camber_rad": -0.16, "rear_static_camber_rad": -0.16, "ride_height_m": 0.3, "front_downforce_n": 96000.0, "rear_downforce_n": 96000.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Ford Falcon BA", "year": 2002, "peak_torque_nm": 520.0, "confidence": "medium", "source": "5.4L Boss 290 public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 1795, "front_weight_bias": 0.52, "drag_area_m2": 0.75, "gear_ratios": [11.08, 7.72, 5.33, 3.73, 3.13, 2.09], "torque_shape": [0.72, 0.8, 0.87, 0.92, 0.96, 0.98, 0.99, 1.0, 1.0, 1.0, 1.0, 0.99, 0.96, 0.92, 0.86, 0.78], "idle_rpm": 700, "redline_rpm": 6000, "tire": {"mu_peak": 1.1, "width_m": 0.235}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION
