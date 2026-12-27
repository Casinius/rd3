# Vehicle research dossier — batch 03

Cars in this batch (8): v8su, typr, typ2, 4wdr, 60gp, 60gt, 70gt, 80gp

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## v8su
- 资产模型名/代号/设置: Ford Falcon BU TRACK PRO SIM / Falcon / Standard
- GLB 模型: CVZ (cars/v8su/CVZ.glb), FBA (cars/v8su/FBA.glb)
- 当前 mech 数据: `{"model_name": "Ford Falcon BU TRACK PRO SIM", "model_code": "Falcon", "setup_name": "Standard", "engine_torque_nm": 1550.0, "mass_kg": 1420.0, "wheelbase_mm": 2300.0, "front_track_width_mm": 1755.0, "front_left_wheel_x_m": -0.88, "front_spring_rate_n_per_mm": 1350.0, "rear_spring_rate_n_per_mm": 850.0, "front_arb_stiffness": 3550.0, "rear_arb_stiffness": 3500.0, "front_static_camber_rad": -0.16, "rear_static_camber_rad": -0.16, "ride_height_m": 0.3, "front_downforce_n": 96000.0, "rear_downforce_n": 96000.0}`
- 当前 vehicles.toml 配置: `{"prototype": "Ford Falcon BA", "year": 2002, "peak_torque_nm": 520.0, "confidence": "medium", "source": "5.4L Boss 290 public specs; gear ratios docs/GEAR_RATIOS.md; mass/idle/redline/torque curve", "mass_kg": 1795, "front_weight_bias": 0.52, "drag_area_m2": 0.75, "gear_ratios": [11.08, 7.72, 5.33, 3.73, 3.13, 2.09], "torque_shape": [0.72, 0.8, 0.87, 0.92, 0.96, 0.98, 0.99, 1.0, 1.0, 1.0, 1.0, 0.99, 0.96, 0.92, 0.86, 0.78], "idle_rpm": 700, "redline_rpm": 6000, "tire": {"mu_peak": 1.1, "width_m": 0.235}}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION

## typr
- 资产模型名/代号/设置: Honda Civic 2005 Type R TRACK PRO SIM / Civic / Standard
- GLB 模型: HCS (cars/typr/HCS.glb)
- 当前 mech 数据: `{"model_name": "Honda Civic 2005 Type R TRACK PRO SIM", "model_code": "Civic", "setup_name": "Standard", "engine_torque_nm": 557.01001, "mass_kg": 1270.0, "wheelbase_mm": 1965.310059, "front_track_width_mm": 1764.119995, "front_left_wheel_x_m": -0.99, "front_spring_rate_n_per_mm": 750.0, "rear_spring_rate_n_per_mm": 575.0, "front_arb_stiffness": 1950.0, "rear_arb_stiffness": 1950.0, "front_static_camber_rad": -0.18, "rear_static_camber_rad": -0.18, "ride_height_m": 0.32, "front_downforce_n": 43000.0, "rear_downforce_n": 53000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## typ2
- 资产模型名/代号/设置: Honda Civic 2005 Type R Mod TRACK / Civic / Standard
- GLB 模型: HCM (cars/typ2/HCM.glb)
- 当前 mech 数据: `{"model_name": "Honda Civic 2005 Type R Mod TRACK", "model_code": "Civic", "setup_name": "Standard", "engine_torque_nm": 557.01001, "mass_kg": 1270.0, "wheelbase_mm": 1965.310059, "front_track_width_mm": 1764.119995, "front_left_wheel_x_m": -0.99, "front_spring_rate_n_per_mm": 750.0, "rear_spring_rate_n_per_mm": 575.0, "front_arb_stiffness": 1950.0, "rear_arb_stiffness": 1950.0, "front_static_camber_rad": -0.18, "rear_static_camber_rad": -0.18, "ride_height_m": 0.32, "front_downforce_n": 43000.0, "rear_downforce_n": 53000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## 4wdr
- 资产模型名/代号/设置: Suburu Impreza 22B DIRT PRO SIM / Subaru22B / Standard
- GLB 模型: EV4 (cars/4wdr/EV4.glb), S22 (cars/4wdr/S22.glb)
- 当前 mech 数据: `{"model_name": "Suburu Impreza 22B DIRT PRO SIM", "model_code": "Subaru22B", "setup_name": "Standard", "engine_torque_nm": 1350.0, "mass_kg": 1360.0, "wheelbase_mm": 2160.0, "front_track_width_mm": 1780.0, "front_left_wheel_x_m": -0.885, "front_spring_rate_n_per_mm": 1560.0, "rear_spring_rate_n_per_mm": 1000.0, "front_arb_stiffness": 3950.0, "rear_arb_stiffness": 3950.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.27, "front_downforce_n": 55500.0, "rear_downforce_n": 55500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## 60gp
- 资产模型名/代号/设置: Lotus 49 / Lotus49 / Standard
- GLB 模型: L49 (cars/60gp/L49.glb)
- 当前 mech 数据: `{"model_name": "Lotus 49", "model_code": "Lotus49", "setup_name": "Standard", "engine_torque_nm": 350.0, "mass_kg": 1162.0, "wheelbase_mm": 1620.0, "front_track_width_mm": 1465.0, "front_left_wheel_x_m": -0.762, "front_spring_rate_n_per_mm": 1055.0, "rear_spring_rate_n_per_mm": 940.0, "front_arb_stiffness": 2350.0, "rear_arb_stiffness": 2350.0, "front_static_camber_rad": -0.07, "rear_static_camber_rad": -0.07, "ride_height_m": 0.24, "front_downforce_n": 39860.0, "rear_downforce_n": 49860.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## 60gt
- 资产模型名/代号/设置: Corvette SunrayTRACK / Sunray / Standard
- GLB 模型: L88 (cars/60gt/L88.glb)
- 当前 mech 数据: `{"model_name": "Corvette SunrayTRACK", "model_code": "Sunray", "setup_name": "Standard", "engine_torque_nm": 890.0, "mass_kg": 1650.0, "wheelbase_mm": 2777.718262, "front_track_width_mm": 2555.251465, "front_left_wheel_x_m": -0.884, "front_spring_rate_n_per_mm": 980.0, "rear_spring_rate_n_per_mm": 1250.0, "front_arb_stiffness": 4950.0, "rear_arb_stiffness": 4950.0, "front_static_camber_rad": -0.14, "rear_static_camber_rad": -0.14, "ride_height_m": 0.22, "front_downforce_n": 30000.0, "rear_downforce_n": 30000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## 70gt
- 资产模型名/代号/设置: Lancia Beta Turbo TRACK / Monte / Standard
- GLB 模型: E26 (cars/70gt/E26.glb), MCT (cars/70gt/MCT.glb)
- 当前 mech 数据: `{"model_name": "Lancia Beta Turbo TRACK", "model_code": "Monte", "setup_name": "Standard", "engine_torque_nm": 300.173004, "mass_kg": 950.0, "wheelbase_mm": 1537.97998, "front_track_width_mm": 1369.689941, "front_left_wheel_x_m": -0.95, "front_spring_rate_n_per_mm": 1060.0, "rear_spring_rate_n_per_mm": 1170.0, "front_arb_stiffness": 1850.0, "rear_arb_stiffness": 1800.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.2, "front_downforce_n": 82000.0, "rear_downforce_n": 82000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## 80gp
- 资产模型名/代号/设置: Formula 11BWTRACK PRO SIM / FW11B / Standard
- GLB 模型: F11 (cars/80gp/F11.glb)
- 当前 mech 数据: `{"model_name": "Formula 11BWTRACK PRO SIM", "model_code": "FW11B", "setup_name": "Standard", "engine_torque_nm": 350.0, "mass_kg": 1162.0, "wheelbase_mm": 1620.0, "front_track_width_mm": 1465.0, "front_left_wheel_x_m": -0.762, "front_spring_rate_n_per_mm": 2250.0, "rear_spring_rate_n_per_mm": 1150.0, "front_arb_stiffness": 2350.0, "rear_arb_stiffness": 2350.0, "front_static_camber_rad": -0.07, "rear_static_camber_rad": -0.07, "ride_height_m": 0.1, "front_downforce_n": 90860.0, "rear_downforce_n": 90860.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION
