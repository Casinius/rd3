# Vehicle research dossier — batch 08

Cars in this batch (8): pjp1, ralx, rccu, sech, spri, srai, stru, test

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## pjp1
- 资产模型名/代号/设置: JP1 TRACK / PJaguar / Standard
- GLB 模型: PJA (cars/pjp1/PJA.glb)
- 当前 mech 数据: `{"model_name": "JP1 TRACK", "model_code": "PJaguar", "setup_name": "Standard", "engine_torque_nm": 244.755005, "mass_kg": 800.0, "wheelbase_mm": 1800.310059, "front_track_width_mm": 1270.5, "front_left_wheel_x_m": -0.87, "front_spring_rate_n_per_mm": 891.999996, "rear_spring_rate_n_per_mm": 747.999939, "front_arb_stiffness": 3040.0, "rear_arb_stiffness": 3040.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.05, "front_downforce_n": 70000.0, "rear_downforce_n": 70000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## ralx
- 资产模型名/代号/设置: Renault Sport Clio V6DIRT PRO SIM / ClioV6 / Standard
- GLB 模型: RCR (cars/ralx/RCR.glb)
- 当前 mech 数据: `{"model_name": "Renault Sport Clio V6DIRT PRO SIM", "model_code": "ClioV6", "setup_name": "Standard", "engine_torque_nm": 480.0, "mass_kg": 1480.0, "wheelbase_mm": 2076.0, "front_track_width_mm": 1820.0, "front_left_wheel_x_m": -0.915, "front_spring_rate_n_per_mm": 840.0, "rear_spring_rate_n_per_mm": 970.0, "front_arb_stiffness": 1510.0, "rear_arb_stiffness": 1910.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.16, "ride_height_m": 0.33, "front_downforce_n": 49710.0, "rear_downforce_n": 59710.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## rccu
- 资产模型名/代号/设置: Renault Clio Racing TRACK / ClioR / Standard
- GLB 模型: RCL (cars/rccu/RCL.glb)
- 当前 mech 数据: `{"model_name": "Renault Clio Racing TRACK", "model_code": "ClioR", "setup_name": "Standard", "engine_torque_nm": 420.0, "mass_kg": 1050.0, "wheelbase_mm": 2150.0, "front_track_width_mm": 1900.0, "front_left_wheel_x_m": -0.915, "front_spring_rate_n_per_mm": 585.0, "rear_spring_rate_n_per_mm": 574.0, "front_arb_stiffness": 3150.0, "rear_arb_stiffness": 3150.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.12, "ride_height_m": 0.28, "front_downforce_n": 77500.0, "rear_downforce_n": 67500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## sech
- 资产模型名/代号/设置: Suburu Impreza Group N10 TRACK PRO SIM / SubaruN10 / Standard
- GLB 模型: E4T (cars/sech/E4T.glb), E8T (cars/sech/E8T.glb), N1T (cars/sech/N1T.glb), S2T (cars/sech/S2T.glb)
- 当前 mech 数据: `{"model_name": "Suburu Impreza Group N10 TRACK PRO SIM", "model_code": "SubaruN10", "setup_name": "Standard", "engine_torque_nm": 1350.0, "mass_kg": 1360.0, "wheelbase_mm": 2160.0, "front_track_width_mm": 1780.0, "front_left_wheel_x_m": -0.885, "front_spring_rate_n_per_mm": 1550.0, "rear_spring_rate_n_per_mm": 1020.0, "front_arb_stiffness": 2950.0, "rear_arb_stiffness": 2950.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.28, "front_downforce_n": 58500.0, "rear_downforce_n": 58500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## spri
- 资产模型名/代号/设置: Sprint CarDIRT OVAL PRO SIM / Sprint / Standard
- GLB 模型: WSC (cars/spri/WSC.glb)
- 当前 mech 数据: `{"model_name": "Sprint CarDIRT OVAL PRO SIM", "model_code": "Sprint", "setup_name": "Standard", "engine_torque_nm": 1000.0, "mass_kg": 1200.0, "wheelbase_mm": 1550.0, "front_track_width_mm": 1350.0, "front_left_wheel_x_m": -0.975, "front_spring_rate_n_per_mm": 1187.999994, "rear_spring_rate_n_per_mm": 971.999939, "front_arb_stiffness": 3200.0, "rear_arb_stiffness": 3200.0, "front_static_camber_rad": -0.9, "rear_static_camber_rad": -0.9, "ride_height_m": 0.21, "front_downforce_n": 76000.0, "rear_downforce_n": 106000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M

## srai
- 资产模型名/代号/设置: Mini Buggy Fictional DIRT / Buggy / Standard
- GLB 模型: SFR (cars/srai/SFR.glb)
- 当前 mech 数据: `{"model_name": "Mini Buggy Fictional DIRT", "model_code": "Buggy", "setup_name": "Standard", "engine_torque_nm": 150.0, "mass_kg": 400.0, "wheelbase_mm": 650.0, "front_track_width_mm": 590.0, "front_left_wheel_x_m": -0.91, "front_spring_rate_n_per_mm": 950.0, "rear_spring_rate_n_per_mm": 650.0, "front_arb_stiffness": 1850.0, "rear_arb_stiffness": 550.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.35, "front_downforce_n": 25800.0, "rear_downforce_n": 15500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## stru
- 资产模型名/代号/设置: STRANNA TRACK PRO SIM / STruck / Standard
- GLB 模型: SPT (cars/stru/SPT.glb)
- 当前 mech 数据: `{"model_name": "STRANNA TRACK PRO SIM", "model_code": "STruck", "setup_name": "Standard", "engine_torque_nm": 4950.0, "mass_kg": 3640.0, "wheelbase_mm": 7100.0, "front_track_width_mm": 4850.0, "front_left_wheel_x_m": -0.88, "front_spring_rate_n_per_mm": 3890.0, "rear_spring_rate_n_per_mm": 2250.0, "front_arb_stiffness": 4550.0, "rear_arb_stiffness": 4500.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.32, "front_downforce_n": 96000.0, "rear_downforce_n": 126000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## test
- 资产模型名/代号/设置: DTM C Klasse / Mercdtm / Standard
- GLB 模型: CKL (cars/test/CKL.glb)
- 当前 mech 数据: `{"model_name": "DTM C Klasse", "model_code": "Mercdtm", "setup_name": "Standard", "engine_torque_nm": 417.242004, "mass_kg": 1180.0, "wheelbase_mm": 2188.379883, "front_track_width_mm": 2026.97998, "front_left_wheel_x_m": -0.905, "front_spring_rate_n_per_mm": 1950.0, "rear_spring_rate_n_per_mm": 1550.0, "front_arb_stiffness": 2700.0, "rear_arb_stiffness": 2700.0, "front_static_camber_rad": -0.08, "rear_static_camber_rad": -0.08, "ride_height_m": 0.16, "front_downforce_n": 126000.0, "rear_downforce_n": 126000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION
