# Vehicle research dossier — batch 07

Cars in this batch (8): mgre, msv0, msv1, msv2, mtru, musc, pada, pcch

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## mgre
- 资产模型名/代号/设置: MGXPowerTRACK / XPower / Standard
- GLB 模型: SVR (cars/mgre/SVR.glb)
- 当前 mech 数据: `{"model_name": "MGXPowerTRACK", "model_code": "XPower", "setup_name": "Standard", "engine_torque_nm": 750.0, "mass_kg": 1500.0, "wheelbase_mm": 2750.0, "front_track_width_mm": 2000.0, "front_left_wheel_x_m": -0.95, "front_spring_rate_n_per_mm": 1235.0, "rear_spring_rate_n_per_mm": 745.0, "front_arb_stiffness": 3120.0, "rear_arb_stiffness": 3120.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.285, "front_downforce_n": 66000.0, "rear_downforce_n": 66000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## msv0
- 资产模型名/代号/设置: Renault Clio Racing TRACK / ClioR / Standard
- GLB 模型: RCL (cars/msv0/RCL.glb)
- 当前 mech 数据: `{"model_name": "Renault Clio Racing TRACK", "model_code": "ClioR", "setup_name": "Standard", "engine_torque_nm": 420.0, "mass_kg": 1050.0, "wheelbase_mm": 2150.0, "front_track_width_mm": 1900.0, "front_left_wheel_x_m": -0.915, "front_spring_rate_n_per_mm": 585.0, "rear_spring_rate_n_per_mm": 574.0, "front_arb_stiffness": 3150.0, "rear_arb_stiffness": 3150.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.12, "ride_height_m": 0.28, "front_downforce_n": 77500.0, "rear_downforce_n": 67500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## msv1
- 资产模型名/代号/设置: Caterham 7TRACK / C7 / Standard
- GLB 模型: CT7 (cars/msv1/CT7.glb)
- 当前 mech 数据: `{"model_name": "Caterham 7TRACK", "model_code": "C7", "setup_name": "Standard", "engine_torque_nm": 256.0, "mass_kg": 510.0, "wheelbase_mm": 590.0, "front_track_width_mm": 480.0, "front_left_wheel_x_m": -0.835, "front_spring_rate_n_per_mm": 504.899998, "rear_spring_rate_n_per_mm": 413.099976, "front_arb_stiffness": 945.0, "rear_arb_stiffness": 945.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.2, "front_downforce_n": 33000.0, "rear_downforce_n": 33000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## msv2
- 资产模型名/代号/设置: JP1 TRACK / PJaguar / Standard
- GLB 模型: PJA (cars/msv2/PJA.glb)
- 当前 mech 数据: `{"model_name": "JP1 TRACK", "model_code": "PJaguar", "setup_name": "Standard", "engine_torque_nm": 244.755005, "mass_kg": 800.0, "wheelbase_mm": 1800.310059, "front_track_width_mm": 1270.5, "front_left_wheel_x_m": -0.87, "front_spring_rate_n_per_mm": 891.999996, "rear_spring_rate_n_per_mm": 747.999939, "front_arb_stiffness": 3040.0, "rear_arb_stiffness": 3040.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.05, "front_downforce_n": 70000.0, "rear_downforce_n": 70000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## mtru
- 资产模型名/代号/设置: Monster Truck DIRT PRO SIM / Monster / Standard
- GLB 模型: MON (cars/mtru/MON.glb)
- 当前 mech 数据: `{"model_name": "Monster Truck DIRT PRO SIM", "model_code": "Monster", "setup_name": "Standard", "engine_torque_nm": 3250.0, "mass_kg": 2450.0, "wheelbase_mm": 8229.760742, "front_track_width_mm": 8115.520508, "front_left_wheel_x_m": -1.0, "front_spring_rate_n_per_mm": 4500.0, "rear_spring_rate_n_per_mm": 6500.0, "front_arb_stiffness": 3000.0, "rear_arb_stiffness": 3000.0, "front_static_camber_rad": -0.4, "rear_static_camber_rad": -0.4, "ride_height_m": 0.35, "front_downforce_n": 50000.0, "rear_downforce_n": 50000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## musc
- 资产模型名/代号/设置: Pontiac Firebird TRACK / Firebird / Standard
- GLB 模型: BGS (cars/musc/BGS.glb), PFB (cars/musc/PFB.glb)
- 当前 mech 数据: `{"model_name": "Pontiac Firebird TRACK", "model_code": "Firebird", "setup_name": "Standard", "engine_torque_nm": 550.0, "mass_kg": 2100.0, "wheelbase_mm": 3050.0, "front_track_width_mm": 2780.0, "front_left_wheel_x_m": -0.935, "front_spring_rate_n_per_mm": 1320.0, "rear_spring_rate_n_per_mm": 1120.0, "front_arb_stiffness": 2250.0, "rear_arb_stiffness": 2250.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.24, "front_downforce_n": 28500.0, "rear_downforce_n": 52500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## pada
- 资产模型名/代号/设置: Nissan Dakar Pickup DIRT PRO SIM / Dakar / Standard
- GLB 模型: NPU (cars/pada/NPU.glb)
- 当前 mech 数据: `{"model_name": "Nissan Dakar Pickup DIRT PRO SIM", "model_code": "Dakar", "setup_name": "Standard", "engine_torque_nm": 1150.0, "mass_kg": 1820.0, "wheelbase_mm": 2850.0, "front_track_width_mm": 2525.669922, "front_left_wheel_x_m": -0.88, "front_spring_rate_n_per_mm": 1801.799991, "rear_spring_rate_n_per_mm": 1474.199951, "front_arb_stiffness": 2200.0, "rear_arb_stiffness": 2200.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.12, "ride_height_m": 0.3, "front_downforce_n": 45000.0, "rear_downforce_n": 45000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## pcch
- 资产模型名/代号/设置: Caterham 7TRACK / C7 / Standard
- GLB 模型: CT7 (cars/pcch/CT7.glb)
- 当前 mech 数据: `{"model_name": "Caterham 7TRACK", "model_code": "C7", "setup_name": "Standard", "engine_torque_nm": 256.0, "mass_kg": 510.0, "wheelbase_mm": 590.0, "front_track_width_mm": 480.0, "front_left_wheel_x_m": -0.835, "front_spring_rate_n_per_mm": 504.899998, "rear_spring_rate_n_per_mm": 413.099976, "front_arb_stiffness": 945.0, "rear_arb_stiffness": 945.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.2, "front_downforce_n": 33000.0, "rear_downforce_n": 33000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE
