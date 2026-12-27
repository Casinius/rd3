# Vehicle research dossier — batch 04

Cars in this batch (8): 90gp, bgtx, ctru, dist, dodg, dtmx, ecir, fbmw

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## 90gp
- 资产模型名/代号/设置: FW 18TRACK / FW18 / Standard
- GLB 模型: F18 (cars/90gp/F18.glb)
- 当前 mech 数据: `{"model_name": "FW 18TRACK", "model_code": "FW18", "setup_name": "Standard", "engine_torque_nm": 250.0, "mass_kg": 900.0, "wheelbase_mm": 2015.0, "front_track_width_mm": 975.0, "front_left_wheel_x_m": -1.01, "front_spring_rate_n_per_mm": 2150.0, "rear_spring_rate_n_per_mm": 2450.0, "front_arb_stiffness": 3800.0, "rear_arb_stiffness": 3800.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.1, "front_downforce_n": 69000.0, "rear_downforce_n": 69000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## bgtx
- 资产模型名/代号/设置: Vaux VX220 TRACK PRO SIM / VX220 / Standard
- GLB 模型: C5R (cars/bgtx/C5R.glb), CC5 (cars/bgtx/CC5.glb), GTR (cars/bgtx/GTR.glb), M12 (cars/bgtx/M12.glb), MA8 (cars/bgtx/MA8.glb), MAN (cars/bgtx/MAN.glb), MMT (cars/bgtx/MMT.glb), MNR (cars/bgtx/MNR.glb), T4R (cars/bgtx/T4R.glb), VX2 (cars/bgtx/VX2.glb)
- 当前 mech 数据: `{"model_name": "Vaux VX220 TRACK PRO SIM", "model_code": "VX220", "setup_name": "Standard", "engine_torque_nm": 480.0, "mass_kg": 950.0, "wheelbase_mm": 1786.0, "front_track_width_mm": 1488.0, "front_left_wheel_x_m": -0.965, "front_spring_rate_n_per_mm": 1010.0, "rear_spring_rate_n_per_mm": 725.0, "front_arb_stiffness": 2300.0, "rear_arb_stiffness": 2300.0, "front_static_camber_rad": -0.07, "rear_static_camber_rad": -0.07, "ride_height_m": 0.28, "front_downforce_n": 75000.0, "rear_downforce_n": 75000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## ctru
- 资产模型名/代号/设置: CraftsmanOVAL PRO SIM / Craft / Standard
- GLB 模型: DCT (cars/ctru/DCT.glb)
- 当前 mech 数据: `{"model_name": "CraftsmanOVAL PRO SIM", "model_code": "Craft", "setup_name": "Standard", "engine_torque_nm": 778.953003, "mass_kg": 1650.0, "wheelbase_mm": 3839.929932, "front_track_width_mm": 3557.360107, "front_left_wheel_x_m": -1.02, "front_spring_rate_n_per_mm": 1150.0, "rear_spring_rate_n_per_mm": 920.0, "front_arb_stiffness": 3200.0, "rear_arb_stiffness": 3200.0, "front_static_camber_rad": -0.1, "rear_static_camber_rad": -0.1, "ride_height_m": 0.23, "front_downforce_n": 75000.0, "rear_downforce_n": 115000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## dist
- 资产模型名/代号/设置: Pontiac Firebird TrackDIRT OVAL PRO SIM / Firebird / Standard
- GLB 模型: BGS (cars/dist/BGS.glb), PFB (cars/dist/PFB.glb)
- 当前 mech 数据: `{"model_name": "Pontiac Firebird TrackDIRT OVAL PRO SIM", "model_code": "Firebird", "setup_name": "Standard", "engine_torque_nm": 550.0, "mass_kg": 2100.0, "wheelbase_mm": 3050.0, "front_track_width_mm": 2780.0, "front_left_wheel_x_m": -0.935, "front_spring_rate_n_per_mm": 985.0, "rear_spring_rate_n_per_mm": 1020.0, "front_arb_stiffness": 2850.0, "rear_arb_stiffness": 2850.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.12, "ride_height_m": 0.145, "front_downforce_n": 55500.0, "rear_downforce_n": 55500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## dodg
- 资产模型名/代号/设置: Dodge Charger OVAL / Charger / Standard
- GLB 模型: DCH (cars/dodg/DCH.glb)
- 当前 mech 数据: `{"model_name": "Dodge Charger OVAL", "model_code": "Charger", "setup_name": "Standard", "engine_torque_nm": 600.0, "mass_kg": 1575.0, "wheelbase_mm": 3250.0, "front_track_width_mm": 2850.0, "front_left_wheel_x_m": -1.01, "front_spring_rate_n_per_mm": 1896.0, "rear_spring_rate_n_per_mm": 1420.0, "front_arb_stiffness": 2145.0, "rear_arb_stiffness": 2145.0, "front_static_camber_rad": -0.06, "rear_static_camber_rad": -0.08, "ride_height_m": 0.27, "front_downforce_n": 125000.0, "rear_downforce_n": 155000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## dtmx
- 资产模型名/代号/设置: DTM A4 / AudiA4 / Standard
- GLB 模型: A4D (cars/dtmx/A4D.glb), CKL (cars/dtmx/CKL.glb), VEC (cars/dtmx/VEC.glb)
- 当前 mech 数据: `{"model_name": "DTM A4", "model_code": "AudiA4", "setup_name": "Standard", "engine_torque_nm": 417.242004, "mass_kg": 1180.0, "wheelbase_mm": 2188.379883, "front_track_width_mm": 2026.97998, "front_left_wheel_x_m": -0.905, "front_spring_rate_n_per_mm": 1950.0, "rear_spring_rate_n_per_mm": 1550.0, "front_arb_stiffness": 2700.0, "rear_arb_stiffness": 2700.0, "front_static_camber_rad": -0.08, "rear_static_camber_rad": -0.08, "ride_height_m": 0.16, "front_downforce_n": 126000.0, "rear_downforce_n": 126000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID

## ecir
- 资产模型名/代号/设置: Renault Sport Clio V6TRACK PRO SIM / ClioV6 / Standard
- GLB 模型: RCS (cars/ecir/RCS.glb)
- 当前 mech 数据: `{"model_name": "Renault Sport Clio V6TRACK PRO SIM", "model_code": "ClioV6", "setup_name": "Standard", "engine_torque_nm": 480.0, "mass_kg": 1480.0, "wheelbase_mm": 2076.0, "front_track_width_mm": 1820.0, "front_left_wheel_x_m": -0.915, "front_spring_rate_n_per_mm": 840.0, "rear_spring_rate_n_per_mm": 970.0, "front_arb_stiffness": 2287.0, "rear_arb_stiffness": 2287.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.12, "ride_height_m": 0.25, "front_downforce_n": 99710.0, "rear_downforce_n": 99710.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## fbmw
- 资产模型名/代号/设置: Formula BMWTRACK PRO SIM / FBMW / Standard
- GLB 模型: FBM (cars/fbmw/FBM.glb)
- 当前 mech 数据: `{"model_name": "Formula BMWTRACK PRO SIM", "model_code": "FBMW", "setup_name": "Standard", "engine_torque_nm": 176.349365, "mass_kg": 545.0, "wheelbase_mm": 828.347412, "front_track_width_mm": 726.975281, "front_left_wheel_x_m": -0.87, "front_spring_rate_n_per_mm": 755.999967, "rear_spring_rate_n_per_mm": 324.0, "front_arb_stiffness": 3350.0, "rear_arb_stiffness": 3350.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.12, "ride_height_m": 0.08, "front_downforce_n": 41000.0, "rear_downforce_n": 41000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M
