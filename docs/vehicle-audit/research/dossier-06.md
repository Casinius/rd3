# Vehicle research dossier — batch 06

Cars in this batch (8): gttu, haat, hira, hlaw, hral, htrx, irlx, mgra

Read this file plus `docs/vehicle-audit/README.md`, `docs/vehicle-audit/sources/` and `vendor/rd3-core/data/vehicles.toml` as needed. Values below are current game/derived values, NOT evidence.

## gttu
- 资产模型名/代号/设置: Koenig 360TRACK / K360 / Standard
- GLB 模型: 360 (cars/gttu/360.glb), DIA (cars/gttu/DIA.glb), GGT (cars/gttu/GGT.glb)
- 当前 mech 数据: `{"model_name": "Koenig 360TRACK", "model_code": "K360", "setup_name": "Standard", "engine_torque_nm": 383.830994, "mass_kg": 1090.0, "wheelbase_mm": 2217.820068, "front_track_width_mm": 2029.609985, "front_left_wheel_x_m": -0.92, "front_spring_rate_n_per_mm": 1128.0, "rear_spring_rate_n_per_mm": 810.0, "front_arb_stiffness": 3450.0, "rear_arb_stiffness": 3450.0, "front_static_camber_rad": -0.08, "rear_static_camber_rad": -0.08, "ride_height_m": 0.22, "front_downforce_n": 105000.0, "rear_downforce_n": 105000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## haat
- 资产模型名/代号/设置: Honda Arial AtomTRACK PRO SIM / Atom / Standard
- GLB 模型: ATM (cars/haat/ATM.glb)
- 当前 mech 数据: `{"model_name": "Honda Arial AtomTRACK PRO SIM", "model_code": "Atom", "setup_name": "Standard", "engine_torque_nm": 172.141098, "mass_kg": 500.0, "wheelbase_mm": 547.753052, "front_track_width_mm": 466.733032, "front_left_wheel_x_m": -0.915, "front_spring_rate_n_per_mm": 610.0, "rear_spring_rate_n_per_mm": 620.0, "front_arb_stiffness": 1500.0, "rear_arb_stiffness": 1500.0, "front_static_camber_rad": -0.07, "rear_static_camber_rad": -0.07, "ride_height_m": 0.08, "front_downforce_n": 75000.0, "rear_downforce_n": 75000.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## hira
- 资产模型名/代号/设置: Auddi QuattroRALLY / AudiQt / Standard
- GLB 模型: AQT (cars/hira/AQT.glb)
- 当前 mech 数据: `{"model_name": "Auddi QuattroRALLY", "model_code": "AudiQt", "setup_name": "Standard", "engine_torque_nm": 620.0, "mass_kg": 1165.0, "wheelbase_mm": 1992.630005, "front_track_width_mm": 1812.449951, "front_left_wheel_x_m": -0.93, "front_spring_rate_n_per_mm": 690.0, "rear_spring_rate_n_per_mm": 2580.0, "front_arb_stiffness": 3600.0, "rear_arb_stiffness": 3650.0, "front_static_camber_rad": -0.14, "rear_static_camber_rad": -0.14, "ride_height_m": 0.2, "front_downforce_n": 65500.0, "rear_downforce_n": 65500.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION

## hlaw
- 资产模型名/代号/设置: Honda Lawnmower TRACK / Lawn / Standard
- GLB 模型: LAW (cars/hlaw/LAW.glb)
- 当前 mech 数据: `{"model_name": "Honda Lawnmower TRACK", "model_code": "Lawn", "setup_name": "Standard", "engine_torque_nm": 200.0, "mass_kg": 400.0, "wheelbase_mm": 1000.0, "front_track_width_mm": 800.0, "front_left_wheel_x_m": -0.915, "front_spring_rate_n_per_mm": 250.0, "rear_spring_rate_n_per_mm": 250.0, "front_arb_stiffness": 2287.0, "rear_arb_stiffness": 2287.0, "front_static_camber_rad": -0.12, "rear_static_camber_rad": -0.12, "ride_height_m": 0.1, "front_downforce_n": 99710.0, "rear_downforce_n": 99710.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## hral
- 资产模型名/代号/设置: Lancia StratosRALLY / Stratos / Standard
- GLB 模型: STR (cars/hral/STR.glb)
- 当前 mech 数据: `{"model_name": "Lancia StratosRALLY", "model_code": "Stratos", "setup_name": "Standard", "engine_torque_nm": 278.437012, "mass_kg": 895.0, "wheelbase_mm": 1309.219971, "front_track_width_mm": 1163.02002, "front_left_wheel_x_m": -0.88, "front_spring_rate_n_per_mm": 650.0, "rear_spring_rate_n_per_mm": 845.0, "front_arb_stiffness": 2200.0, "rear_arb_stiffness": 2200.0, "front_static_camber_rad": -0.14, "rear_static_camber_rad": -0.14, "ride_height_m": 0.2, "front_downforce_n": 54060.0, "rear_downforce_n": 54060.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## htrx
- 资产模型名/代号/设置: Honda QuadDIRT PRO SIM / Quad / Standard
- GLB 模型: QAD (cars/htrx/QAD.glb)
- 当前 mech 数据: `{"model_name": "Honda QuadDIRT PRO SIM", "model_code": "Quad", "setup_name": "Standard", "engine_torque_nm": 40.0, "mass_kg": 250.0, "wheelbase_mm": 200.0, "front_track_width_mm": 150.0, "front_left_wheel_x_m": -0.531, "front_spring_rate_n_per_mm": 164.339999, "rear_spring_rate_n_per_mm": 134.459991, "front_arb_stiffness": 290.0, "rear_arb_stiffness": 290.0, "front_static_camber_rad": -0.15, "rear_static_camber_rad": -0.15, "ride_height_m": 0.1, "front_downforce_n": 8200.0, "rear_downforce_n": 8200.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, WHEELBASE_CLAMPED_TO_1_6_M, FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE

## irlx
- 资产模型名/代号/设置: Dallara IRLOVAL PRO SIM / Dallara / Standard
- GLB 模型: GEF (cars/irlx/GEF.glb), INF (cars/irlx/INF.glb)
- 当前 mech 数据: `{"model_name": "Dallara IRLOVAL PRO SIM", "model_code": "Dallara", "setup_name": "Standard", "engine_torque_nm": 223.453995, "mass_kg": 695.0, "wheelbase_mm": 1265.810059, "front_track_width_mm": 1111.949951, "front_left_wheel_x_m": -0.94, "front_spring_rate_n_per_mm": 1560.0, "rear_spring_rate_n_per_mm": 1850.0, "front_arb_stiffness": 1893.449951, "rear_arb_stiffness": 1893.449951, "front_static_camber_rad": -0.04, "rear_static_camber_rad": -0.04, "ride_height_m": 0.06, "front_downforce_n": 78595.796875, "rear_downforce_n": 78595.796875}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION, MULTIPLE_MODELS_SHARE_ONE_CAR_ID, WHEELBASE_CLAMPED_TO_1_6_M

## mgra
- 资产模型名/代号/设置: MG Rally Car RALLY / MgRally / Standard
- GLB 模型: MGZ (cars/mgra/MGZ.glb)
- 当前 mech 数据: `{"model_name": "MG Rally Car RALLY", "model_code": "MgRally", "setup_name": "Standard", "engine_torque_nm": 418.97699, "mass_kg": 1000.0, "wheelbase_mm": 1455.27002, "front_track_width_mm": 1307.189941, "front_left_wheel_x_m": -0.965, "front_spring_rate_n_per_mm": 875.0, "rear_spring_rate_n_per_mm": 1350.0, "front_arb_stiffness": 1550.0, "rear_arb_stiffness": 1150.0, "front_static_camber_rad": -0.14, "rear_static_camber_rad": -0.14, "ride_height_m": 0.31, "front_downforce_n": 30700.0, "rear_downforce_n": 40700.0}`
- 当前 vehicles.toml 配置: `{}`
- 当前审计标记: NO_VERIFIED_REAL_ROAD_WHEEL_LOCK, CLASS_PRIORS_NOT_MEASURED_SUSPENSION
