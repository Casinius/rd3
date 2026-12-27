#!/usr/bin/env python3
"""Read-only join of captured constructor output, asset metadata and prototype overlay.
Writes audit artifacts only under this script's directory. No tuning is applied.
"""
import hashlib
import tomllib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ASSETS = ROOT / 'assets/rd3/baked'

def load(p):
    return json.loads(p.read_text())

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    top = load(ASSETS / 'manifest.json')
    proto = tomllib.loads((ROOT / 'vendor/rd3-core/data/vehicles.toml').read_text())['cars']
    baked = load(HERE / 'effective-baked.json')['cars']
    dec = load(HERE / 'effective-decompiled.json')['cars']
    assert baked == dec, 'baked/decompiled constructor outputs differ'
    byid = {r['car_id']: r for r in baked}
    assert len(byid) == len(top['cars']) == 66
    rows = []
    for entry in top['cars']:
        cid = entry['carId']
        raw = load(ASSETS / f'data/cars/{cid}.json')
        sim = (raw.get('simMech') or {}).get('named', {})
        active = sim if sim.get('mass_kg') is not None else raw['mech']['named']
        e = byid[cid]
        flags = ['NO_VERIFIED_REAL_ROAD_WHEEL_LOCK', 'CLASS_PRIORS_NOT_MEASURED_SUSPENSION']
        if len(entry['glbs']) > 1:
            flags.append('MULTIPLE_MODELS_SHARE_ONE_CAR_ID')
        if abs(e['effective']['wheelbase_m'] - 1.6) < 1e-5:
            flags.append('WHEELBASE_CLAMPED_TO_1_6_M')
        if e['tuning']['class'] == 'Formula' and cid not in ['45gt','60gp','80gp','90gp','fbmw','ffor','fjed','for1','for3','forw','fpau','goka','gtli','irlx','msv4','vigp']:
            flags.append('FORMULA_PRIORS_ON_NON_FORMULA_CANDIDATE')
        if cid in ['hc06','jtra','msv3','nicp','v8hp','v8su','doff','hs2k']:
            flags.append('PROTOTYPE_YEAR_OR_RACE_ROAD_IDENTITY_REQUIRES_REVALIDATION')
        if cid in ['hs2k','hnsx']:
            flags.append('CONFIRMED_WRONG_SUSPENSION_GEOMETRY')
        real = {k: None for k in ['model_year','specific_variant','front_wheel_lock_inner_deg','front_wheel_lock_outer_deg','steering_wheel_lock_to_lock_turns','steering_ratio','turning_diameter_m','spring_front_wheel_rate_n_m','spring_rear_wheel_rate_n_m','motion_ratio_front','motion_ratio_rear','damper_force_velocity_front','damper_force_velocity_rear','bump_travel_m','droop_travel_m','unsprung_mass_front_kg','unsprung_mass_rear_kg','front_weight_fraction','mass_kg','wheelbase_m','front_track_m','rear_track_m']}
        if cid in ['hs2k','hnsx']:
            real['suspension_front'] = real['suspension_rear'] = 'double_wishbone_coil_spring'
            real['suspension_evidence'] = ['S2000-AP1','S2000-AP2'] if cid == 'hs2k' else ['NSX-2005']
        else:
            real['suspension_front'] = real['suspension_rear'] = None
        if cid == 'hs2k':
            real['wheelbase_m'] = 2.4
            real['dimension_scope'] = 'stock AP1/AP2; confirm track conversion did not relocate axles'
        rows.append({'car_id': cid, 'asset_model_name': active.get('model_name'),
                     'asset_model_code': active.get('model_code'), 'asset_setup': active.get('setup_name'),
                     'models': [{'model': g['model'], 'path': g['path'], 'manifest_primary': g.get('primary', False)} for g in entry['glbs']],
                     'selected_dimensions_glb': entry['glbs'][0]['path'],
                     'identity_status': 'asset label only; exact year/market/race conversion not established',
                     'existing_prototype_claim_not_independent_evidence': proto.get(cid),
                     'raw_mech_named': raw['mech']['named'], 'raw_sim_mech_named': sim,
                     'active_mech_table': 'simMech' if active is sim else 'mech',
                     'prototype_override_layer': proto.get(cid), 'constructor_output': e,
                     'verified_real_data': real, 'flags': flags})
    manifest = {'schema_version': 1, 'audit_date': '2026-12-24', 'mode': 'read-only; proposed corrections not applied',
                'coverage': {'vehicle_ids': len(rows), 'model_glbs': sum(len(e['glbs']) for e in top['cars']),
                             'existing_prototype_entries': sum(1 for c in proto.values() if c.get('prototype')), 'constructor_exports_equal_across_asset_roots': True,
                             'real_road_wheel_lock_verified_ids': 0, 'all_real_vehicle_parameters_verified': False},
                'unknown_convention': 'null means not established, never substitute class prior as real data',
                'cars': rows}
    (HERE / 'inventory.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    lines = ['# 全车辆覆盖表', '', '覆盖所有 66 个车辆 ID。不是逐项真车认证：年份、市场和赛车改装版未确定的，一律保留未知。',
             '数值为当前核心构造器输出；轴距和轮距单位 m，角度单位 °。轮距是整距。方向角是正切均值等效单车角，不是每轮硬上限。',
             '悬挂缩写：DW=双叉臂，MP=麦弗逊，ML=多连杆，SA=整体桥，R=刚性。所有这些当前结构均来自类别先验（goka 单独刚性分支），不是原资产里的真实结构。', '',
             '| ID | 资产名称 / 模型 | 质量kg | 轴距 | 前/后轮距 | 等效限位 | 当前前/后结构 | 真车核验状态 |',
             '|---|---|---:|---:|---|---:|---|---|']
    short = {'DoubleWishbone': 'DW', 'MacPherson': 'MP', 'MultiLink': 'ML', 'SolidAxle': 'SA', 'Rigid': 'R'}
    for r in rows:
        e = r['constructor_output']['effective']
        geometry = '/'.join(short[a['geometry']] for a in e['axles'])
        state = '结构已证错误；精确版本未知' if r['car_id'] in ['hs2k', 'hnsx'] else '原型/版本及真实数值待核实'
        if r['car_id'] in ['45gt','doff','fpau','msv4','nicp','v8hp','v8su','jtra','msv3','typr','typ2','hc06']:
            state += '；见定向证据/条件候选'
        name = r['asset_model_name'] + ' / ' + ', '.join(g['model'] for g in r['models'])
        lines.append(f"| {r['car_id']} | {name} | {e['mass_kg']:.1f} | {e['wheelbase_m']:.3f} | {e['track_front_m']:.3f}/{e['track_rear_m']:.3f} | {e['max_steer_equivalent_deg']:.3f} | {geometry} | {state} |")
    (HERE / 'ALL_VEHICLES.md').write_text('\n'.join(lines) + '\n')
    paths = [ROOT/'vendor/rd3-core/src/tuning.rs', ROOT/'vendor/rd3-core/src/sim/vehicle.rs', ROOT/'vendor/rd3-core/src/sim/suspension/mod.rs', ROOT/'vendor/rd3-core/data/vehicles.toml', ASSETS/'manifest.json']
    hashes = {str(p.relative_to(ROOT)): digest(p) for p in paths}
    for p in sorted((ASSETS/'data/cars').glob('*.json')):
        hashes[str(p.relative_to(ROOT))] = digest(p)
    (HERE / 'input-sha256.json').write_text(json.dumps(hashes, indent=2) + '\n')
    print(json.dumps(manifest['coverage'], indent=2))

if __name__ == '__main__':
    main()
