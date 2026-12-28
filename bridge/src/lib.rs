//! Narrow, versioned C ABI. All handles are owned by the creating thread.
//! Invalid/dangling foreign pointers remain caller errors; panics never unwind into C++.
use rd3_core::{
    assets::{AssetRoot, TrackData},
    pack::{PackError, PackRoot},
    racing::{DriveMode, DriveSession},
    sim::{Vehicle, VehicleInput},
};
use std::{
    cell::RefCell,
    ffi::{CStr, CString, c_char},
    panic::{AssertUnwindSafe, catch_unwind},
    path::Path,
    ptr,
};

mod race;
pub use race::*;

const OK: i32 = 0;
const ERROR: i32 = -1;
const PANIC: i32 = -2;
thread_local! { static LAST_ERROR: RefCell<CString> = RefCell::new(CString::default()); }

fn error(message: impl ToString) {
    let text = message.to_string().replace('\0', "?");
    LAST_ERROR.with(|e| *e.borrow_mut() = CString::new(text).unwrap());
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rd3Input {
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub handbrake: f32,
    pub shift_up: u32,
    pub shift_down: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Rd3Snapshot {
    pub position: [f32; 3],
    /// Quaternion order is x,y,z,w; rbfx constructor takes w,x,y,z.
    pub rotation: [f32; 4],
    pub velocity: [f32; 3],
    pub speed_mps: f32,
    pub rpm: f32,
    pub wheel_spin: [f32; 4],
    pub wheel_steer: [f32; 4],
    pub wheel_compression: [f32; 4],
    pub gear: i32,
    pub completed_laps: u32,
}

/// Effective core geometry; deliberately does not invent a steering-wheel ratio.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Rd3SteeringInfo {
    pub max_reference_rad: f32,
    pub full_right_fl_rad: f32,
    pub full_right_fr_rad: f32,
    pub wheelbase_m: f32,
    pub front_track_m: f32,
}

#[unsafe(no_mangle)]
pub extern "C" fn rd3_steering_info_size() -> usize {
    size_of::<Rd3SteeringInfo>()
}

/// Read per-car steering geometry without loading a track or advancing physics.
/// # Safety
/// Strings must be live NUL-terminated UTF-8; out must be writable and disjoint.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_car_steering_info(
    root: *const c_char,
    car_id: *const c_char,
    out: *mut Rd3SteeringInfo,
) -> i32 {
    if root.is_null() || car_id.is_null() || out.is_null() {
        error("null steering info argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<_, String> {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let id = unsafe { CStr::from_ptr(car_id) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let vehicle = load_vehicle_any(root, id)?;
        let params = vehicle.params();
        let (fl, fr) = params.front_wheel_steer(1.0);
        Ok(Rd3SteeringInfo {
            max_reference_rad: params.max_steer_rad,
            full_right_fl_rad: fl,
            full_right_fr_rad: fr,
            wheelbase_m: params.wheelbase_m,
            front_track_m: 2.0 * params.half_track_front_m,
        })
    }));
    match result {
        Ok(Ok(info)) => {
            unsafe {
                out.write(info);
            }
            OK
        }
        Ok(Err(message)) => {
            error(message);
            ERROR
        }
        Err(_) => {
            error("panic while reading steering info");
            PANIC
        }
    }
}

/// Report whether an asset pack declares both the given track and car IDs.
/// With layered packs, track and car may come from different layers.
/// Returns 1 when both are present, 0 when either is absent, and ERROR on invalid input.
/// # Safety
/// Strings must be live NUL-terminated UTF-8; root must be a pack directory/list.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_pack_has(
    root: *const c_char,
    track_id: *const c_char,
    car_id: *const c_char,
) -> i32 {
    if root.is_null() || track_id.is_null() || car_id.is_null() {
        error("null pack membership argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<bool, String> {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let track_id = unsafe { CStr::from_ptr(track_id) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let car_id = unsafe { CStr::from_ptr(car_id) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let packs = pack_roots(root)?.ok_or_else(|| "asset root is not an asset pack".to_string())?;
        Ok(
            packs.iter().any(|pack| pack.track_ids().any(|id| id == track_id))
                && packs.iter().any(|pack| pack.car_ids().any(|id| id == car_id)),
        )
    }));
    match result {
        Ok(Ok(true)) => 1,
        Ok(Ok(false)) => 0,
        Ok(Err(message)) => {
            error(message);
            ERROR
        }
        Err(_) => {
            error("panic while checking asset pack");
            PANIC
        }
    }
}

/// Write a pack car's optional `model.glb` path to `out`.
/// Returns 1 when a model exists, 0 when no layer declares one, ERROR otherwise.
/// # Safety
/// All strings must be live NUL-terminated UTF-8; out must be writable for `capacity` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_pack_car_model(
    root: *const c_char,
    car_id: *const c_char,
    out: *mut c_char,
    capacity: usize,
) -> i32 {
    if root.is_null() || car_id.is_null() || out.is_null() || capacity == 0 {
        error("null or empty pack model argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<bool, String> {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let id = unsafe { CStr::from_ptr(car_id) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let packs = pack_roots(root)?.ok_or_else(|| "asset root is not an asset pack".to_string())?;
        for pack in packs {
            match pack.car_model_path(id) {
                Ok(Some(path)) => {
                    let text = path
                        .to_str()
                        .ok_or_else(|| format!("model path is not UTF-8: {}", path.display()))?;
                    let bytes = text.as_bytes();
                    if bytes.len() + 1 > capacity {
                        return Err(format!(
                            "model path buffer too small ({} bytes needed)",
                            bytes.len() + 1
                        ));
                    }
                    unsafe {
                        ptr::copy_nonoverlapping(bytes.as_ptr(), out as *mut u8, bytes.len());
                        *out.add(bytes.len()) = 0;
                    }
                    return Ok(true);
                }
                Ok(None) | Err(PackError::CarNotFound { .. }) => continue,
                Err(e) => return Err(e.to_string()),
            }
        }
        Ok(false)
    }));
    match result {
        Ok(Ok(true)) => 1,
        Ok(Ok(false)) => 0,
        Ok(Err(message)) => {
            error(message);
            ERROR
        }
        Err(_) => {
            error("panic while resolving pack car model");
            PANIC
        }
    }
}

/// Write the vertical offset between a pack car's model origin and CG to `out`.
/// Returns 1 when a layer declares the car, 0 when no layer declares it, ERROR otherwise.
/// # Safety
/// All strings must be live NUL-terminated UTF-8; out must be writable for one f32.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_pack_car_body_drop(
    root: *const c_char,
    car_id: *const c_char,
    out: *mut f32,
) -> i32 {
    if root.is_null() || car_id.is_null() || out.is_null() {
        error("null pack car body drop argument");
        return ERROR;
    }
    unsafe {
        *out = 0.0;
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<bool, String> {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let id = unsafe { CStr::from_ptr(car_id) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let packs = pack_roots(root)?.ok_or_else(|| "asset root is not an asset pack".to_string())?;
        for pack in packs {
            match pack.car_body_drop(id) {
                Ok(value) => {
                    unsafe {
                        *out = value;
                    }
                    return Ok(true);
                }
                Err(PackError::CarNotFound { .. }) => continue,
                Err(e) => return Err(e.to_string()),
            }
        }
        Ok(false)
    }));
    match result {
        Ok(Ok(true)) => 1,
        Ok(Ok(false)) => 0,
        Ok(Err(message)) => {
            error(message);
            ERROR
        }
        Err(_) => {
            error("panic while resolving pack car body drop");
            PANIC
        }
    }
}

/// Write newline-separated car IDs from all pack layers to `out`.
/// Returns the number of bytes written (excluding NUL), or ERROR.
/// # Safety
/// root must be live NUL-terminated UTF-8; out must be writable for `capacity` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_pack_car_ids(
    root: *const c_char,
    out: *mut c_char,
    capacity: usize,
) -> i32 {
    if root.is_null() || out.is_null() || capacity == 0 {
        error("null or empty pack car list argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<usize, String> {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let packs = pack_roots(root)?.ok_or_else(|| "asset root is not an asset pack".to_string())?;
        let mut ids: Vec<&str> = Vec::new();
        for pack in &packs {
            for id in pack.car_ids() {
                if !ids.contains(&id) {
                    ids.push(id);
                }
            }
        }
        let joined = ids.join("\n");
        let bytes = joined.as_bytes();
        if bytes.len() + 1 > capacity {
            return Err(format!(
                "car id list buffer too small ({} bytes needed)",
                bytes.len() + 1
            ));
        }
        unsafe {
            ptr::copy_nonoverlapping(bytes.as_ptr(), out as *mut u8, bytes.len());
            *out.add(bytes.len()) = 0;
        }
        Ok(bytes.len())
    }));
    match result {
        Ok(Ok(len)) => i32::try_from(len).unwrap_or(ERROR),
        Ok(Err(message)) => {
            error(message);
            ERROR
        }
        Err(_) => {
            error("panic while listing pack cars");
            PANIC
        }
    }
}

const MAX_CAR_PRIMITIVES: usize = 512;
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Rd3CarModelLayout {
    pub body_count: u32,
    pub wheel_offsets: [u32; 5],
    pub wheel_count: u32,
    pub body_drop_guess: f32,
    pub wheel_mount_y: [f32; 4],
    pub suspension_rest_length: [f32; 4],
    pub fallback_wheel_centers: [f32; 12],
    pub body_primitives: [u32; MAX_CAR_PRIMITIVES],
    pub wheel_primitives: [u32; MAX_CAR_PRIMITIVES],
}
impl Default for Rd3CarModelLayout {
    fn default() -> Self {
        Self {
            body_count: 0,
            wheel_offsets: [0; 5],
            wheel_count: 0,
            body_drop_guess: 0.0,
            wheel_mount_y: [0.0; 4],
            suspension_rest_length: [0.0; 4],
            fallback_wheel_centers: [0.0; 12],
            body_primitives: [0; MAX_CAR_PRIMITIVES],
            wheel_primitives: [0; MAX_CAR_PRIMITIVES],
        }
    }
}

pub struct Rd3Session {
    session: DriveSession,
    track: TrackData,
    poisoned: bool,
}

fn load_vehicle(root: &AssetRoot, car: &str) -> Result<Vehicle, String> {
    let data = root.car(car).map_err(|e| e.to_string())?;
    let dims = root.body_dims(car).map_err(|e| e.to_string())?;
    let vehicle = rd3_core::support::vehicle_with_wheel_and_body(
        &data,
        root.wheel_geometry(car).map_err(|e| e.to_string())?,
        dims.map(|d| d.0),
        root.axle_z_positions(car).map_err(|e| e.to_string())?,
        dims,
    );
    Ok(vehicle)
}

/// Separator for layered pack paths in `RD3_ASSETS`. Colon on Unix, semicolon on Windows.
pub(crate) const PACK_LIST_SEPARATOR: char = if cfg!(windows) { ';' } else { ':' };

/// Parse an asset root spec: `None` for a legacy asset tree, or an ordered
/// list of opened packs. Multiple roots must all be packs.
fn pack_roots(spec: &str) -> Result<Option<Vec<PackRoot>>, String> {
    if spec.is_empty() {
        return Err("asset root path must not be empty".into());
    }
    let parts: Vec<&str> = spec.split(PACK_LIST_SEPARATOR).collect();
    if parts.iter().any(|part| part.is_empty()) {
        return Err(format!(
            "asset pack list contains an empty path: {spec:?} (separator {PACK_LIST_SEPARATOR:?})"
        ));
    }
    if parts.len() == 1 {
        let path = Path::new(parts[0]);
        if !PackRoot::is_pack(path) {
            return Ok(None);
        }
        let pack = PackRoot::open(path).map_err(|e| e.to_string())?;
        return Ok(Some(vec![pack]));
    }
    let mut packs = Vec::with_capacity(parts.len());
    for part in parts {
        let path = Path::new(part);
        if !PackRoot::is_pack(path) {
            return Err(format!(
                "layered asset pack entry is not an asset pack (missing pack.toml): {part}"
            ));
        }
        packs.push(PackRoot::open(path).map_err(|e| e.to_string())?);
    }
    Ok(Some(packs))
}

fn vehicle_from_packs(packs: &[PackRoot], car: &str) -> Result<Vehicle, String> {
    let mut missing = Vec::new();
    for pack in packs {
        match pack.car(car) {
            Ok(vehicle) => return Ok(vehicle),
            Err(PackError::CarNotFound { .. }) => missing.push(pack.meta().0.to_string()),
            Err(e) => return Err(e.to_string()),
        }
    }
    Err(format!(
        "no asset pack layer provides car {car:?} (searched: {})",
        missing.join(", ")
    ))
}

fn track_from_packs(packs: &[PackRoot], track: &str) -> Result<TrackData, String> {
    let mut missing = Vec::new();
    for pack in packs {
        match pack.track(track) {
            Ok(data) => return Ok(data),
            Err(PackError::TrackNotFound { .. }) => missing.push(pack.meta().0.to_string()),
            Err(e) => return Err(e.to_string()),
        }
    }
    Err(format!(
        "no asset pack layer provides track {track:?} (searched: {})",
        missing.join(", ")
    ))
}

fn load_vehicle_any(root: &str, car: &str) -> Result<Vehicle, String> {
    if let Some(packs) = pack_roots(root)? {
        return vehicle_from_packs(&packs, car);
    }
    load_vehicle(&AssetRoot::new(Path::new(root)), car)
}

fn load(root: &str, track: &str, car: &str) -> Result<Rd3Session, String> {
    if let Some(packs) = pack_roots(root)? {
        let track = track_from_packs(&packs, track)?;
        let vehicle = vehicle_from_packs(&packs, car)?;
        return Ok(Rd3Session {
            session: DriveSession::start(vehicle, &track)?,
            track,
            poisoned: false,
        });
    }
    let path = Path::new(root);
    let assets = AssetRoot::new(path);
    let track = assets.track(track).map_err(|e| e.to_string())?;
    let vehicle = load_vehicle(&assets, car)?;
    Ok(Rd3Session {
        session: DriveSession::start(vehicle, &track)?,
        track,
        poisoned: false,
    })
}

fn snapshot(handle: &Rd3Session) -> Rd3Snapshot {
    session_snapshot(&handle.session)
}

fn session_snapshot(session: &DriveSession) -> Rd3Snapshot {
    let state = session.vehicle().state();
    Rd3Snapshot {
        position: state.position.to_array(),
        rotation: state.rotation.to_array(),
        velocity: state.velocity.to_array(),
        speed_mps: state.speed_mps,
        rpm: state.rpm,
        wheel_spin: state.wheels.map(|w| w.spin),
        wheel_steer: state.wheels.map(|w| w.steer),
        wheel_compression: state.wheels.map(|w| w.compression_m),
        gear: state.gear as i32,
        completed_laps: session.laps().completed_laps,
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn rd3_abi_version() -> u32 {
    1
}

#[unsafe(no_mangle)]
pub extern "C" fn rd3_snapshot_size() -> usize {
    size_of::<Rd3Snapshot>()
}

#[unsafe(no_mangle)]
pub extern "C" fn rd3_car_model_layout_size() -> usize {
    size_of::<Rd3CarModelLayout>()
}

/// Error text is valid until the next failing call on this thread.
#[unsafe(no_mangle)]
pub extern "C" fn rd3_last_error() -> *const c_char {
    LAST_ERROR.with(|e| e.borrow().as_ptr())
}

/// # Safety
/// All strings must be valid NUL-terminated strings for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_create(
    root: *const c_char,
    track: *const c_char,
    car: *const c_char,
) -> *mut Rd3Session {
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<_, String> {
        let string = |p: *const c_char| -> Result<&str, String> {
            if p.is_null() {
                return Err("null string argument".into());
            }
            unsafe { CStr::from_ptr(p) }
                .to_str()
                .map_err(|e| e.to_string())
        };
        load(string(root)?, string(track)?, string(car)?)
    }));
    match result {
        Ok(Ok(handle)) => Box::into_raw(Box::new(handle)),
        Ok(Err(e)) => {
            error(e);
            ptr::null_mut()
        }
        Err(_) => {
            error("panic while creating session");
            ptr::null_mut()
        }
    }
}

/// Read initial/current state without advancing time.
/// # Safety
/// Handle must be live and thread-confined; out must point to writable snapshot storage.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_snapshot(handle: *const Rd3Session, out: *mut Rd3Snapshot) -> i32 {
    if handle.is_null() || out.is_null() {
        error("null snapshot argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| {
        let handle = unsafe { &*handle };
        if handle.poisoned {
            error("session poisoned; destroy and recreate");
            return ERROR;
        }
        unsafe {
            out.write(snapshot(handle));
        }
        OK
    }));
    result.unwrap_or_else(|_| {
        error("panic while reading snapshot");
        PANIC
    })
}

fn checked_input(dt: f32, mode: u32, input: Rd3Input) -> Option<VehicleInput> {
    if !(0.0..=0.25).contains(&dt)
        || mode > 1
        || ![input.throttle, input.brake, input.steer, input.handbrake]
            .iter()
            .all(|f| f.is_finite())
    {
        error("invalid dt, mode or non-finite input");
        return None;
    }
    Some(
        VehicleInput {
            throttle: input.throttle,
            brake: input.brake,
            steer: input.steer,
            handbrake: input.handbrake,
            shift_up: input.shift_up != 0,
            shift_down: input.shift_down != 0,
            request_auto_shift: false,
        }
        .clamped(),
    )
}

/// mode: 0 manual, 1 autopilot. dt is finite and in [0, 0.25]; core retains its catchup cap.
/// # Safety
/// Live exclusive handle and valid input/output storage required; input/out must not alias handle.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_step(
    handle: *mut Rd3Session,
    dt: f32,
    mode: u32,
    input: *const Rd3Input,
    out: *mut Rd3Snapshot,
) -> i32 {
    if handle.is_null() || input.is_null() || out.is_null() {
        error("null step argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| {
        let handle = unsafe { &mut *handle };
        let input = unsafe { input.read() };
        if handle.poisoned {
            error("session poisoned; destroy and recreate");
            return ERROR;
        }
        let Some(input) = checked_input(dt, mode, input) else {
            return ERROR;
        };
        let mode = if mode == 1 {
            DriveMode::Autopilot
        } else {
            DriveMode::Manual(input)
        };
        handle.session.update(&handle.track, dt, mode);
        unsafe {
            out.write(snapshot(handle));
        }
        OK
    }));
    result.unwrap_or_else(|_| {
        unsafe {
            (*handle).poisoned = true;
        }
        error("panic during step; session poisoned");
        PANIC
    })
}

/// Return the primitive partition used by the original car renderer.
/// `wheel_offsets` in the output delimit FL, FR, RL and RR ranges.
/// # Safety
/// Both strings must be valid NUL-terminated UTF-8 strings and `out` writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_car_model_layout(
    root: *const c_char,
    car_id: *const c_char,
    out: *mut Rd3CarModelLayout,
) -> i32 {
    if root.is_null() || car_id.is_null() || out.is_null() {
        error("null car model layout argument");
        return ERROR;
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<Rd3CarModelLayout, String> {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let car_id = unsafe { CStr::from_ptr(car_id) }
            .to_str()
            .map_err(|e| e.to_string())?;
        if pack_roots(root)?.is_some() {
            return Err("asset pack does not provide legacy GLB model layout".into());
        }
        let assets = AssetRoot::new(root);
        let split = assets
            .wheel_split(car_id)
            .map_err(|e| e.to_string())?
            .ok_or_else(|| format!("car {car_id} has no wheel primitive split"))?;
        let car = assets.car(car_id).map_err(|e| e.to_string())?;
        let dims = assets.body_dims(car_id).map_err(|e| e.to_string())?;
        let vehicle = rd3_core::support::vehicle_with_wheel_and_body(
            &car,
            assets.wheel_geometry(car_id).map_err(|e| e.to_string())?,
            dims.map(|d| d.0),
            assets.axle_z_positions(car_id).map_err(|e| e.to_string())?,
            dims,
        );
        let params = vehicle.params();
        let wheel_count: usize = split.wheels.iter().map(|w| w.primitives.len()).sum();
        if split.body.len() > MAX_CAR_PRIMITIVES || wheel_count > MAX_CAR_PRIMITIVES {
            return Err(format!(
                "car {car_id} primitive partition exceeds ABI capacity"
            ));
        }
        let mut layout = Rd3CarModelLayout::default();
        layout.body_drop_guess = params.cg_height_m - params.body_origin_height_m;
        // Fallback wheel centers mirror rd3-app car_wheel_rig's second stage:
        // visual centers from tuning::wheel_centers_local shifted back onto the
        // axle by the group's tread offset. Use the core's slot order; the app
        // only falls back to these when p3d frames cannot identify wheel slots.
        if let Ok(Some(centers)) = assets.wheel_centers(car_id) {
            for i in 0..4 {
                let center = [
                    centers[i].x - split.wheels[i].axle_x,
                    centers[i].y,
                    centers[i].z,
                ];
                layout.fallback_wheel_centers[i * 3..i * 3 + 3].copy_from_slice(&center);
            }
        }
        for i in 0..4 {
            layout.wheel_mount_y[i] = params.wheel_positions[i].y;
            layout.suspension_rest_length[i] = params.susp_rest_len[i];
        }
        layout.body_count = split.body.len() as u32;
        layout.body_primitives[..split.body.len()].copy_from_slice(&split.body);
        let mut offset = 0;
        for (wheel_index, wheel) in split.wheels.iter().enumerate() {
            layout.wheel_offsets[wheel_index] = offset as u32;
            let end = offset + wheel.primitives.len();
            layout.wheel_primitives[offset..end].copy_from_slice(&wheel.primitives);
            offset = end;
        }
        layout.wheel_offsets[4] = offset as u32;
        layout.wheel_count = offset as u32;
        Ok(layout)
    }));
    match result {
        Ok(Ok(layout)) => {
            unsafe {
                out.write(layout);
            }
            OK
        }
        Ok(Err(message)) => {
            error(message);
            ERROR
        }
        Err(_) => {
            error("panic while resolving car model layout");
            PANIC
        }
    }
}

/// # Safety
/// Handle must be live, not concurrently used, and destroyed exactly once; null is allowed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_destroy(handle: *mut Rd3Session) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nulls_are_rejected() {
        unsafe {
            assert!(rd3_create(ptr::null(), ptr::null(), ptr::null()).is_null());
            assert_eq!(rd3_snapshot(ptr::null(), ptr::null_mut()), ERROR);
            assert_eq!(
                rd3_step(ptr::null_mut(), 0.02, 1, ptr::null(), ptr::null_mut()),
                ERROR
            );
            assert_eq!(
                rd3_car_model_layout(ptr::null(), ptr::null(), ptr::null_mut()),
                ERROR
            );
            assert_eq!(
                rd3_car_steering_info(ptr::null(), ptr::null(), ptr::null_mut()),
                ERROR
            );
            rd3_destroy(ptr::null_mut());
            assert!(!CStr::from_ptr(rd3_last_error()).to_bytes().is_empty());
        }
    }

    #[test]
    fn layered_pack_membership_and_model_ffi() {
        let demo = Path::new(env!("CARGO_MANIFEST_DIR")).join("../packs/demo");
        let car_pack = Path::new(env!("CARGO_MANIFEST_DIR")).join("../packs/asw_er_domaltazor");
        let demo_text = demo.to_str().unwrap();
        let car_text = car_pack.to_str().unwrap();
        let layered = format!("{car_text}{}{demo_text}", PACK_LIST_SEPARATOR);
        let root = CString::new(layered).unwrap();
        unsafe {
            // Track from demo, car from asw pack.
            assert_eq!(
                rd3_pack_has(root.as_ptr(), c"demo_ring".as_ptr(), c"er_domaltazor".as_ptr()),
                1
            );
            assert_eq!(
                rd3_pack_has(root.as_ptr(), c"demo_ring".as_ptr(), c"demo_gt".as_ptr()),
                1
            );
            assert_eq!(
                rd3_pack_has(root.as_ptr(), c"no-track".as_ptr(), c"er_domaltazor".as_ptr()),
                0
            );
            let mut ids: Vec<c_char> = vec![0; 4096];
            let written = rd3_pack_car_ids(root.as_ptr(), ids.as_mut_ptr(), ids.len());
            assert!(written >= 0, "{:?}", CStr::from_ptr(rd3_last_error()));
            let ids = CStr::from_ptr(ids.as_ptr()).to_str().unwrap();
            assert!(ids.split('\n').any(|id| id == "er_domaltazor"));
            assert!(ids.split('\n').any(|id| id == "demo_gt"));
            let mut model_buf: Vec<c_char> = vec![0; 4096];
            assert_eq!(
                rd3_pack_car_model(
                    root.as_ptr(),
                    c"er_domaltazor".as_ptr(),
                    model_buf.as_mut_ptr(),
                    model_buf.len()
                ),
                1
            );
            let model_path = CStr::from_ptr(model_buf.as_ptr()).to_str().unwrap();
            assert!(model_path.ends_with("cars/er_domaltazor/model.glb"), "{model_path}");
            assert_eq!(
                rd3_pack_car_model(
                    root.as_ptr(),
                    c"demo_gt".as_ptr(),
                    model_buf.as_mut_ptr(),
                    model_buf.len()
                ),
                0
            );
            // Separate steering info resolves the car from the second layer.
            let mut info = Rd3SteeringInfo::default();
            assert_eq!(
                rd3_car_steering_info(root.as_ptr(), c"demo_gt".as_ptr(), &mut info),
                OK
            );
        }
    }

    #[test]
    fn pack_membership_reports_missing_entries() {
        let root_path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../packs/demo");
        let root = CString::new(root_path.to_str().unwrap()).unwrap();
        unsafe {
            assert_eq!(
                rd3_pack_has(root.as_ptr(), c"demo_ring".as_ptr(), c"demo_gt".as_ptr()),
                1
            );
            assert_eq!(
                rd3_pack_has(
                    root.as_ptr(),
                    c"demo_ring".as_ptr(),
                    c"no-such-car".as_ptr()
                ),
                0
            );
            assert_eq!(
                rd3_pack_has(
                    root.as_ptr(),
                    c"no-such-track".as_ptr(),
                    c"demo_gt".as_ptr()
                ),
                0
            );
            assert_eq!(
                rd3_pack_has(ptr::null(), c"demo_ring".as_ptr(), c"demo_gt".as_ptr()),
                ERROR
            );
            assert!(!CStr::from_ptr(rd3_last_error()).to_bytes().is_empty());
        }
    }

    #[test]
    fn pack_root_works_over_ffi() {
        let root_path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../packs/demo");
        let root = CString::new(root_path.to_str().unwrap()).unwrap();
        let track = CString::new("demo_ring").unwrap();
        let car = CString::new("demo_gt").unwrap();
        unsafe {
            let mut info = Rd3SteeringInfo::default();
            assert_eq!(
                rd3_car_steering_info(root.as_ptr(), car.as_ptr(), &mut info),
                OK
            );
            assert!(info.max_reference_rad > 0.0 && info.max_reference_rad < 1.5);
            assert!((info.wheelbase_m - 2.65).abs() < 1e-4);

            let handle = rd3_create(root.as_ptr(), track.as_ptr(), car.as_ptr());
            assert!(!handle.is_null(), "{:?}", CStr::from_ptr(rd3_last_error()));
            let input = Rd3Input {
                throttle: 0.5,
                ..Rd3Input::default()
            };
            let mut out = Rd3Snapshot::default();
            assert_eq!(rd3_snapshot(handle, &mut out), OK);
            for _ in 0..200 {
                assert_eq!(rd3_step(handle, 0.01, 1, &input, &mut out), OK);
            }
            assert!(
                out.speed_mps > 0.5,
                "pack car did not move: {}",
                out.speed_mps
            );
            assert!(out.position.iter().all(|v| v.is_finite()));
            rd3_destroy(handle);

            let mut layout = Rd3CarModelLayout::default();
            assert_eq!(
                rd3_car_model_layout(root.as_ptr(), car.as_ptr(), &mut layout),
                ERROR
            );
            assert!(!CStr::from_ptr(rd3_last_error()).to_bytes().is_empty());
        }
    }

    #[test]
    #[ignore = "requires RD3_ASSETS pointing at real assets"]
    fn steering_info_matches_each_car() {
        let root_path = std::env::var("RD3_ASSETS").expect("set RD3_ASSETS");
        let root = CString::new(root_path.clone()).unwrap();
        for id in ["45gt", "bgtx", "for1", "gttu"] {
            let car = CString::new(id).unwrap();
            let vehicle = load_vehicle(&AssetRoot::new(&root_path), id).unwrap();
            let p = vehicle.params();
            let (fl, fr) = p.front_wheel_steer(1.0);
            let mut info = Rd3SteeringInfo::default();
            assert_eq!(
                unsafe { rd3_car_steering_info(root.as_ptr(), car.as_ptr(), &mut info) },
                OK
            );
            assert_eq!(info.max_reference_rad, p.max_steer_rad);
            assert_eq!((info.full_right_fl_rad, info.full_right_fr_rad), (fl, fr));
            assert_eq!(p.front_wheel_steer(-1.0), (-fr, -fl));
            assert!(info.max_reference_rad > 0.0 && info.max_reference_rad < 1.5);
        }
        let a = load_vehicle(&AssetRoot::new(&root_path), "45gt").unwrap();
        let b = load_vehicle(&AssetRoot::new(&root_path), "bgtx").unwrap();
        assert_ne!(a.params().max_steer_rad, b.params().max_steer_rad);
    }

    #[test]
    #[ignore = "requires RD3_ASSETS pointing at real assets"]
    fn ffi_matches_direct_core() {
        let root = std::env::var("RD3_ASSETS").expect("set RD3_ASSETS");
        let mut direct = load(&root, "don1/rai", "45gt").unwrap();
        let root = CString::new(root).unwrap();
        let track = CString::new("don1/rai").unwrap();
        let car = CString::new("45gt").unwrap();
        unsafe {
            let handle = rd3_create(root.as_ptr(), track.as_ptr(), car.as_ptr());
            assert!(!handle.is_null());
            let input = Rd3Input::default();
            let mut out = Rd3Snapshot::default();
            assert_eq!(rd3_snapshot(handle, &mut out), OK);
            assert_eq!(out, snapshot(&direct));
            for frame in 0..500 {
                // Exercise both ABI paths with the same fixed frame sequence.
                let mode = if frame < 250 { 1 } else { 0 };
                let input = Rd3Input {
                    throttle: 0.4,
                    steer: 0.03,
                    ..input
                };
                let drive = if mode == 1 {
                    DriveMode::Autopilot
                } else {
                    DriveMode::Manual(VehicleInput {
                        throttle: 0.4,
                        steer: 0.03,
                        ..VehicleInput::default()
                    })
                };
                direct.session.update(&direct.track, 0.02, drive);
                assert_eq!(rd3_step(handle, 0.02, mode, &input, &mut out), OK);
                assert_eq!(out, snapshot(&direct), "frame {frame}");
            }
            let before = out;
            assert_eq!(rd3_step(handle, f32::NAN, 1, &input, &mut out), ERROR);
            assert_eq!(rd3_step(handle, 0.02, 2, &input, &mut out), ERROR);
            assert_eq!(rd3_snapshot(handle, &mut out), OK);
            assert_eq!(before, out);
            rd3_destroy(handle);
        }
    }
}
