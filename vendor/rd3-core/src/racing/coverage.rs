#[derive(Debug, Clone, Default)]
pub struct RoadCoverage {
    pub frames: u64,
    pub tarmac_frames: u64,
    pub four_contact_frames: u64,
    pub reset_frames: u64,
    pub resets: u32,
}

impl RoadCoverage {
    /// One sample per rendered simulation update. TARMAC means all four wheels contact
    /// TARMAC, so a single grass wheel or an airborne frame is not counted as on-road.
    pub fn sample(&mut self, tarmac: bool, four_contact: bool, resetting: bool) {
        if resetting {
            self.reset_frames += 1;
            return;
        }
        self.frames += 1;
        self.tarmac_frames += u64::from(tarmac);
        self.four_contact_frames += u64::from(four_contact);
    }
    pub fn tarmac_percent(&self) -> f64 {
        100.0 * self.tarmac_frames as f64 / self.frames.max(1) as f64
    }
}
