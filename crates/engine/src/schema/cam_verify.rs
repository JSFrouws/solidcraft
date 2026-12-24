//! Contract and result types for `cam.verify` in `cmd/cam_verify.rs`.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Compare the part the generated toolpaths make, after the last setup, with the body it should
/// be, and say whether it passes within a tolerance. Lists every place with material left or cut
/// away, and what the check could not follow.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CamVerifyParams {
    /// Check the part as it is after this setup, by id. Default: after the last setup, with the
    /// setups its stock comes from.
    #[serde(default)]
    pub setup: Option<u64>,
    /// How far the surface may be off, in mm: 0.01 to 5. Default: 0.1.
    #[serde(default)]
    pub tolerance: Option<f64>,
    /// Places smaller than this are only added up, in mm²: 0 to 1 000 000. Default: 1.
    #[serde(default)]
    pub min_area: Option<f64>,
    /// The width of the columns the cuts are held in, in mm: 0.02 to 5; material left on a
    /// vertical wall is seen from about this thickness. Default: 0.25, wider on a big part.
    #[serde(default)]
    pub cell: Option<f64>,
    /// Colour the part in the view by how far it is off. Default: true.
    #[serde(default)]
    pub show: Option<bool>,
}

/// What `cam.verify` returns.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamVerify {
    pub result: VerifyResult,
    /// The setups checked together, first to last.
    pub setups: Vec<u64>,
    pub tolerance_mm: f64,
    pub cell_mm: f64,
    /// Directions the tools worked from.
    pub directions: usize,
    /// The body's surface, and how much of it is within the tolerance (mm²).
    pub area_mm2: f64,
    pub good_area_mm2: f64,
    /// The most material left, and the deepest cut into the body (mm).
    pub max_left_mm: f64,
    pub max_overcut_mm: f64,
    /// Places off by more than the tolerance: what is wrong first, then the largest; at most 50.
    pub regions: Vec<VerifyRegion>,
    /// How many places there are in all.
    pub region_count: usize,
    /// Surface that is off in places smaller than `min_area`, added up (mm²).
    pub small_area_mm2: f64,
    /// Cutting moves that take a tool into the body, found move by move.
    pub gouge_moves: usize,
    /// Operations the check could not follow, by id: the tool turns as it cuts, or a laser.
    pub not_followed: Vec<u64>,
    /// Operations with no toolpath, by id.
    pub missing: Vec<u64>,
    /// Operations that changed since they were generated, by id.
    pub stale: Vec<u64>,
    /// `status`, `info` and `issues` in words, as the other cam commands give them.
    pub notice: Value,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// The verdict.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum VerifyResult {
    /// Everything checked is within the tolerance, but for what is left on purpose.
    Pass,
    /// The part is wrong somewhere.
    Fail,
    /// Nothing wrong was found, but some operations could not be followed: not a pass.
    NotChecked,
    /// Toolpaths are missing or changed since they were generated: generate, then check again.
    OutOfDate,
}

/// One connected place on the body's surface.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct VerifyRegion {
    /// `untouched` (no tool has been there), `cut_short` (cut, but not far enough), `corner` (too
    /// tight for the smallest tool), `overcut` (cut into the body), `outside_stock` (no material
    /// to make it from); on purpose: `tab`, `stock_to_leave`, `into_model` (a thread, a chamfer,
    /// an engraving); `not_checked` (an operation the check can't follow may have cut it).
    pub finding: String,
    /// Whether it makes the part wrong.
    pub wrong: bool,
    /// How far off at the worst (mm): positive for material left, negative for cut away.
    pub deviation_mm: f64,
    pub area_mm2: f64,
    /// The worst point, in design coordinates.
    pub at: [f64; 3],
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub body: String,
    /// The faces it lies on, by index.
    pub faces: Vec<u32>,
    /// The operation that cut there last; `null` when none did.
    pub operation: Option<u64>,
}

#[cfg(test)]
#[path = "cam_verify_tests.rs"]
mod tests;
