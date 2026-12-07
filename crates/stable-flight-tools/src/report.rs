//! Output helpers the metric tools share: run names and JSON numbers.
//!
//! # Examples
//!
//! ```
//! use std::path::Path;
//!
//! use stable_flight_tools::report::{json_number, run_name};
//!
//! assert_eq!(run_name(Path::new("runs/run-4.csv")), "run-4");
//! assert_eq!(json_number(412.3).to_string(), "412.3");
//! assert!(json_number(f32::NAN).is_null());
//! ```

use std::path::Path;

#[cfg(test)]
mod tests;

/// The file's stem, or its path when it has none: a run's name in a report.
pub fn run_name(path: &Path) -> String {
    path.file_stem().map_or_else(
        || path.display().to_string(),
        |stem| stem.to_string_lossy().into_owned(),
    )
}

/// `value` rounded to 3 decimals (mm, ms): an `f32` widened as is prints its binary error
/// (412.29998779296875). Not a number is `null`.
pub fn json_number(value: f32) -> serde_json::Value {
    let rounded = (f64::from(value) * 1e3).round() / 1e3;
    serde_json::Number::from_f64(rounded).map_or(serde_json::Value::Null, Into::into)
}
