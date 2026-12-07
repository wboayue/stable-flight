use std::path::Path;

use assert2::check;

use super::*;

#[test]
fn names_a_run_after_its_file_stem() {
    for (path, name) in [
        ("runs/537-tB.csv", "537-tB"),
        ("run-4", "run-4"),
        ("/", "/"),
    ] {
        check!(run_name(Path::new(path)) == name);
    }
}

/// Rounded to 3 decimals, so an `f32` doesn't print its binary error; not a number is null.
#[test]
fn rounds_json_numbers_to_three_decimals() {
    for (value, json) in [
        (412.3_f32, "412.3"),
        (0.16449_f32, "0.164"),
        (-3.5_f32, "-3.5"),
        (f32::NAN, "null"),
        (f32::INFINITY, "null"),
    ] {
        check!(json_number(value).to_string() == json, "{value}");
    }
}
