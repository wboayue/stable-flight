use std::path::Path;

use assert2::check;

use super::*;

#[test]
fn puts_the_sidecar_beside_the_recording() {
    // (recording, kind, sidecar)
    let rows = [
        ("run.csv", "summary.json", "run.summary.json"),
        (
            "flights/run-3.csv",
            "summary.json",
            "flights/run-3.summary.json",
        ),
        ("run", "summary.json", "run.summary.json"),
        ("run.v2.csv", "summary.json", "run.v2.summary.json"),
        ("run.csv", "autotune.jsonl", "run.autotune.jsonl"),
    ];
    for (record, kind, expected) in rows {
        check!(
            path(Path::new(record), kind) == Path::new(expected),
            "{record}"
        );
    }
}

#[test]
fn rounds_to_three_decimals() {
    // (value, rounded)
    let rows = [
        (249.87654, Some(249.877)),
        (0.0004, Some(0.0)),
        (-1.2345, Some(-1.235)),
        (f64::from(412.3_f32), Some(412.3)),
        (f64::NAN, None),
        (f64::INFINITY, None),
        (f64::MAX, None),
    ];
    for (value, expected) in rows {
        check!(rounded(value) == expected, "{value}");
    }
}

#[test]
fn writes_nothing_without_a_recording() {
    check!(matches!(
        write_json(None::<&str>, "summary.json", &1),
        Ok(None)
    ));
}

#[test]
fn writes_one_json_line_beside_the_recording() {
    let dir = std::env::temp_dir().join(format!("sidecar-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");
    let record = dir.join("run.csv");

    let written = write_json(Some(&record), "summary.json", &[("ticks", 3)]).expect("written");

    let json = std::fs::read_to_string(dir.join("run.summary.json")).expect("file readable");
    std::fs::remove_dir_all(&dir).expect("dir removed");
    check!(written == Some(dir.join("run.summary.json")));
    check!(json == "[[\"ticks\",3]]\n");
}

#[test]
fn fails_to_write_in_a_missing_directory() {
    let record = std::env::temp_dir().join("no-such-dir-sidecar/run.csv");
    check!(write_json(Some(&record), "summary.json", &1).is_err());
}
