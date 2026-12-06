//! Stamps the build with the Stable Flight commit it came from, as `STABLE_FLIGHT_BUILD`
//! (`stable_flight_sitl::BUILD`), so a run's log names what flew.
//!
//! The stamp is the commit's first 10 hex digits, plus `-dirty.` and 8 hex digits of a hash of
//! the uncommitted changes to what builds ([`BUILT`]: the crates and the workspace manifest and
//! lockfile) when there are any: two builds with different uncommitted changes read differently.
//! Untracked files and edits elsewhere (docs, scripts) don't count. Outside the Stable Flight repo (a
//! crates.io build) or without git, it's `unknown`.

use std::path::{Path, PathBuf};
use std::process::Command;

/// What a build is made of, relative to the workspace: the paths the stamp hashes and watches.
const BUILT: [&str; 3] = ["crates", "Cargo.toml", "Cargo.lock"];

fn main() {
    let manifest_dir = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap_or_default());
    let workspace = manifest_dir.join("../..");
    println!("cargo:rerun-if-changed=build.rs");
    let stamp = stamp(&workspace).unwrap_or_else(|| "unknown".to_owned());
    println!("cargo:rustc-env=STABLE_FLIGHT_BUILD={stamp}");
}

/// The stamp, or `None` outside the Stable Flight repo or without git. Also asks Cargo to rerun
/// this script when the commit, the index, or anything in [`BUILT`] changes.
fn stamp(workspace: &Path) -> Option<String> {
    let toplevel = PathBuf::from(git(workspace, &["rev-parse", "--show-toplevel"])?.trim());
    // A crates.io build may sit inside some other repo: only stamp this one.
    if toplevel.canonicalize().ok()? != workspace.canonicalize().ok()? {
        return None;
    }
    let git_dir = PathBuf::from(git(workspace, &["rev-parse", "--absolute-git-dir"])?.trim());
    let common_dir = PathBuf::from(
        git(
            workspace,
            &["rev-parse", "--path-format=absolute", "--git-common-dir"],
        )?
        .trim(),
    );
    for watched in [
        git_dir.join("HEAD"),
        git_dir.join("index"),
        common_dir.join("refs"),
        common_dir.join("packed-refs"),
    ]
    .into_iter()
    .chain(BUILT.map(|path| workspace.join(path)))
    {
        if watched.exists() {
            println!("cargo:rerun-if-changed={}", watched.display());
        }
    }

    let commit = git(workspace, &["rev-parse", "--short=10", "HEAD"])?;
    let mut diff_args = vec!["diff", "--no-ext-diff", "--no-color", "HEAD", "--"];
    diff_args.extend(BUILT);
    let diff = git(workspace, &diff_args)?;
    if diff.is_empty() {
        return Some(commit.trim().to_owned());
    }
    Some(format!(
        "{}-dirty.{:08x}",
        commit.trim(),
        fnv1a(diff.as_bytes())
    ))
}

/// `git <args>`'s output, run in `dir`; `None` when git is missing or fails.
fn git(dir: &Path, args: &[&str]) -> Option<String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).into_owned())
}

/// 32-bit FNV-1a: stable across Rust versions, unlike `DefaultHasher`, so one diff always
/// stamps the same.
fn fnv1a(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0x811c_9dc5, |hash, &byte| {
        (hash ^ u32::from(byte)).wrapping_mul(0x0100_0193)
    })
}
