use assert2::check;

use super::*;
use crate::guidance::copter::CopterGuidanceConfig;

/// `validate` rejects an invalid touchdown and a grounded target share outside `(0, 1]`.
#[test]
fn config_validation() {
    let good = GroundConfig::default();
    check!(good.validate() == Ok(()));
    let rows = [
        (
            "hold_s",
            GroundConfig {
                touchdown: TouchdownConfig {
                    hold_s: 0.0,
                    ..good.touchdown
                },
                ..good
            },
        ),
        (
            "grounded_target_share",
            GroundConfig {
                grounded_target_share: 0.0,
                ..good
            },
        ),
        (
            "grounded_target_share",
            GroundConfig {
                grounded_target_share: 1.5,
                ..good
            },
        ),
    ];
    for (field, config) in rows {
        let error = config.validate().expect_err("invalid");
        check!(error.field == field, "{config:?}");
    }
    let mut guidance = CopterGuidanceConfig::default();
    guidance.ground.grounded_target_share = 0.0;
    let error = guidance.validate().expect_err("invalid");
    check!(error.section == Some("ground"));
}
