//! Why the vehicle won't arm: see [`ArmBlockers`].

#[cfg(test)]
mod tests;

/// One reason an arm request is refused, as ArduPilot's `AP_Arming::pre_arm_checks` and PX4's
/// `HealthAndArmingChecks` report one per failed check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ArmBlocker {
    /// The estimate's tilt isn't trusted ([`EstimatorHealth::tilt`](crate::estimation::EstimatorHealth::tilt)).
    EstimatorTilt,
    /// The estimate's heading isn't trusted
    /// ([`EstimatorHealth::heading`](crate::estimation::EstimatorHealth::heading)).
    EstimatorHeading,
    /// The estimate's height isn't trusted
    /// ([`EstimatorHealth::vertical`](crate::estimation::EstimatorHealth::vertical)).
    EstimatorVertical,
    /// The estimate's position isn't trusted
    /// ([`EstimatorHealth::horizontal`](crate::estimation::EstimatorHealth::horizontal)).
    EstimatorHorizontal,
}

impl ArmBlocker {
    /// Every blocker, in [`ArmBlockers::iter`] order.
    pub const ALL: [ArmBlocker; 4] = [
        ArmBlocker::EstimatorTilt,
        ArmBlocker::EstimatorHeading,
        ArmBlocker::EstimatorVertical,
        ArmBlocker::EstimatorHorizontal,
    ];

    /// This blocker's bit in [`ArmBlockers`].
    fn bit(self) -> u16 {
        1 << self as u16
    }
}

/// The reasons an arm request would be refused now; empty when the vehicle may arm. A
/// fixed-size set, so a board reports it without allocating.
///
/// # Examples
///
/// ```
/// use stable_flight::commanders::{ArmBlocker, ArmBlockers};
///
/// let mut blockers = ArmBlockers::default();
/// assert!(blockers.is_empty());
/// blockers.insert(ArmBlocker::EstimatorHeading);
/// assert!(blockers.contains(ArmBlocker::EstimatorHeading));
/// assert_eq!(blockers.iter().collect::<Vec<_>>(), [ArmBlocker::EstimatorHeading]);
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ArmBlockers {
    /// One bit per [`ArmBlocker`], at its position in [`ArmBlocker::ALL`].
    bits: u16,
}

impl ArmBlockers {
    /// Adds `blocker`.
    pub fn insert(&mut self, blocker: ArmBlocker) {
        self.bits |= blocker.bit();
    }

    /// Whether `blocker` is in the set.
    pub fn contains(&self, blocker: ArmBlocker) -> bool {
        self.bits & blocker.bit() != 0
    }

    /// Whether nothing blocks an arm.
    pub fn is_empty(&self) -> bool {
        self.bits == 0
    }

    /// The blockers in the set, in [`ArmBlocker::ALL`] order.
    pub fn iter(&self) -> impl Iterator<Item = ArmBlocker> + '_ {
        ArmBlocker::ALL
            .into_iter()
            .filter(|blocker| self.contains(*blocker))
    }
}

impl FromIterator<ArmBlocker> for ArmBlockers {
    fn from_iter<I: IntoIterator<Item = ArmBlocker>>(iter: I) -> Self {
        let mut blockers = Self::default();
        for blocker in iter {
            blockers.insert(blocker);
        }
        blockers
    }
}
