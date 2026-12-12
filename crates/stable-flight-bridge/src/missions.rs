//! The MAVLink mission protocol, for the plan a ground station uploads, reads back, and clears:
//! see [`MissionService`]. Where the plan is kept is the host's: [`Missions`].

use std::fmt;
use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::common::*;
use stable_flight_mavlink::mission::MissionItem;
use thiserror::Error;

use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// How long an upload waits for the item it requested before asking again. QGC's `PlanManager`
/// gives up 1.5 s after sending an item if the next isn't asked for (`_ackTimeout`, "Vehicle did
/// not request all items"), so a lost request must be asked again well inside that.
const ITEM_TIMEOUT: Duration = Duration::from_millis(500);

/// How many times an upload asks again for an item before giving up: 2.5 s of silence.
const MAX_RETRIES: u8 = 5;

/// Where a ground station's mission plan is kept: the host's mission service, which flies it,
/// or a [`MissionList`]. The bridge only moves the plan between it and the ground station.
///
/// # Examples
///
/// ```
/// use stable_flight_bridge::{MissionList, Missions};
/// use stable_flight_mavlink::mission::MissionItem;
///
/// let mut plan = MissionList::default();
/// plan.replace(vec![MissionItem::ReturnToLaunch])?;
/// assert_eq!(plan.items(), [MissionItem::ReturnToLaunch]);
/// # Ok::<(), stable_flight_bridge::MissionBusy>(())
/// ```
pub trait Missions: fmt::Debug + Send {
    /// Replaces the plan with `items`, as a ground station uploaded it; empty clears it.
    ///
    /// # Errors
    ///
    /// [`MissionBusy`] if the plan can't change now (a mission flies it); the plan stays.
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy>;

    /// The plan, first item first.
    fn items(&self) -> Vec<MissionItem>;
}

/// [`Missions::replace`] refused: the plan can't change while a mission flies it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
#[error("the plan can't change while a mission flies it")]
pub struct MissionBusy;

/// A plan kept in memory and never busy: what a bridge keeps when its host gives it no
/// [`Missions`].
#[derive(Debug, Default, Clone, PartialEq)]
pub struct MissionList(Vec<MissionItem>);

impl Missions for MissionList {
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        self.0 = items;
        Ok(())
    }

    fn items(&self) -> Vec<MissionItem> {
        self.0.clone()
    }
}

/// Moves a ground station's plan of mission type `MISSION` to and from [`Missions`], as QGC's
/// `PlanManager` expects:
///
/// - **Upload:** `MISSION_COUNT` → `MISSION_REQUEST_INT` for each item in turn → its
///   `MISSION_ITEM_INT` → `MISSION_ACK`. An item asked for gets [`ITEM_TIMEOUT`] to come, then is
///   asked for again, [`MAX_RETRIES`] times before the upload ends with `OPERATION_CANCELLED`.
///   An item out of turn is asked for again in turn. An item that isn't a [`MissionItem`]
///   ends the upload with the ack its [`ItemError`](stable_flight_mavlink::mission::ItemError)
///   gives, and the plan stays as it was. With every item in, the plan is replaced and acked
///   `ACCEPTED`, or `DENIED` if [`MissionBusy`]. The last item sent again (its ack was lost) is
///   acked again. A new `MISSION_COUNT` from the same ground station starts over; one from
///   another while an upload is in progress is acked `DENIED`.
/// - **Download:** `MISSION_REQUEST_LIST` → `MISSION_COUNT`; each `MISSION_REQUEST_INT` → that
///   item's `MISSION_ITEM_INT`, from the plan as it was at the count, until the ground station's
///   `MISSION_ACK`. A request past the end is acked `INVALID_SEQUENCE`.
/// - **Clear:** `MISSION_CLEAR_ALL` → the plan emptied, acked `ACCEPTED`, or `DENIED` if
///   [`MissionBusy`].
///
/// Fence and rally plans are always empty: listed with a count of 0, an upload of 0 or a clear
/// acked `ACCEPTED`, an upload of more acked `UNSUPPORTED`. The bridge's `AUTOPILOT_VERSION`
/// advertises neither, so QGC sends neither.
#[derive(Debug)]
pub(crate) struct MissionService {
    plan: Box<dyn Missions>,
    upload: Option<Upload>,
    /// The last upload that ended, to ack again if its last item comes again.
    finished: Option<Finished>,
    /// The plan as it was at the count a ground station is reading it back from.
    download: Vec<MissionItem>,
}

/// An upload in progress.
#[derive(Debug)]
struct Upload {
    /// The uploading ground station's system and component.
    peer: (u8, u8),
    count: u16,
    items: Vec<MissionItem>,
    /// When the item due next was last asked for.
    asked_at: Instant,
    /// Times it was asked for again.
    retries: u8,
}

/// How an upload ended.
#[derive(Debug, Clone, Copy)]
struct Finished {
    peer: (u8, u8),
    last_seq: u16,
    result: MavMissionResult,
}

impl MissionService {
    /// A service keeping the plan in `plan`.
    pub(crate) fn new(plan: Box<dyn Missions>) -> Self {
        Self {
            plan,
            upload: None,
            finished: None,
            download: Vec::new(),
        }
    }

    /// Keeps the plan in `plan` from now on, ending any transfer in progress.
    pub(crate) fn set_plan(&mut self, plan: Box<dyn Missions>) {
        *self = Self::new(plan);
    }

    /// Starts an upload of `data.count` items from `sender` at `now`.
    pub(crate) fn on_count(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_COUNT_DATA,
        now: Instant,
        out: &mut Outbox,
    ) {
        if data.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            let result = if data.count == 0 {
                MavMissionResult::MAV_MISSION_ACCEPTED
            } else {
                MavMissionResult::MAV_MISSION_UNSUPPORTED
            };
            ack(sender, data.mission_type, result, out);
            return;
        }
        if self.upload.as_ref().is_some_and(|u| u.peer != peer(sender)) {
            ack(
                sender,
                data.mission_type,
                MavMissionResult::MAV_MISSION_DENIED,
                out,
            );
            return;
        }
        self.upload = None;
        self.finished = None;
        if data.count == 0 {
            let result = self.replace(Vec::new());
            ack(sender, data.mission_type, result, out);
            return;
        }
        let upload = Upload {
            peer: peer(sender),
            count: data.count,
            items: Vec::new(),
            asked_at: now,
            retries: 0,
        };
        request(&upload, out);
        self.upload = Some(upload);
    }

    /// Takes item `data.seq` of the upload from `sender` at `now`.
    pub(crate) fn on_item(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_ITEM_INT_DATA,
        now: Instant,
        out: &mut Outbox,
    ) {
        if data.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            return;
        }
        let Some(upload) = self.upload.as_mut().filter(|u| u.peer == peer(sender)) else {
            if let Some(done) = self.finished
                && done.peer == peer(sender)
                && done.last_seq == data.seq
            {
                ack(sender, data.mission_type, done.result, out);
            }
            return;
        };
        if usize::from(data.seq) != upload.items.len() {
            upload.asked_at = now;
            request(upload, out);
            return;
        }
        let item = match MissionItem::from_mavlink(data) {
            Ok(item) => item,
            Err(e) => {
                self.finish(sender, data.seq, e.result(), out);
                return;
            }
        };
        upload.items.push(item);
        upload.asked_at = now;
        upload.retries = 0;
        if upload.items.len() < usize::from(upload.count) {
            request(upload, out);
            return;
        }
        let items = std::mem::take(&mut upload.items);
        let result = self.replace(items);
        self.finish(sender, data.seq, result, out);
    }

    /// Answers a `MISSION_REQUEST_LIST` from `sender`: the plan's count, kept as it is now for
    /// the requests that follow.
    pub(crate) fn on_request_list(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_REQUEST_LIST_DATA,
        out: &mut Outbox,
    ) {
        let count = if data.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION {
            self.download = self.plan.items();
            self.download.len()
        } else {
            0
        };
        out.to_gcs
            .push(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                // A plan from an upload has at most `u16::MAX` items.
                count: u16::try_from(count).unwrap_or(u16::MAX),
                target_system: sender.system_id,
                target_component: sender.component_id,
                mission_type: data.mission_type,
                opaque_id: 0,
            }));
    }

    /// Answers a `MISSION_REQUEST_INT` from `sender` with the item it asks for.
    pub(crate) fn on_request(
        &self,
        sender: &MavHeader,
        data: &MISSION_REQUEST_INT_DATA,
        out: &mut Outbox,
    ) {
        if data.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            ack(
                sender,
                data.mission_type,
                MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
                out,
            );
            return;
        }
        let Some(item) = self.download.get(usize::from(data.seq)) else {
            ack(
                sender,
                data.mission_type,
                MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
                out,
            );
            return;
        };
        let mut answer = item.to_mavlink(data.seq);
        answer.target_system = sender.system_id;
        answer.target_component = sender.component_id;
        out.to_gcs.push(MavMessage::MISSION_ITEM_INT(answer));
    }

    /// A ground station's `MISSION_ACK`: it has read the plan back.
    pub(crate) fn on_ack(&mut self, data: &MISSION_ACK_DATA) {
        if data.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION {
            self.download = Vec::new();
        }
    }

    /// Clears the plan for a `MISSION_CLEAR_ALL` from `sender`.
    pub(crate) fn on_clear_all(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_CLEAR_ALL_DATA,
        out: &mut Outbox,
    ) {
        let result = match data.mission_type {
            MavMissionType::MAV_MISSION_TYPE_MISSION | MavMissionType::MAV_MISSION_TYPE_ALL => {
                self.upload = None;
                self.replace(Vec::new())
            }
            _ => MavMissionResult::MAV_MISSION_ACCEPTED,
        };
        ack(sender, data.mission_type, result, out);
    }

    /// Asks again for an upload's item not answered within [`ITEM_TIMEOUT`] of `now`, and ends
    /// the upload once it has asked [`MAX_RETRIES`] times.
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        let Some(upload) = &mut self.upload else {
            return;
        };
        if now.saturating_duration_since(upload.asked_at) < ITEM_TIMEOUT {
            return;
        }
        if upload.retries < MAX_RETRIES {
            upload.retries += 1;
            upload.asked_at = now;
            request(upload, out);
            return;
        }
        let (system_id, component_id) = upload.peer;
        self.upload = None;
        let sender = MavHeader {
            system_id,
            component_id,
            sequence: 0,
        };
        ack(
            &sender,
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            MavMissionResult::MAV_MISSION_OPERATION_CANCELLED,
            out,
        );
    }

    /// Replaces the plan with `items`: the ack that says whether it did.
    fn replace(&mut self, items: Vec<MissionItem>) -> MavMissionResult {
        match self.plan.replace(items) {
            Ok(()) => MavMissionResult::MAV_MISSION_ACCEPTED,
            Err(MissionBusy) => MavMissionResult::MAV_MISSION_DENIED,
        }
    }

    /// Ends the upload from `sender` at item `last_seq` with `result`, and acks it.
    fn finish(
        &mut self,
        sender: &MavHeader,
        last_seq: u16,
        result: MavMissionResult,
        out: &mut Outbox,
    ) {
        self.upload = None;
        self.finished = Some(Finished {
            peer: peer(sender),
            last_seq,
            result,
        });
        ack(
            sender,
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            result,
            out,
        );
    }
}

fn peer(header: &MavHeader) -> (u8, u8) {
    (header.system_id, header.component_id)
}

/// Asks `upload`'s ground station for the item due next.
fn request(upload: &Upload, out: &mut Outbox) {
    let (target_system, target_component) = upload.peer;
    out.to_gcs
        .push(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
            // Below `count`, a `u16`.
            seq: u16::try_from(upload.items.len()).unwrap_or(u16::MAX),
            target_system,
            target_component,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        }));
}

/// `MISSION_ACK` with `result` for a `mission_type` transfer, addressed back to `sender`.
fn ack(
    sender: &MavHeader,
    mission_type: MavMissionType,
    result: MavMissionResult,
    out: &mut Outbox,
) {
    out.to_gcs.push(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: sender.system_id,
        target_component: sender.component_id,
        mavtype: result,
        mission_type,
        opaque_id: 0,
    }));
}
