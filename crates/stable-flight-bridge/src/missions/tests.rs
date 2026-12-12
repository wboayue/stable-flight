use std::sync::{Arc, Mutex};

use assert2::check;
use mavlink::Message;
use stable_flight_mavlink::mission::{Altitude, AltitudeFrame, GlobalPoint};

use super::*;
use crate::test_support::GCS;

const MISSION: MavMissionType = MavMissionType::MAV_MISSION_TYPE_MISSION;
const FENCE: MavMissionType = MavMissionType::MAV_MISSION_TYPE_FENCE;

/// A plan the test reads while the service holds it, refusing changes while `busy`.
#[derive(Debug, Default, Clone)]
struct Plan {
    items: Arc<Mutex<Vec<MissionItem>>>,
    busy: Arc<Mutex<bool>>,
}

impl Missions for Plan {
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        if *self.busy.lock().unwrap() {
            return Err(MissionBusy);
        }
        *self.items.lock().unwrap() = items;
        Ok(())
    }

    fn items(&self) -> Vec<MissionItem> {
        self.items.lock().unwrap().clone()
    }
}

fn service(plan: &Plan) -> MissionService {
    MissionService::new(Box::new(plan.clone()))
}

/// Waypoint `n`: 1e-5° north of the last, 10 m above home.
fn waypoint(n: u16) -> MissionItem {
    MissionItem::Waypoint {
        at: GlobalPoint {
            latitude_deg: 34.0 + f64::from(n) * 1e-5,
            longitude_deg: -120.0,
        },
        altitude: Altitude {
            up_m: 10.0,
            frame: AltitudeFrame::AboveHome,
        },
        hold_s: 0.0,
        acceptance_radius_m: None,
        heading_deg: None,
    }
}

fn count(count: u16, mission_type: MavMissionType) -> MISSION_COUNT_DATA {
    MISSION_COUNT_DATA {
        count,
        target_system: 1,
        target_component: 1,
        mission_type,
        opaque_id: 0,
    }
}

/// `item` as the ground station sends it, number `seq`.
fn sent(item: MissionItem, seq: u16) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        target_system: 1,
        target_component: 1,
        ..item.to_mavlink(seq)
    }
}

fn request(seq: u16) -> MISSION_REQUEST_INT_DATA {
    MISSION_REQUEST_INT_DATA {
        seq,
        target_system: 1,
        target_component: 1,
        mission_type: MISSION,
    }
}

fn list(mission_type: MavMissionType) -> MISSION_REQUEST_LIST_DATA {
    MISSION_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
        mission_type,
    }
}

fn clear(mission_type: MavMissionType) -> MISSION_CLEAR_ALL_DATA {
    MISSION_CLEAR_ALL_DATA {
        target_system: 1,
        target_component: 1,
        mission_type,
    }
}

/// The sequence number of each `MISSION_REQUEST_INT` in `out`, draining it.
fn requested(out: &mut Outbox) -> Vec<u16> {
    out.to_gcs
        .drain(..)
        .map(|msg| match msg {
            MavMessage::MISSION_REQUEST_INT(r) => r.seq,
            other => panic!("expected a request, got {}", other.message_name()),
        })
        .collect()
}

/// The one `MISSION_ACK` in `out`, draining it.
fn acked(out: &mut Outbox) -> MISSION_ACK_DATA {
    let sent = std::mem::take(&mut out.to_gcs);
    let [MavMessage::MISSION_ACK(ack)] = sent.as_slice() else {
        panic!("expected one ack, got {sent:?}");
    };
    check!((ack.target_system, ack.target_component) == (GCS.system_id, GCS.component_id));
    ack.clone()
}

/// Uploads `items` to `service` at `now`, the ground station answering every request.
fn upload(service: &mut MissionService, items: &[MissionItem], now: Instant) -> MISSION_ACK_DATA {
    let mut out = Outbox::default();
    let total = u16::try_from(items.len()).unwrap();
    service.on_count(&GCS, &count(total, MISSION), now, &mut out);
    for (seq, item) in (0..).zip(items) {
        check!(requested(&mut out) == [seq]);
        service.on_item(&GCS, &sent(*item, seq), now, &mut out);
    }
    acked(&mut out)
}

#[test]
fn takes_an_upload_item_by_item_and_acks_it() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let items = [waypoint(0), MissionItem::ReturnToLaunch, waypoint(2)];

    let ack = upload(&mut service, &items, Instant::now());

    check!(ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    check!(ack.mission_type == MISSION);
    check!(*plan.items.lock().unwrap() == items);
}

#[test]
fn reads_the_plan_back_as_it_was_at_the_count() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0), MissionItem::ReturnToLaunch];
    let mut service = service(&plan);
    let mut out = Outbox::default();

    service.on_request_list(&GCS, &list(MISSION), &mut out);
    let [MavMessage::MISSION_COUNT(listed)] = out.to_gcs.as_slice() else {
        panic!("expected a count, got {:?}", out.to_gcs);
    };
    check!(listed.count == 2);
    check!((listed.target_system, listed.target_component) == (GCS.system_id, GCS.component_id));
    out.to_gcs.clear();

    // A plan changed mid-read doesn't change what is read.
    plan.items.lock().unwrap().clear();
    for seq in [0, 1, 1] {
        service.on_request(&GCS, &request(seq), &mut out);
        let [MavMessage::MISSION_ITEM_INT(item)] = out.to_gcs.as_slice() else {
            panic!("expected item {seq}, got {:?}", out.to_gcs);
        };
        check!(item.seq == seq);
        check!((item.target_system, item.target_component) == (GCS.system_id, GCS.component_id));
        let expected = [waypoint(0), MissionItem::ReturnToLaunch][usize::from(seq)];
        check!(MissionItem::from_mavlink(item) == Ok(expected));
        out.to_gcs.clear();
    }

    service.on_request(&GCS, &request(2), &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE);

    // A fence ack doesn't end the mission read; the mission's does.
    service.on_ack(&MISSION_ACK_DATA {
        mission_type: FENCE,
        ..Default::default()
    });
    service.on_request(&GCS, &request(0), &mut out);
    check!(matches!(
        out.to_gcs.as_slice(),
        [MavMessage::MISSION_ITEM_INT(_)]
    ));
    out.to_gcs.clear();
    service.on_ack(&MISSION_ACK_DATA {
        mission_type: MISSION,
        ..Default::default()
    });
    service.on_request(&GCS, &request(0), &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE);
}

#[test]
fn has_no_fence_or_rally_plan() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0)];
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let other_types = [FENCE, MavMissionType::MAV_MISSION_TYPE_RALLY];

    for mission_type in other_types {
        service.on_request_list(&GCS, &list(mission_type), &mut out);
        let [MavMessage::MISSION_COUNT(listed)] = out.to_gcs.as_slice() else {
            panic!("{mission_type:?}: expected a count, got {:?}", out.to_gcs);
        };
        check!(listed.count == 0, "{mission_type:?}");
        check!(listed.mission_type == mission_type);
        out.to_gcs.clear();

        let read = MISSION_REQUEST_INT_DATA {
            mission_type,
            ..request(0)
        };
        service.on_request(&GCS, &read, &mut out);
        check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE);

        service.on_count(&GCS, &count(0, mission_type), Instant::now(), &mut out);
        let ack = acked(&mut out);
        check!(
            ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED,
            "{mission_type:?}: empty"
        );
        check!(ack.mission_type == mission_type);

        service.on_count(&GCS, &count(3, mission_type), Instant::now(), &mut out);
        check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_UNSUPPORTED);

        service.on_clear_all(&GCS, &clear(mission_type), &mut out);
        check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    }
    check!(
        *plan.items.lock().unwrap() == [waypoint(0)],
        "the mission plan untouched"
    );
}

#[test]
fn clears_the_plan() {
    // (how, mission type)
    let rows = [
        ("clear mission", Some(MISSION)),
        ("clear all", Some(MavMissionType::MAV_MISSION_TYPE_ALL)),
        ("upload of none", None),
    ];
    for (name, clear_type) in rows {
        let plan = Plan::default();
        *plan.items.lock().unwrap() = vec![waypoint(0)];
        let mut service = service(&plan);
        let mut out = Outbox::default();

        match clear_type {
            Some(mission_type) => service.on_clear_all(&GCS, &clear(mission_type), &mut out),
            None => service.on_count(&GCS, &count(0, MISSION), Instant::now(), &mut out),
        }

        let ack = acked(&mut out);
        check!(
            ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED,
            "{name}"
        );
        check!(plan.items.lock().unwrap().is_empty(), "{name}");
    }
}

#[test]
fn a_busy_plan_denies_changes_and_keeps_its_items() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0)];
    *plan.busy.lock().unwrap() = true;
    let mut service = service(&plan);
    let mut out = Outbox::default();

    let ack = upload(&mut service, &[waypoint(1), waypoint(2)], Instant::now());
    check!(
        ack.mavtype == MavMissionResult::MAV_MISSION_DENIED,
        "upload"
    );

    service.on_count(&GCS, &count(0, MISSION), Instant::now(), &mut out);
    check!(
        acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_DENIED,
        "upload of none"
    );

    service.on_clear_all(&GCS, &clear(MISSION), &mut out);
    check!(
        acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_DENIED,
        "clear"
    );

    check!(*plan.items.lock().unwrap() == [waypoint(0)]);
}

#[test]
fn rejects_the_whole_upload_for_an_item_it_cannot_fly() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0)];
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();

    service.on_count(&GCS, &count(3, MISSION), now, &mut out);
    service.on_item(&GCS, &sent(waypoint(1), 0), now, &mut out);
    check!(requested(&mut out) == [0, 1]);
    let loiter = MISSION_ITEM_INT_DATA {
        command: MavCmd::MAV_CMD_NAV_LOITER_UNLIM,
        ..sent(waypoint(2), 1)
    };
    service.on_item(&GCS, &loiter, now, &mut out);

    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_UNSUPPORTED);
    check!(
        *plan.items.lock().unwrap() == [waypoint(0)],
        "the plan as it was"
    );
    service.on_item(&GCS, &sent(waypoint(3), 2), now, &mut out);
    check!(out.to_gcs.is_empty(), "the upload is over");
}

#[test]
fn asks_again_for_an_item_out_of_turn() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();

    service.on_count(&GCS, &count(2, MISSION), now, &mut out);
    check!(requested(&mut out) == [0]);
    service.on_item(&GCS, &sent(waypoint(1), 1), now, &mut out);
    check!(requested(&mut out) == [0], "ahead");
    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(requested(&mut out) == [1]);
    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(requested(&mut out) == [1], "again");
    service.on_item(&GCS, &sent(waypoint(1), 1), now, &mut out);

    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    check!(*plan.items.lock().unwrap() == [waypoint(0), waypoint(1)]);
}

#[test]
fn ignores_items_that_are_not_for_the_upload() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();
    let other = MavHeader {
        system_id: 254,
        ..GCS
    };

    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(out.to_gcs.is_empty(), "no upload");

    service.on_count(&GCS, &count(1, MISSION), now, &mut out);
    out.to_gcs.clear();
    service.on_item(&other, &sent(waypoint(0), 0), now, &mut out);
    check!(out.to_gcs.is_empty(), "another ground station");
    service.on_count(&other, &count(1, MISSION), now, &mut out);
    let [MavMessage::MISSION_ACK(denied)] = out.to_gcs.as_slice() else {
        panic!("expected an ack, got {:?}", out.to_gcs);
    };
    check!(denied.mavtype == MavMissionResult::MAV_MISSION_DENIED);
    check!(denied.target_system == other.system_id);
    out.to_gcs.clear();
    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(
        acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED,
        "first upload goes on"
    );
    check!(*plan.items.lock().unwrap() == [waypoint(0)]);
    *plan.items.lock().unwrap() = Vec::new();
    service.on_count(&GCS, &count(1, MISSION), now, &mut out);
    out.to_gcs.clear();
    let fence_item = MISSION_ITEM_INT_DATA {
        mission_type: FENCE,
        ..sent(waypoint(0), 0)
    };
    service.on_item(&GCS, &fence_item, now, &mut out);
    check!(out.to_gcs.is_empty(), "a fence item");
    check!(plan.items.lock().unwrap().is_empty());
}

#[test]
fn a_new_count_starts_over() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();

    service.on_count(&GCS, &count(3, MISSION), now, &mut out);
    service.on_item(&GCS, &sent(waypoint(9), 0), now, &mut out);
    out.to_gcs.clear();

    let ack = upload(&mut service, &[waypoint(0)], now);
    check!(ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    check!(*plan.items.lock().unwrap() == [waypoint(0)]);
}

#[test]
fn asks_again_after_a_timeout_then_cancels() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let start = Instant::now();

    service.on_count(&GCS, &count(2, MISSION), start, &mut out);
    service.on_item(&GCS, &sent(waypoint(0), 0), start, &mut out);
    check!(requested(&mut out) == [0, 1]);

    let just_before = start + ITEM_TIMEOUT - Duration::from_millis(1);
    service.poll(just_before, &mut out);
    check!(out.to_gcs.is_empty(), "not yet");

    let mut now = start;
    for retry in 1..=MAX_RETRIES {
        now += ITEM_TIMEOUT;
        service.poll(now, &mut out);
        check!(requested(&mut out) == [1], "retry {retry}");
    }
    now += ITEM_TIMEOUT;
    service.poll(now, &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_OPERATION_CANCELLED);
    check!(plan.items.lock().unwrap().is_empty());

    now += ITEM_TIMEOUT;
    service.poll(now, &mut out);
    check!(out.to_gcs.is_empty(), "over");
}

#[test]
fn an_answer_restarts_the_timeout_and_the_retries() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let start = Instant::now();

    service.on_count(&GCS, &count(2, MISSION), start, &mut out);
    let mut now = start;
    for _ in 0..MAX_RETRIES {
        now += ITEM_TIMEOUT;
        service.poll(now, &mut out);
    }
    check!(requested(&mut out) == [0; MAX_RETRIES as usize + 1]);

    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(requested(&mut out) == [1]);
    for _ in 0..MAX_RETRIES {
        now += ITEM_TIMEOUT;
        service.poll(now, &mut out);
    }
    check!(
        requested(&mut out) == [1; MAX_RETRIES as usize],
        "a full set of retries"
    );
}

#[test]
fn acks_a_last_item_sent_again() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();
    let items = [waypoint(0), waypoint(1)];

    upload(&mut service, &items, now);
    service.on_item(&GCS, &sent(items[1], 1), now, &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);

    service.on_item(&GCS, &sent(items[0], 0), now, &mut out);
    check!(out.to_gcs.is_empty(), "not the last item");
}

#[test]
fn takes_a_plan_kept_elsewhere() {
    let first = Plan::default();
    let mut service = service(&first);
    let second = Plan::default();
    *second.items.lock().unwrap() = vec![waypoint(7)];
    let mut out = Outbox::default();

    service.on_count(&GCS, &count(2, MISSION), Instant::now(), &mut out);
    service.set_plan(Box::new(second.clone()));
    service.on_request_list(&GCS, &list(MISSION), &mut out);
    let names: Vec<_> = out.to_gcs.iter().map(MavMessage::message_name).collect();
    check!(names == ["MISSION_REQUEST_INT", "MISSION_COUNT"]);
    let Some(MavMessage::MISSION_COUNT(listed)) = out.to_gcs.last() else {
        unreachable!()
    };
    check!(listed.count == 1);
    service.on_item(&GCS, &sent(waypoint(0), 0), Instant::now(), &mut out);
    check!(
        out.to_gcs.len() == 2,
        "the upload to the first plan is over"
    );
}
