//! A burst of control messages between ticks: the flight controller's stack
//! (`FcLink::wire_linked`) keeps every one, so an `Arm` or `Regime` in the burst reaches the
//! `LinkCommander` and the latest `Command` flies (#808).

use assert2::{assert, check};
use stable_flight::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use stable_flight::{
    AttitudeCommand, Command, Commander, ControlInput, FlightRegime, VehicleState,
};
use stable_flight_link::fc::{FcLink, FcLinkConfig};
use stable_flight_link::loopback::{Loopback, LoopbackLink};
use stable_flight_link::{Control, MAX_FRAME_LEN, SendMessage, Uplink};

const DT_S: f32 = 0.004;

fn send_all<const N: usize>(companion: &mut LoopbackLink<'_, N>, controls: &[Control]) {
    let mut buf = [0u8; MAX_FRAME_LEN];
    for control in controls {
        companion
            .send_message(&Uplink::Control(control.clone()), &mut buf)
            .expect("the loopback has room");
    }
}

/// An attitude command whose throttle tells it apart.
fn command(throttle: f32) -> Control {
    Control::Command(Command::new(
        false,
        ControlInput::Attitude(AttitudeCommand {
            throttle,
            ..Default::default()
        }),
    ))
}

fn throttle(command: &Command) -> Option<f32> {
    match command.input {
        ControlInput::Attitude(attitude) => Some(attitude.throttle),
        _ => None,
    }
}

/// A poll's worth of controls between two ticks, the arm newest: none is dropped, and the
/// vehicle is armed after the tick.
#[test]
fn a_poll_of_controls_keeps_the_newest_arm() {
    let loopback = Loopback::<32>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<32, 16>::new();
    let config = FcLinkConfig::default();
    let (mut poller, _publisher, mut commander) = link.wire_linked(rx, tx, config);
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut burst = vec![Control::Heartbeat; config.max_frames_per_poll - 1];
    burst.push(Control::Arm(true));
    send_all(&mut companion, &burst);

    let stats = poller
        .poll(&mut stabilizer)
        .expect("the loopback can't fail");
    let command = commander.next_command(DT_S, &VehicleState::default());

    check!(stats.frames == config.max_frames_per_poll);
    check!(stats.dropped == 0);
    check!(
        command.arm,
        "the newest message, the arm, reached the commander"
    );
}

/// More controls than one poll reads, all sent before the first tick: each poll reads its
/// share, nothing is dropped, every `Arm` and `Regime` reaches the commander, and each tick
/// flies the latest command read so far.
#[test]
fn a_burst_longer_than_a_poll_reaches_the_commander_whole() {
    let loopback = Loopback::<32>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<32, 16>::new();
    let config = FcLinkConfig::default();
    let (mut poller, _publisher, mut commander) = link.wire_linked(rx, tx, config);
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    // 20 controls at 8 per poll: tick 1 reads 0..8, tick 2 8..16, tick 3 16..20. The arm
    // closes the first poll's share and the regime the second's, each the newest of its poll.
    let mut burst: Vec<Control> = (0..20).map(|i| command(i as f32 / 100.0)).collect();
    burst[7] = Control::Arm(true);
    burst[15] = Control::Regime(FlightRegime::Plane);
    send_all(&mut companion, &burst);

    // (frames read, armed, regime, throttle of the latest command read)
    let ticks = [
        (8, true, FlightRegime::Copter, 0.06),
        (8, true, FlightRegime::Plane, 0.14),
        (4, true, FlightRegime::Plane, 0.19),
        (0, true, FlightRegime::Plane, 0.19),
    ];
    for (tick, (frames, armed, regime, latest)) in ticks.into_iter().enumerate() {
        let stats = poller
            .poll(&mut stabilizer)
            .expect("the loopback can't fail");
        let command = commander.next_command(DT_S, &VehicleState::default());
        check!(stats.frames == frames, "tick {tick}");
        check!(stats.dropped == 0, "tick {tick}");
        check!(command.arm == armed, "tick {tick}");
        check!(command.regime == regime, "tick {tick}");
        check!(throttle(&command) == Some(latest), "tick {tick}");
    }
    assert!(poller.received().dropped == 0);
}

/// A control queue that can't hold one poll's worth is a wiring error, caught at
/// construction: a burst would drop its newest message.
#[test]
#[should_panic(expected = "control queue holds 7, fewer than max_frames_per_poll (8)")]
fn a_control_queue_smaller_than_a_poll_is_rejected() {
    let loopback = Loopback::<4>::new();
    let (_companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<16, 8, 8>::new();
    let _ = link.wire_linked(rx, tx, FcLinkConfig::default());
}
