//! The rescue pulse's length bounds (protocol sec 8.1), swept over every
//! sampler phase the sim resolves (one tick of the 50 us kernel-tick grid
//! the chip's idle wakes follow), every bus rate, and the servo's own TX.
//!
//! The detector (`ServoBus::sample_rescue`) samples the pin once per
//! main-loop wake. A sample with the line high, the servo transmitting, or
//! ring progress since the last sample restarts the window. The first
//! sample past that anchors it, and the first sample at least
//! `RESCUE_LOW_US` of servo clock past the anchor declares. The pulse's own
//! `0x00` rings a break-length in, so the anchor is the second sample past
//! that ring. On the grid the declaration therefore lands between ring +
//! 300 us + one period and ring + 300 us + two periods.

use osc_integration::sim::{Sim, Source, WireFrame, instruction};
use osc_protocol::wire::{MAX_PAYLOAD, Opcode, RESCUE_PULSE_ALWAYS_US, RESCUE_PULSE_MIN_US};
use osc_servo_abi::table::config::DEFAULT_RESPONSE_DEADLINE_US;
use osc_servo_core::BaudRate;
use osc_servo_core::budget::TICK_PERIOD;

const ID5: u8 = 5;
const T: u64 = 48;
/// The sampler grid, one main-loop wake per kernel tick.
const PERIOD: u64 = TICK_PERIOD as u64;
/// protocol sec 8.1: a servo never switches on a shorter low.
const NEVER_US: u64 = RESCUE_PULSE_MIN_US as u64;
/// protocol sec 8.1: a servo always switches on an unbroken low this long.
const ALWAYS_US: u64 = RESCUE_PULSE_ALWAYS_US as u64;
/// The servo clock error the break detector is sized for (5 %). A fast
/// clock shortens the 300 us window in wire time, a slow one stretches it.
const FAST_PPM: i32 = 50_000;
const SLOW_PPM: i32 = -50_000;
const AT_US: u64 = 20_000;
const RATES: [BaudRate; 4] = BaudRate::ALL;

fn servo_at(rate: BaudRate, skew_ppm: i32, phase: u64) -> (Sim, usize) {
    let mut sim = Sim::new(rate);
    let s = sim.add_servo_with(ID5, skew_ppm, DEFAULT_RESPONSE_DEADLINE_US);
    sim.set_line_sample_phase(phase);
    (sim, s)
}

/// A main-loop sample at every whole us over `[from_us, to_us)`, on top of
/// the grid. It stands for wakes as dense as the other vectors could make them.
fn dense(sim: &mut Sim, from_us: u64, to_us: u64) {
    for us in from_us..to_us {
        sim.sample_line_at(us);
    }
}

/// The first declaration, in ticks after the start of a `len_us` low that
/// starts at `AT_US` on an idle bus.
fn pulse(rate: BaudRate, skew_ppm: i32, phase: u64, len_us: u64, dense_wakes: bool) -> Option<u64> {
    let (mut sim, s) = servo_at(rate, skew_ppm, phase);
    if dense_wakes {
        dense(&mut sim, AT_US, AT_US + len_us + 1);
    }
    sim.hold_line_low_at(AT_US, len_us);
    sim.run();
    sim.rescue_declarations(s).first().map(|&t| t - AT_US * T)
}

fn servo_frames(frames: &[WireFrame]) -> impl Iterator<Item = &WireFrame> {
    frames.iter().filter(|f| matches!(f.from, Source::Servo(_)))
}

fn read_200() -> Vec<u8> {
    instruction(ID5, Opcode::Read, 0, &[0, 0, 200, 0])
}

/// The wire span `(at, end)` of the reply to a 200-byte READ sent at `AT_US`.
fn reply_span(rate: BaudRate) -> (u64, u64) {
    let mut sim = Sim::new(rate);
    sim.add_servo(ID5);
    sim.host_send_at(AT_US, &read_200());
    let frames = sim.run();
    let r = servo_frames(&frames).next().expect("the READ is answered");
    (r.at, r.end)
}

/// A low that starts halfway through the servo's own reply and holds
/// `tail_us` past the reply's last byte. Returns the first declaration in
/// ticks after that byte, and the replies the run recorded.
fn pulse_mid_reply(
    rate: BaudRate,
    span: (u64, u64),
    phase: u64,
    tail_us: u64,
) -> (Option<u64>, usize) {
    let (mut sim, s) = servo_at(rate, 0, phase);
    sim.host_send_at(AT_US, &read_200());
    let start_us = (span.0 + span.1) / 2 / T;
    let end_us = span.1.div_ceil(T);
    sim.hold_line_low_at(start_us, end_us - start_us + tail_us);
    let frames = sim.run();
    let replies = servo_frames(&frames).count();
    let d = sim.rescue_declarations(s).first().map(|&t| t - span.1);
    (d, replies)
}

/// The window the sim measures, printed with `--nocapture`. On the kernel
/// tick grid the declaration moves across exactly one sample period with
/// the phase, at every rate, and the whole window sits inside the protocol
/// sec 8.1 bounds. Wakes as dense as a us and a 5 % clock error move its
/// edges, and they stay inside too.
#[test]
fn rescue_window_spans_one_sample_period() {
    let mut never = u64::MAX;
    let mut always = 0;
    for rate in RATES {
        let d: Vec<u64> = (0..PERIOD)
            .map(|phase| pulse(rate, 0, phase, ALWAYS_US, false).expect("800 us declares"))
            .collect();
        let (lo, hi) = (*d.iter().min().unwrap(), *d.iter().max().unwrap());
        println!(
            "{rate:?}: longest never {:.3} us, shortest always {:.3} us",
            lo as f64 / T as f64,
            (hi + 1) as f64 / T as f64
        );
        assert_eq!(hi - lo, PERIOD - 1, "{rate:?}");
        never = never.min(lo);
        always = always.max(hi + 1);
    }
    println!(
        "grid window: never at or under {:.3} us, always at {:.3} us or more",
        never as f64 / T as f64,
        always as f64 / T as f64
    );
    assert!(never >= NEVER_US * T);
    assert!(always <= ALWAYS_US * T);

    // The edges under the adversarial cases.
    let low = RATES
        .iter()
        .flat_map(|&r| (0..PERIOD).map(move |p| (r, p)))
        .map(|(r, p)| pulse(r, FAST_PPM, p, ALWAYS_US, true).expect("800 us declares"))
        .min()
        .unwrap();
    let high = RATES
        .iter()
        .flat_map(|&r| (0..PERIOD).map(move |p| (r, p)))
        .map(|(r, p)| pulse(r, SLOW_PPM, p, ALWAYS_US, false).expect("800 us declares"))
        .max()
        .unwrap();
    println!(
        "dense wakes, clock 5 % fast: never at or under {:.3} us; grid, clock 5 % slow: always at {:.3} us or more",
        low as f64 / T as f64,
        (high + 1) as f64 / T as f64
    );
    assert!(low >= NEVER_US * T);
    assert!(high < ALWAYS_US * T);
}

/// protocol sec 8.1: an unbroken low of 800 us switches the servo at every
/// rate and every sampler phase, on the sparsest wakes the chip has (the
/// kernel tick alone), with its clock exact or 5 % slow.
#[test]
fn a_low_of_800_us_always_rescues() {
    for rate in RATES {
        for skew in [0, SLOW_PPM] {
            for phase in 0..PERIOD {
                let d = pulse(rate, skew, phase, ALWAYS_US, false);
                assert!(d.is_some(), "{rate:?} skew {skew} phase {phase}");
            }
        }
    }
}

/// protocol sec 8.1: a low just under 250 us never switches the servo, at
/// every rate and every sampler phase, on the kernel-tick grid and with
/// wakes every us on a clock 5 % fast (the shortest declaration the
/// detector can make).
#[test]
fn a_low_under_250_us_never_rescues() {
    for rate in RATES {
        for phase in 0..PERIOD {
            for skew in [0, FAST_PPM] {
                let d = pulse(rate, skew, phase, NEVER_US - 1, false);
                assert_eq!(d, None, "{rate:?} skew {skew} phase {phase}");
            }
        }
        for phase in 0..PERIOD {
            let d = pulse(rate, FAST_PPM, phase, NEVER_US - 1, true);
            assert_eq!(d, None, "{rate:?} dense phase {phase}");
        }
    }
}

/// protocol sec 8.1: a servo does not measure its own transmission. A low
/// that starts mid-reply counts from the reply's last byte: 800 us past it
/// always switches, and a tail just under 250 us never does, at every rate
/// and sampler phase. The reply itself goes out whole.
#[test]
fn a_low_counts_from_the_end_of_own_tx() {
    for rate in RATES {
        let span = reply_span(rate);
        for phase in 0..PERIOD {
            let (d, replies) = pulse_mid_reply(rate, span, phase, ALWAYS_US);
            assert_eq!(replies, 1, "{rate:?} phase {phase}");
            let d = d.unwrap_or_else(|| panic!("{rate:?} phase {phase}: no declaration"));
            assert!(d < ALWAYS_US * T, "{rate:?} phase {phase}");
            let (d, _) = pulse_mid_reply(rate, span, phase, NEVER_US - 1);
            assert_eq!(d, None, "{rate:?} phase {phase}");
        }
    }
}

/// The longest lows legal traffic makes at the slowest rate never switch:
/// a law break (10 bit-times, 20 us at 0.5 M) with wakes every us, and a
/// maximal WRITE of zeros read low at every sample across its whole wire
/// time (the worst case, every wake landing on a low bit). Each completed
/// character moves the ring and restarts the window.
#[test]
fn traffic_at_500k_never_rescues() {
    let rate = BaudRate::B500000;
    for phase in 0..PERIOD {
        assert_eq!(
            pulse(rate, FAST_PPM, phase, 20, true),
            None,
            "break phase {phase}"
        );
    }

    let payload = [0u8; MAX_PAYLOAD as usize];
    let frame = instruction(ID5, Opcode::Write, 0, &payload);
    // The sim's host break, then one byte-time per data byte.
    let wire_us = 28 + (frame.len() as u64 - 1) * 20;
    for phase in (0..PERIOD).step_by(T as usize) {
        let (mut sim, s) = servo_at(rate, FAST_PPM, phase);
        dense(&mut sim, AT_US, AT_US + wire_us);
        sim.host_send_at(AT_US, &frame);
        // The hold's own break wake falls on the frame's break and is
        // served as one with it (protocol sec 3.4).
        sim.hold_line_low_at(AT_US, wire_us);
        let frames = sim.run();
        assert_eq!(
            servo_frames(&frames).count(),
            1,
            "phase {phase}: {frames:#?}"
        );
        assert!(sim.rescue_declarations(s).is_empty(), "phase {phase}");
    }
}

/// protocol sec 8.1: the bus controller's rescue (its `RESCUE_HOLD_US` hold)
/// switches the servo at every rate and sampler phase, and the declaration
/// comes inside the 800 us bound.
#[test]
fn bus_controller_rescue_hold_switches_the_servo() {
    for rate in RATES {
        for phase in 0..PERIOD {
            let mut sim = Sim::new(rate);
            sim.attach_bus_controller();
            let s = sim.add_servo(ID5);
            sim.set_line_sample_phase(phase);
            sim.idle(1_000);
            let start = sim.now_us() * T;
            sim.bus_submit(osc_bus_controller::command::Command::Rescue)
                .unwrap();
            sim.run();
            let d = sim.rescue_declarations(s).first().map(|&t| t - start);
            assert!(
                d.is_some_and(|d| d < ALWAYS_US * T),
                "{rate:?} phase {phase}: {d:?}"
            );
        }
    }
}
