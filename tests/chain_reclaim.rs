//! Reclaim timing in a status chain (protocol sec 5): each wait counts from
//! the later of the moment the status ahead is due and the moment the slot
//! is ready, never from the moment a deadline was served. The kernel runs
//! above the bus at budget, so every bus deadline can be served late by a
//! kernel body.

use osc_bus_controller::command::Command;
use osc_bus_controller::engine::{CHAIN_READY_LAG_US, DEFAULT_FLASH_STALL_US};
use osc_integration::sim::{
    BusEvent, HandlerCost, KernelLane, KernelLevel, Motion, Sim, Source, status,
};
use osc_protocol::build;
use osc_protocol::wire::{Id, Inst, Opcode, ResultCode};
use osc_servo_abi::table::control::addr::lifecycle::GOAL_VELOCITY;
use osc_servo_core::BaudRate;
use osc_servo_core::budget::{self, Body, Frame};

const ID: u8 = 1;
const TICKS_PER_US: u64 = budget::TICKS_PER_US as u64;
const START_US: u64 = 1_000;

/// A RESPONSE_DEADLINE off the kernel's 50 us grid: a reclaim's deadline
/// lands inside a kernel body.
const OFF_GRID_DEADLINE_US: u16 = 1_013;

/// A full uniform GREAD at 3M: 248 servos, the first 247 absent, the last
/// ready at the readiness lag (protocol sec 6), the kernel above the bus at
/// the moving budget and RESPONSE_DEADLINE off its grid. The last slot
/// reclaims 247 times (protocol sec 5), each reclaim served behind a kernel
/// body. Every further wait counts from the moment the reclaim was due, so
/// the lateness of one service never carries into the next. The bound: the
/// first wait starts at the later of the GREAD's end plus the reply gap and
/// the slot's readiness, both inside the readiness lag; 247 waits of one
/// RESPONSE_DEADLINE each put the last reclaim due within the lag plus 247
/// RESPONSE_DEADLINEs of the GREAD's end; its service and the deadline body
/// that starts the status wait out one kernel body at most, the lane's wall
/// time for that body. Counted from each service instead, every reclaim
/// adds its lateness (up to 27 us), far past one kernel body over 247 of
/// them. The attached bus controller collects the status, flagged.
#[test]
fn reclaim_cascade_counts_each_wait_from_the_reclaim_due() {
    let lane = KernelLane::at_budget(KernelLevel::AboveBus, Motion::Moving);
    let own = budget::frame(Frame::GreadSlot) - Frame::REPLY_ARMS * budget::body(Body::TxDone);
    let lag = CHAIN_READY_LAG_US as u64 * TICKS_PER_US;
    let held = (1..)
        .take_while(|us| lane.wall(us * TICKS_PER_US + own as u64) <= lag)
        .last()
        .expect("some backlog fits the readiness lag");
    let mut ids: Vec<Id> = (2..=248).map(Id::new).collect();
    ids.push(Id::new(ID));
    let silent = ids.len() as u64 - 1;
    let mut sim = Sim::new(BaudRate::B3000000);
    sim.attach_bus_controller();
    let s = sim.add_servo_with(ID, 0, OFF_GRID_DEADLINE_US);
    sim.set_handler_cost(s, HandlerCost::at_budget(Frame::GreadSlot));
    let until = START_US + 20_000 + (silent + 2) * (OFF_GRID_DEADLINE_US as u64 + 100);
    sim.set_kernel_lane(s, lane, until);
    sim.run_until(START_US);
    sim.bus_submit(Command::SetResponseDeadline {
        us: OFF_GRID_DEADLINE_US,
        flash_stall_us: DEFAULT_FLASH_STALL_US,
    })
    .unwrap();
    sim.run_until(START_US + 10);
    let _ = sim.bus_events();
    let mut p = [0u8; 252];
    let n = build::gread_uniform(&mut p, GOAL_VELOCITY, 4, &ids).unwrap();
    sim.bus_submit(Command::Exchange {
        id: Id::BROADCAST,
        inst: Inst::instruction(Opcode::Gread, 0),
        payload: &p[..n],
    })
    .unwrap();
    let mut frames = Vec::new();
    let mut t = START_US + 10;
    while sim.dispatched(s) == 0 {
        t += 1;
        assert!(t < START_US + 10_000, "the GREAD never dispatched");
        frames.extend(sim.run_until(t));
    }
    sim.preempt_before_ring_read(s, held);
    frames.extend(sim.run());
    let gread_end = frames
        .iter()
        .rfind(|f| f.from == Source::Host)
        .expect("the GREAD")
        .end;
    let last = frames
        .iter()
        .find(|f| f.from == Source::Servo(ID))
        .expect("the last slot's status");
    let deadline_body =
        HandlerCost::at_budget(Frame::GreadSlot).on_deadline_us as u64 * TICKS_PER_US;
    let bound =
        silent * OFF_GRID_DEADLINE_US as u64 * TICKS_PER_US + lag + lane.wall(deadline_body);
    assert!(
        last.at - gread_end <= bound,
        "the last status {} us after the GREAD, bound {} us",
        (last.at - gread_end) / TICKS_PER_US,
        bound / TICKS_PER_US
    );
    assert_eq!(status(last).0.result(), Some(ResultCode::PredecessorSilent));
    match sim.bus_events().first() {
        Some(BusEvent::Status { id, inst, .. }) => {
            assert_eq!(*id, ID);
            assert_eq!(
                Inst::from_byte(*inst).result(),
                Some(ResultCode::PredecessorSilent)
            );
        }
        other => panic!("the status was lost, got {other:?}"),
    }
}
