//! Bus controller in the loop: the production `osc_bus_controller` engine over
//! sim providers, closing both columns of the grid inside the DES - production
//! bus scheduling against the production servo stack on one modeled wire.
//!
//! The provider shapes mirror `providers.rs` (shared `Rc` state the `Sim`
//! also holds): the controller's ring is fed by the same wire deliveries the
//! servo rings get (minus its own TX - the no-echo contract), every break
//! it hears is marked [`BUS_MARK_LAG_US`] after the break ends (the
//! adapter's break detector and its service), the deadline schedules
//! `BusCompare` events, and the TX wire schedules the same
//! `WireBreak`/`WireData` events a scripted `host_send` would. The frame
//! store stands in for the adapter's request buffer: the wire sends from
//! it and checks at the last byte that the span did not change.

use std::cell::{Cell, RefCell, UnsafeCell};
use std::ops::Range;
use std::rc::Rc;
use std::vec::Vec;

use dma_buffers::ring::Ring;
use osc_adapter_core::pipe::REQUEST_BUFFER_LEN;
use osc_bus_controller::engine::{BusController, Terminal};
use osc_bus_controller::traits::{
    AfterSend, Deadline, FrameStore, Providers, RateRefused, RxRing, TxWire, UsartBaud,
};
use osc_servo_abi::baud::BaudRate;

use super::core::{Core, Event, TICKS_PER_US, Talker, break_ticks, byte_ticks};
use super::providers::{BaudState, DeadlineState, RingBytes, RingState};

/// One engine event, copied out of the ring for the harness.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BusEvent {
    Status {
        slot: u8,
        id: u8,
        inst: u8,
        payload: Vec<u8>,
    },
    Done(Terminal),
    /// An instrument wire op closed (raw send / burst / pulse). Never
    /// produced without `instrument`.
    WireDone {
        tick: u32,
    },
}

/// Break end to the mark's publication at budget: the adapter's break
/// detector latches at the end of the low span and its vector, above the
/// engine's class, reads the ring count. The silicon body measures 0.6 us
/// at most; a mark is exact while it lands before the next byte (one
/// byte-time, 3.3 us at 3M).
pub const BUS_MARK_LAG_US: u64 = 3;

/// The adapter's mark buffer depth (`RxRing::marks`).
const MARKS_LEN: usize = 256;

type Marks = [u32; MARKS_LEN];

pub struct MarkState {
    // Leaked: a ring view needs storage that lives for the whole program.
    marks: &'static UnsafeCell<Marks>,
    marked: Cell<u32>,
    /// A detector latch awaiting service: a second break inside it
    /// coalesces into the same mark.
    pending: Cell<bool>,
}

impl MarkState {
    pub fn new() -> Rc<Self> {
        Rc::new(Self {
            marks: Box::leak(Box::new(UnsafeCell::new([0; MARKS_LEN]))),
            marked: Cell::new(0),
            pending: Cell::new(false),
        })
    }

    /// The detector latched; false if a service was already pending.
    pub fn latch(&self) -> bool {
        !self.pending.replace(true)
    }

    /// The service: mark the last ringed byte, as the chip's vector does
    /// from the DMA count.
    pub fn publish(&self, ring: &RingState) {
        self.pending.set(false);
        let n = self.marked.get();
        // SAFETY: single-threaded harness; the Sim publishes only between
        // engine calls, never while a slice of the marks is live.
        unsafe {
            self.marks
                .get()
                .cast::<u32>()
                .add(n as usize % MARKS_LEN)
                .write(ring.written().wrapping_sub(1))
        };
        self.marked.set(n.wrapping_add(1));
    }
}

/// The adapter's request buffer, which the engine sends frames from, and
/// the span the wire reads with its bytes as they were sent.
pub struct StoreState {
    bytes: UnsafeCell<[u8; REQUEST_BUFFER_LEN]>,
    in_flight: RefCell<Option<(usize, Vec<u8>)>>,
}

impl StoreState {
    pub fn new() -> Rc<Self> {
        Rc::new(Self {
            bytes: UnsafeCell::new([0; REQUEST_BUFFER_LEN]),
            in_flight: RefCell::new(None),
        })
    }

    /// The bytes at `range`, built from the raw pointer as the adapter's
    /// provider builds them: a slice covers only the bytes its holder owns.
    #[allow(clippy::mut_from_ref)]
    fn slice(&self, range: Range<usize>) -> &mut [u8] {
        assert!(range.start <= range.end && range.end <= REQUEST_BUFFER_LEN);
        // SAFETY: in bounds by the assert. Single-threaded harness: each
        // caller asks for bytes no other live slice covers.
        unsafe {
            std::slice::from_raw_parts_mut(
                self.bytes.get().cast::<u8>().add(range.start),
                range.len(),
            )
        }
    }

    /// A copy of the bytes at `range`.
    pub fn read(&self, range: Range<usize>) -> Vec<u8> {
        self.slice(range).to_vec()
    }

    /// Writes `bytes` at `at`, as the adapter's USB controller does.
    pub fn write(&self, at: usize, bytes: &[u8]) {
        self.slice(at..at + bytes.len()).copy_from_slice(bytes);
    }

    /// The span's last byte left: its bytes are as they were sent.
    pub fn check_in_flight(&self) {
        if let Some((at, bytes)) = self.in_flight.borrow_mut().take() {
            assert_eq!(
                self.read(at..at + bytes.len()),
                bytes,
                "the bytes of the frame on the wire changed"
            );
        }
    }
}

pub struct BusStore(pub Rc<StoreState>);

impl FrameStore for BusStore {
    const LEN: usize = REQUEST_BUFFER_LEN;

    fn bytes(&mut self, range: Range<usize>) -> &mut [u8] {
        self.0.slice(range)
    }
}

pub struct BusRing(pub Rc<RingState>, pub Rc<MarkState>);

impl RxRing for BusRing {
    type Bytes = RingBytes;
    type Marks = Marks;

    fn bytes(&self) -> Ring<RingBytes> {
        self.0.ring()
    }

    fn written(&self) -> u32 {
        self.0.written()
    }

    fn marks(&self) -> Ring<Marks> {
        // SAFETY: leaked storage, valid for the program; see
        // `MarkState::publish`.
        unsafe { Ring::from_ptr(self.1.marks.get().cast_const()) }
    }

    fn marked(&self) -> u32 {
        self.1.marked.get()
    }
}

/// Crystal-clocked bus controller deadline: the sim clock IS its clock (no
/// skew - the host is the syntonization root).
pub struct BusDeadline {
    core: Rc<RefCell<Core>>,
    state: Rc<DeadlineState>,
}

impl Deadline for BusDeadline {
    const TICKS_PER_US: u32 = TICKS_PER_US as u32;

    fn now(&self) -> u32 {
        self.core.borrow().now() as u32
    }

    fn set(&mut self, at: u32) {
        let generation = self.state.bump();
        let sim_now = self.core.borrow().now();
        let delta = at.wrapping_sub(sim_now as u32);
        // A past `at` fires immediately (pend-on-past, the chip contract).
        let delta = if delta > i32::MAX as u32 {
            0
        } else {
            delta as u64
        };
        self.core
            .borrow_mut()
            .schedule(Event::BusCompare { generation }, sim_now + delta);
    }

    fn cancel(&mut self) {
        self.state.bump();
    }
}

/// The bus controller's TX onto the shared wire. Break/byte events mirror the
/// scripted `host_send` path; the frame record finalizes off scheduled
/// `HostFrameEnd` events so bare CAL-train breaks and full frames both
/// record like their scripted twins.
pub struct BusWire {
    core: Rc<RefCell<Core>>,
    baud: Rc<BaudState>,
    store: Rc<StoreState>,
    /// End tick of the last-scheduled unit; the next unit starts at
    /// `max(cursor, now)`.
    tx_cursor: Cell<u64>,
    /// A sent break not yet claimed by a frame body: flushed as an empty
    /// recorded frame by the next unit (CAL train marks).
    bare_break: Cell<Option<u64>>,
    /// Rescue pulse start while the line is held dominant.
    low_since: Cell<Option<u64>>,
}

impl TxWire for BusWire {
    fn claim(&mut self) {
        let now = self.core.borrow().now();
        self.tx_cursor.set(self.tx_cursor.get().max(now));
    }

    fn send_break(&mut self) {
        self.store.check_in_flight();
        let baud = self.baud.current();
        let mut c = self.core.borrow_mut();
        let now = c.now();
        // Flush a preceding bare break's record before its successor begins.
        if let Some(end) = self.bare_break.take() {
            c.schedule(Event::HostFrameEnd, end.max(now));
        }
        let start = self.tx_cursor.get().max(now);
        let end = start + break_ticks(baud);
        c.claim(Talker::Host, start, end);
        c.schedule(
            Event::WireBreak {
                talker: Talker::Host,
                baud,
                break_start: start,
            },
            end,
        );
        self.tx_cursor.set(end);
        self.bare_break.set(Some(end));
    }

    // The controller's ring leaves out its own bytes by talker and is never
    // muted, so the end of a send has no receiver to turn on.
    fn send(&mut self, span: &[u8], _after: AfterSend) {
        let at = (span.as_ptr() as usize).wrapping_sub(self.store.bytes.get() as usize);
        assert!(
            at + span.len() <= REQUEST_BUFFER_LEN,
            "a span outside the frame store"
        );
        self.store.check_in_flight();
        *self.store.in_flight.borrow_mut() = Some((at, span.to_vec()));
        // The break heads this frame - one record, no bare flush.
        let framed = self.bare_break.take().is_some();
        let baud = self.baud.current();
        let bt = byte_ticks(baud);
        let mut c = self.core.borrow_mut();
        let start = self.tx_cursor.get().max(c.now());
        if !framed {
            c.last_breakless_tx = Some(start + span.len() as u64 * bt);
        }
        for (k, &b) in span.iter().enumerate() {
            c.schedule(
                Event::WireData {
                    talker: Talker::Host,
                    byte: b,
                    baud,
                },
                start + (k as u64 + 1) * bt,
            );
        }
        let end = start + span.len() as u64 * bt;
        c.claim(Talker::Host, start, end);
        c.schedule(Event::HostFrameEnd, end);
        c.schedule(Event::BusTxDone, end);
        self.tx_cursor.set(end);
    }

    fn hold_low(&mut self) {
        self.store.check_in_flight();
        let mut c = self.core.borrow_mut();
        let now = c.now();
        // Width is unknowable here (instrument pulses are arbitrary): the
        // hold stays open, the samplers pumping, until release.
        c.hold_low(now, u64::MAX);
        self.low_since.set(Some(now));
    }

    fn release(&mut self) {
        // The TX DMA stops here: the span's bytes are free from now on.
        self.store.check_in_flight();
        let mut c = self.core.borrow_mut();
        let now = c.now();
        if let Some(end) = self.bare_break.take() {
            // Last CAL-train break: its record closes after delivery.
            c.schedule(Event::HostFrameEnd, end.max(now));
        }
        if let Some(start) = self.low_since.take() {
            c.claim(Talker::Host, start, now);
            c.release_low(now);
            // The pulse's one break wake is modeled at the rise, its 0x00 in
            // the sim's wake order.
            let baud = self.baud.current();
            c.schedule(Event::StrayBreak { baud }, now);
        }
    }
}

pub struct BusUsart(pub Rc<BaudState>);

impl UsartBaud for BusUsart {
    fn apply(&mut self, baud: BaudRate) {
        self.0.apply(baud);
    }

    fn apply_raw(&mut self, bps: u32) -> Result<(), RateRefused> {
        // The sim's waveform machinery is catalog-rate-quantized; an
        // off-catalog divisor models as the nearest rate (sub-percent
        // detunes are silicon-only physics).
        let nearest = [
            BaudRate::B500000,
            BaudRate::B1000000,
            BaudRate::B2000000,
            BaudRate::B3000000,
        ]
        .into_iter()
        .min_by_key(|r| r.as_hz().abs_diff(bps))
        .unwrap_or_default();
        self.0.apply(nearest);
        Ok(())
    }
}

/// The instrument side of the sim's bus controller.
#[cfg(feature = "instrument")]
pub mod bench {
    use std::cell::RefCell;
    use std::collections::VecDeque;

    use osc_bus_controller::traits::EdgeCapture;

    #[derive(Default)]
    struct Captures {
        falls: VecDeque<u16>,
        rises: VecDeque<u16>,
        /// A fall and its rise that land after the next rises read.
        torn: Option<(u16, u16)>,
    }

    std::thread_local! {
        static CAPTURES: RefCell<Captures> = RefCell::default();
    }

    /// Edge capture has no wire model (hardware-stamped pin transitions are
    /// silicon-only by nature): drains answer the ticks a test staged, empty
    /// by default. A handle: every handle on a thread shares one set of
    /// captures, as every handle on a chip shares its capture rings.
    #[derive(Default)]
    pub struct BusEdges;

    impl BusEdges {
        /// Captures waiting in the two rings.
        pub fn stage(&mut self, falls: &[u16], rises: &[u16]) {
            CAPTURES.with_borrow_mut(|c| {
                c.falls.extend(falls);
                c.rises.extend(rises);
            });
        }

        /// An edge pair that lands between the two ring reads of the next
        /// drain: after its rises are read, before its falls are.
        pub fn land_during_next_drain(&mut self, fall: u16, rise: u16) {
            CAPTURES.with_borrow_mut(|c| c.torn = Some((fall, rise)));
        }
    }

    fn pop(ring: &mut VecDeque<u16>, out: &mut [u16]) -> usize {
        let n = out.len().min(ring.len());
        for (slot, t) in out.iter_mut().zip(ring.drain(..n)) {
            *slot = t;
        }
        n
    }

    impl EdgeCapture for BusEdges {
        fn drain_falls(&mut self, out: &mut [u16]) -> usize {
            CAPTURES.with_borrow_mut(|c| pop(&mut c.falls, out))
        }
        fn drain_rises(&mut self, out: &mut [u16]) -> usize {
            CAPTURES.with_borrow_mut(|c| {
                let n = pop(&mut c.rises, out);
                if let Some((fall, rise)) = c.torn.take() {
                    c.falls.push_back(fall);
                    c.rises.push_back(rise);
                }
                n
            })
        }
        fn overflow(&self) -> bool {
            false
        }
        fn reset(&mut self) {
            CAPTURES.with_borrow_mut(|c| {
                c.falls.clear();
                c.rises.clear();
            });
        }
    }
}

/// Provider bundle for the sim's bus controller.
pub struct SimBusProviders;

impl Providers for SimBusProviders {
    type Ring = BusRing;
    type Deadline = BusDeadline;
    type Tx = BusWire;
    type Baud = BusUsart;
    type Store = BusStore;
}

#[cfg(feature = "instrument")]
impl osc_bus_controller::traits::InstrumentProviders for SimBusProviders {
    type Edges = bench::BusEdges;
}

/// The attached bus controller: the production engine plus the shared
/// handles the `Sim` feeds during wire delivery.
pub struct SimBusController {
    pub bus: BusController<SimBusProviders>,
    pub ring: Rc<RingState>,
    pub marks: Rc<MarkState>,
    /// Break end to mark, ticks ([`BUS_MARK_LAG_US`] unless a scenario
    /// overrides it).
    pub mark_lag: u64,
    pub deadline: Rc<DeadlineState>,
    pub baud: Rc<BaudState>,
    pub store: Rc<StoreState>,
    pub events: Vec<BusEvent>,
}

impl SimBusController {
    pub fn build(core: &Rc<RefCell<Core>>, rate: BaudRate) -> Self {
        let ring = RingState::new();
        let marks = MarkState::new();
        let deadline = DeadlineState::new();
        let baud = BaudState::new(rate);
        let store = StoreState::new();
        let bus = BusController::new(
            BusRing(ring.clone(), marks.clone()),
            BusDeadline {
                core: core.clone(),
                state: deadline.clone(),
            },
            BusWire {
                core: core.clone(),
                baud: baud.clone(),
                store: store.clone(),
                tx_cursor: Cell::new(0),
                bare_break: Cell::new(None),
                low_since: Cell::new(None),
            },
            BusUsart(baud.clone()),
            BusStore(store.clone()),
            rate,
        );
        Self {
            bus,
            ring,
            marks,
            mark_lag: BUS_MARK_LAG_US * TICKS_PER_US,
            deadline,
            baud,
            store,
            events: Vec::new(),
        }
    }
}
