//! The production protocol server of osc-adapter-core in front of the
//! production engine and a simulated servo, with the osc-adapter-protocol
//! crate as the client's codec: both ends of the OSC adapter protocol agree
//! on every byte (adapter-protocol sec 3 to 9).

use osc_adapter_core::server::{MAX_REQUEST, MAX_RESPONSE};
use osc_adapter_protocol::EncodeError;
use osc_adapter_protocol::code::{BusMode, ErrorCode, Expect, Features, Outcome};
use osc_adapter_protocol::envelope::{self, SEQ_NONE};
use osc_adapter_protocol::kind;
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::response::{OscFrame, Response};
use osc_adapter_protocol::result::{Exchange, Info, VERSION};
use osc_integration::sim::Sim;
use osc_protocol::build;
use osc_protocol::wire::{Inst, Opcode, ResultCode};
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table::control::addr::tel::{TEL_CHUNK0_ADDR, TEL_COUNT};
use osc_servo_abi::table::telemetry::addr::tick::I_TICK_COUNTS;
use osc_servo_core::tel::Chunks;

const ID5: u8 = 5;

/// One response record as the client reads it.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Got {
    Frame { seq: u16, slot: u8, frame: Vec<u8> },
    Done { seq: u16, kind: u8, result: Vec<u8> },
    Error { seq: u16, kind: u8, code: ErrorCode },
}

impl Got {
    fn seq(&self) -> u16 {
        match *self {
            Got::Frame { seq, .. } | Got::Done { seq, .. } | Got::Error { seq, .. } => seq,
        }
    }

    fn ends_request(&self) -> bool {
        !matches!(self, Got::Frame { .. })
    }
}

/// Splits the adapter's stream by `len` and parses each response.
fn records(stream: &[u8]) -> Vec<Got> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < stream.len() {
        let (rec, used) = envelope::split(&stream[at..], MAX_RESPONSE)
            .expect("no framing breach")
            .expect("a whole record");
        out.push(match Response::parse(&rec).expect("a response") {
            Response::Frame { slot, frame } => Got::Frame {
                seq: rec.seq,
                slot,
                frame: frame.to_vec(),
            },
            Response::Done { kind, result } => Got::Done {
                seq: rec.seq,
                kind,
                result: result.to_vec(),
            },
            Response::Error { kind, code } => Got::Error {
                seq: rec.seq,
                kind,
                code,
            },
            other => panic!("{other:?}"),
        });
        at += used;
    }
    out
}

fn encode(r: &Request<'_>, seq: u16) -> Vec<u8> {
    let mut v = vec![0; r.encoded_len()];
    let n = r.encode(&mut v, seq).expect("a request the codec builds");
    v.truncate(n);
    v
}

/// A request record the client codec refuses to build: a kind it does not
/// know, a body it would refuse, a reserved `seq`.
fn raw(kind: u8, seq: u16, body: &[u8]) -> Vec<u8> {
    let mut v = (3 + body.len() as u16).to_le_bytes().to_vec();
    v.push(kind);
    v.extend_from_slice(&seq.to_le_bytes());
    v.extend_from_slice(body);
    v
}

fn ping(seq: u16) -> Vec<u8> {
    encode(
        &Request::OscExchange {
            id: ID5,
            inst: Inst::instruction(Opcode::Ping, 0).as_byte(),
            payload: &[],
        },
        seq,
    )
}

/// A servo at id 5 behind the production adapter.
fn rig(rate: BaudRate) -> Sim {
    let mut sim = Sim::new(rate);
    sim.attach_bus_controller();
    sim.add_servo(ID5);
    sim.attach_adapter();
    sim
}

/// Sends `bytes`, runs the wire dry and reads what the adapter sent.
fn exchange(sim: &mut Sim, bytes: &[u8]) -> Vec<Got> {
    sim.adapter_send(bytes);
    sim.run();
    records(&sim.adapter_recv())
}

fn info(sim: &mut Sim) -> Vec<u8> {
    let got = exchange(sim, &encode(&Request::GetInfo, 1));
    let [Got::Done { result, .. }] = &got[..] else {
        panic!("one DONE: {got:?}");
    };
    result.clone()
}

/// A valid request of every kind the build serves, and an empty body for
/// every other kind. ADAPTER_PANIC is left out: it resets the adapter.
fn request_of(kind: u8, seq: u16) -> Option<Vec<u8>> {
    let r = match kind {
        kind::GET_INFO => Request::GetInfo,
        kind::RAILS => Request::Rails { state: 0, mask: 0 },
        kind::ADAPTER_IAP => Request::AdapterIap,
        kind::SET_BUS => Request::SetBus {
            mode: BusMode::Osc,
            bps: 1_000_000,
        },
        kind::OSC_EXCHANGE => return Some(ping(seq)),
        kind::OSC_RESCUE => Request::OscRescue,
        kind::OSC_DEADLINE => Request::OscDeadline { us: 1000 },
        kind::OSC_STREAM => Request::OscStream {
            window_us: 10_000,
            id: ID5,
            inst: Inst::instruction(Opcode::Ping, 0).as_byte(),
            payload: &[],
        },
        kind::TB_EXCHANGE => Request::TbExchange {
            expect: Expect::None,
            cmd: 0,
            addr: 0,
            flags: 0,
            data: &[1],
        },
        #[cfg(feature = "instrument")]
        kind::WIRE_SEND => Request::WireSend { bytes: &[0x55] },
        #[cfg(feature = "instrument")]
        kind::WIRE_BURST => Request::WireBurst {
            frames: &[1, 0x55, 2, 0xAA, 0x55],
        },
        #[cfg(feature = "instrument")]
        kind::WIRE_PULSE => Request::WirePulse { us: 100 },
        #[cfg(feature = "instrument")]
        kind::WIRE_TRAIN => Request::WireTrain {
            gap_us: 400,
            breaks: 2,
            announce: &[0xFE, 0x05, 0x70],
        },
        #[cfg(feature = "instrument")]
        kind::WIRE_BAUD => Request::WireBaud { bps: 1_000_000 },
        #[cfg(feature = "instrument")]
        kind::EDGE_DRAIN => Request::EdgeDrain { max: 4 },
        #[cfg(feature = "instrument")]
        kind::CAPTURE_RESET => Request::CaptureReset,
        kind::ADAPTER_PANIC if cfg!(feature = "instrument") => return None,
        other => return Some(raw(other, seq, &[])),
    };
    Some(encode(&r, seq))
}

#[test]
fn every_request_kind_ends_in_one_done_or_error() {
    let mut sim = rig(BaudRate::B1000000);
    for k in 0..=0x7Fu8 {
        let seq = 0x100 + u16::from(k);
        let Some(bytes) = request_of(k, seq) else {
            continue;
        };
        let got = exchange(&mut sim, &bytes);
        let Some(last) = got.last() else {
            panic!("kind {k:#04x}: no answer");
        };
        assert!(got.iter().all(|g| g.seq() == seq), "kind {k:#04x}: {got:?}");
        assert_eq!(
            got.iter().filter(|g| g.ends_request()).count(),
            1,
            "kind {k:#04x}: {got:?}"
        );
        match last {
            Got::Done { kind, .. } | Got::Error { kind, .. } => {
                assert_eq!(*kind, k, "the end echoes the kind")
            }
            other => panic!("kind {k:#04x} ends in {other:?}"),
        }
        let defined = kind::info(k).is_some();
        let served = defined && (cfg!(feature = "instrument") || !(0x60..=0x67).contains(&k));
        match last {
            Got::Error {
                code: ErrorCode::UnknownKind,
                ..
            } => assert!(!defined, "kind {k:#04x}"),
            Got::Error {
                code: ErrorCode::Unsupported,
                ..
            } => assert!(!served, "kind {k:#04x}"),
            _ => assert!(served, "kind {k:#04x}: {got:?}"),
        }
        if k == kind::ADAPTER_IAP {
            // Its DONE is the last record of the session (adapter-protocol
            // sec 5.3): the client opens a new one.
            sim.adapter_reopen();
        }
    }
}

#[test]
fn admission_follows_the_spec_order() {
    let mut sim = rig(BaudRate::B1000000);
    // The ping holds the bus: every bus request behind it is BUSY once its
    // body parsed.
    let mut bytes = ping(1);
    bytes.extend(raw(0x24, 2, &[0xEE]));
    bytes.extend(raw(kind::TB_EXCHANGE, 3, &[9]));
    bytes.extend(raw(kind::OSC_RESCUE, 4, &[1]));
    bytes.extend(raw(kind::SET_BUS, 5, &[2, 0x40, 0x42, 0x0F, 0]));
    bytes.extend(ping(6));
    if !cfg!(feature = "instrument") {
        bytes.extend(raw(kind::WIRE_SEND, 7, &[]));
    }
    sim.adapter_send(&bytes);
    let early = records(&sim.adapter_recv());
    let mut want = vec![
        Got::Error {
            seq: 2,
            kind: 0x24,
            code: ErrorCode::UnknownKind,
        },
        Got::Error {
            seq: 3,
            kind: kind::TB_EXCHANGE,
            code: ErrorCode::WrongMode,
        },
        Got::Error {
            seq: 4,
            kind: kind::OSC_RESCUE,
            code: ErrorCode::Malformed,
        },
        Got::Error {
            seq: 5,
            kind: kind::SET_BUS,
            code: ErrorCode::Unsupported,
        },
        Got::Error {
            seq: 6,
            kind: kind::OSC_EXCHANGE,
            code: ErrorCode::Busy,
        },
    ];
    if !cfg!(feature = "instrument") {
        want.push(Got::Error {
            seq: 7,
            kind: kind::WIRE_SEND,
            code: ErrorCode::Unsupported,
        });
    }
    assert_eq!(early, want);

    sim.run();
    let late = records(&sim.adapter_recv());
    assert!(
        matches!(
            late[..],
            [
                Got::Frame { seq: 1, .. },
                Got::Done {
                    seq: 1,
                    kind: kind::OSC_EXCHANGE,
                    ..
                }
            ]
        ),
        "{late:?}"
    );
}

/// The framing breach as the spec's appendix A gives it.
const BREACH: [u8; 7] = [0x05, 0x00, 0x82, 0xFF, 0xFF, 0xFF, 0x0A];

#[test]
fn a_reserved_seq_breaches_the_session() {
    assert_eq!(
        Request::GetInfo.encode(&mut [0; 8], SEQ_NONE),
        Err(EncodeError::ReservedSeq),
        "the client codec refuses it"
    );
    let mut sim = rig(BaudRate::B1000000);
    let mut bytes = raw(kind::GET_INFO, SEQ_NONE, &[]);
    bytes.extend(encode(&Request::GetInfo, 1));
    sim.adapter_send(&bytes);
    assert_eq!(sim.adapter_recv(), BREACH);

    let got = exchange(&mut sim, &ping(2));
    assert!(got.is_empty(), "deaf until a new session: {got:?}");
}

#[test]
fn a_new_session_clears_a_breach() {
    for breach in [raw(kind::GET_INFO, SEQ_NONE, &[]), vec![0x00, 0x00]] {
        let mut sim = rig(BaudRate::B1000000);
        sim.adapter_send(&breach);
        assert_eq!(sim.adapter_recv(), BREACH);

        sim.adapter_reopen();
        let got = exchange(&mut sim, &ping(3));
        assert!(
            matches!(
                got[..],
                [
                    Got::Frame { seq: 3, .. },
                    Got::Done {
                        seq: 3,
                        kind: kind::OSC_EXCHANGE,
                        ..
                    }
                ]
            ),
            "{got:?}"
        );
    }
}

#[test]
fn osc_exchange_and_osc_stream_reach_the_servo() {
    const ROW: Chunks = Chunks::one(I_TICK_COUNTS, 8);
    const SAMPLES: u16 = 16;
    let mut sim = rig(BaudRate::B3000000);

    let got = exchange(&mut sim, &ping(1));
    let [Got::Frame { slot: 0, frame, .. }, Got::Done { result, .. }] = &got[..] else {
        panic!("FRAME then DONE: {got:?}");
    };
    let f = OscFrame::parse(frame).unwrap();
    assert_eq!(f.id, ID5);
    assert_eq!(Inst::from_byte(f.inst).result(), Some(ResultCode::Ok));
    let x = Exchange::parse(result).unwrap();
    assert_eq!((x.outcome, x.frames), (Outcome::Complete, 1));

    let mut p = [0u8; 16];
    let n = build::write(&mut p, TEL_CHUNK0_ADDR, &ROW.to_le_bytes()).unwrap();
    let write = Inst::instruction(Opcode::Write, 0).as_byte();
    let got = exchange(
        &mut sim,
        &encode(
            &Request::OscExchange {
                id: ID5,
                inst: write,
                payload: &p[..n],
            },
            2,
        ),
    );
    assert!(
        matches!(got.last(), Some(Got::Done { seq: 2, .. })),
        "{got:?}"
    );

    let n = build::write(&mut p, TEL_COUNT, &SAMPLES.to_le_bytes()).unwrap();
    let got = exchange(
        &mut sim,
        &encode(
            &Request::OscStream {
                window_us: 100_000,
                id: ID5,
                inst: write,
                payload: &p[..n],
            },
            3,
        ),
    );
    let (frames, end) = got.split_at(got.len() - 1);
    let [
        Got::Done {
            seq: 3,
            kind,
            result,
        },
    ] = end
    else {
        panic!("DONE last: {got:?}");
    };
    assert_eq!(*kind, kind::OSC_STREAM);
    assert!(frames.len() > 1, "the ack and the burst: {got:?}");
    for (i, f) in frames.iter().enumerate() {
        let Got::Frame {
            seq: 3,
            slot,
            frame,
        } = f
        else {
            panic!("FRAME on seq 3: {f:?}");
        };
        assert_eq!(*slot as usize, i, "slot = arrival index");
        assert_eq!(OscFrame::parse(frame).unwrap().id, ID5);
    }
    let x = Exchange::parse(result).unwrap();
    assert_eq!(x.outcome, Outcome::Complete);
    assert_eq!(x.frames as usize, frames.len());
}

#[test]
fn info_is_version_1() {
    let mut sim = rig(BaudRate::B1000000);
    let result = info(&mut sim);
    assert_eq!(result.len(), Info::LEN);
    assert_eq!(result[0], VERSION);
    let info = Info::parse(&result).unwrap();
    assert_eq!(info.version, 1);
    assert_eq!(info.max_request as usize, MAX_REQUEST);
    assert_eq!(info.max_response as usize, MAX_RESPONSE);
    assert!(
        info.features
            .has(Features::RAILS | Features::ADAPTER_IAP | Features::TINYBOOT)
    );
    assert_eq!(
        info.features.has(Features::INSTRUMENT),
        cfg!(feature = "instrument")
    );
    assert_eq!((info.mode, info.bps), (BusMode::Osc, 1_000_000));
}

#[test]
fn responses_wait_while_the_client_does_not_read() {
    let mut sim = rig(BaudRate::B1000000);
    // Room for two INFO answers at a time.
    let done = 5 + 1 + Info::LEN;
    sim.set_adapter_room(Some(MAX_RESPONSE + done + 1));
    let mut bytes = ping(0);
    for seq in 1..=8 {
        bytes.extend(encode(&Request::GetInfo, seq));
    }
    sim.adapter_send(&bytes);
    sim.run();

    let mut got = Vec::new();
    for _ in 0..20 {
        let read = records(&sim.adapter_recv());
        assert!(read.len() <= 2, "the adapter filled no more than its room");
        if read.is_empty() {
            break;
        }
        got.extend(read);
    }
    let ends: Vec<u16> = got
        .iter()
        .filter(|g| g.ends_request())
        .map(Got::seq)
        .collect();
    assert_eq!(ends.len(), 9, "every request answered once: {got:?}");
    let infos: Vec<u16> = ends.iter().copied().filter(|&s| s != 0).collect();
    assert_eq!(infos, (1..=8).collect::<Vec<u16>>(), "in order");
    let ping_records: Vec<&Got> = got.iter().filter(|g| g.seq() == 0).collect();
    assert!(
        matches!(ping_records[..], [Got::Frame { .. }, Got::Done { .. }]),
        "the bus answer waited and was not lost: {got:?}"
    );
}

#[cfg(feature = "instrument")]
#[test]
fn edge_drain_tears_only_as_trailing_falls() {
    use osc_adapter_protocol::result::Edges;

    let mut sim = rig(BaudRate::B1000000);
    sim.bus_edges().stage(&[100, 300], &[110, 310]);
    sim.bus_edges().land_during_next_drain(500, 510);
    let mut falls = Vec::new();
    let mut rises = Vec::new();
    for seq in 1..=2 {
        let got = exchange(&mut sim, &encode(&Request::EdgeDrain { max: 64 }, seq));
        let [Got::Done { result, .. }] = &got[..] else {
            panic!("one DONE: {got:?}");
        };
        let e = Edges::parse(result).unwrap();
        let (f, r): (Vec<u16>, Vec<u16>) = (e.falls.iter().collect(), e.rises.iter().collect());
        falls.extend(f);
        rises.extend(r);
        assert!(
            rises.len() <= falls.len(),
            "drain {seq}: no rise ahead of its fall"
        );
        if seq == 1 {
            assert_eq!(falls, [100, 300, 500], "the torn fall trails");
            assert_eq!(rises, [110, 310]);
        }
    }
    assert_eq!(rises, [110, 310, 510], "its rise comes next");
    assert!(falls.iter().zip(&rises).all(|(f, r)| f < r));
}
