# osc-integration

[![CI](https://github.com/OpenServoCore/osc-integration/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-integration/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)

osc-integration tests the [OpenServoCore](https://github.com/OpenServoCore) servo firmware as a whole on a desktop computer, with a discrete-event simulator of the servo and its bus.

It is for people who change the firmware, its drivers or the USB adapter. Unit tests check each part alone. A test on the hardware is slow and needs a bench. This crate runs the real bus driver of [osc-servo-drivers](https://github.com/OpenServoCore/osc-servo-drivers), the real kernel of [osc-servo-core](https://github.com/OpenServoCore/osc-servo-core) and the bus engine of [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller) and the protocol server of [osc-adapter-core](https://github.com/OpenServoCore/osc-adapter-core) together, against simulated hardware and simulated motors.

## Highlights

- Simulates the wire at the level of events, such as breaks and framing errors.
- Runs the protocol, chain, resilience and timing tests at each wire baud rate: 0.5, 1, 2 and 3 Mbit/s.
- Checks that the kernel's timing stays inside its budget in CPU clock ticks.
- Also covers the control loops on simulated motors, persistence and the bootloader exchange.
- Needs no hardware. The tests on a real servo are in [osc-bench](https://github.com/OpenServoCore/osc-bench).

## Getting started

The crate builds on nightly Rust, which `rust-toolchain.toml` selects. Cargo fetches the firmware crates from git:

```sh
git clone https://github.com/OpenServoCore/osc-integration
cd osc-integration
cargo test
```

## Using the tests

**The loop-margin tests need a feature.** They read the margins of the control loops through a stimulus that only the `loop-margin` feature compiles into the kernel:

```sh
cargo test --features loop-margin --test loop_margin
```

**The simulation has no CPU time by default.** Dispatch and CRC take no time in the simulator. Thus most tests check order and sequencing, and do not check wall-clock time. The tests that do model CPU time (the kernel lane, the bus handler costs, the telemetry lane) charge each cost at its maximum in the budget table of `osc_servo_core::budget`. Therefore the time in the simulation is an upper bound on the time on the chip. osc-bench tests wall-clock turnaround and clock drift on the hardware.

**The firmware crates come from their `main` branches.** `Cargo.toml` takes them from git. The first build writes a `Cargo.lock` that pins the revision of each, and the repository does not track that file. `cargo update` moves the tests to the newest commits.

**Board configs come from osc-servo-firmware.** Each board revision has a board config, `boards/<board>/<revision>.toml` in [osc-servo-firmware](https://github.com/OpenServoCore/osc-servo-firmware). This repository takes every file from its `osc-board-config` crate, and the simulated servos are seeded from them; the simulated servo is the osc-dev-v006 Rev. 2A board. A change to a board config reaches the simulation at the next `cargo update -p osc-board-config`. The `board_facts` and `board_files` tests check the simulated servo against the file.

**The kernel trace is a golden recording.** `kernel_trace` compares the kernel's output on each tick with `tests/kernel_trace.golden`. Any change to what the kernel computes makes this test fail. Record the trace again only for an intended change to control or to the TELEMETRY layout:

```sh
KERNEL_TRACE_RECORD=1 cargo test --test kernel_trace
```

## Further reading

- [Testing a change](https://openservocore.dev/tests.html) in the OpenServoCore book: every level of tests across the repositories, what each depends on and what to run for each kind of change.
- [docs/testing.md](docs/testing.md): the three gears of testing (unit, simulation, hardware), how to run each, and the tests that pin each part of the firmware.
- The [osc-protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md): the bus protocol the tests are written against.
- [osc-servo-core](https://github.com/OpenServoCore/osc-servo-core): the kernel and its budget table.
- [osc-bench](https://github.com/OpenServoCore/osc-bench): the tests on a real servo.

## Contributing

CI runs these checks on every pull request:

```sh
cargo fmt --all -- --check
cargo clippy --tests -- -D warnings
cargo build
cargo test
cargo check --features instrument
cargo test --features instrument --test adapter_protocol
cargo test --features loop-margin --test loop_margin
```

## License

The crate is licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
