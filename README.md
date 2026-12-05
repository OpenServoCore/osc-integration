# osc-integration

osc-integration tests the OpenServoCore servo firmware as a whole, on a desktop computer. Its `sim` module is a discrete-event simulator of the servo at the level of wire events: breaks, framing errors, the timing of the receive ring and the drive of the bus line. The tests run the real bus driver of [osc-servo-drivers](https://github.com/OpenServoCore/osc-servo-drivers) and the real kernel and dispatch of [osc-servo-core](https://github.com/OpenServoCore/osc-servo-core) against simulated providers and simulated motor plants. They cover the protocol, chains of servos on one bus, resilience to line faults, the kernel's timing against its budget table (the DES pins), the control loops on simulated servos, persistence and the bootloader exchange. The servo-and-adapter tests run the adapter's bus engine from [osc-host-ch32](https://github.com/OpenServoCore/osc-host-ch32) against the simulated servos.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Getting started

The crate builds on nightly Rust (`rust-toolchain.toml`):

```sh
cargo test
cargo test --features loop-margin --test loop_margin
```

## Board files

The simulated servos are seeded from the `board.toml` of each board image, copied under `boards/<board>/board.toml`. A change to a board's file in its own repository is copied here, and the `board_facts` and `board_files` tests check the simulated servo against it.

## Documentation

- [docs/testing.md](docs/testing.md): the three gears of testing (unit, simulation, bench) and the pins each part of the firmware is held to.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
