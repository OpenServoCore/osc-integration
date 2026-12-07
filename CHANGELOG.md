# Changelog

## 0.1.0 (unreleased)

The first release.

- The discrete-event simulator of the servo and its sim rigs.
- The protocol, chain, resilience, timing (DES), control, persistence and bootloader tests, and the servo-and-adapter tests.
- The testing document, in the `docs` folder.
- The adapter tests drive the production protocol server with `osc-adapter-protocol` as the client's codec: one DONE or ERROR per request kind, the admission order, the framing breach on `seq` 0xFFFF and the new session that clears it, OSC_EXCHANGE and OSC_STREAM to a servo, INFO version 1, responses held while the client does not read, and the edge drain's tear. The sim's adapter is attached with `attach_adapter` and driven with `adapter_send`, `adapter_recv` and `adapter_reopen`; `set_adapter_room` bounds its unread responses.
- The `instrument` feature turns on the instrument requests of the adapter and the sim's staged edge captures.
