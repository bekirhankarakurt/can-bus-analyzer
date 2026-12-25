# Changelog

All notable changes to this project are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- DBC value tables (`VAL_`): decoded signals show the name of a listed raw value, and the traffic generator emits only those values for signals that define a table.
- Multiplexed DBC signals (`M` / `m<N>`): only signals selected by the multiplexor value in the frame are decoded, and the traffic generator cycles through the defined values.
- Extended multiplexing (`m<N>M`, `SG_MUL_VAL_`): nested multiplexors and value ranges are decoded, and the traffic generator covers every multiplexed signal.
- `--data-bitrate` costs the data phase of CAN FD frames with bit-rate switching at its own rate in the bus load.

### Changed

- Bus load counts the stuff bits of every frame and the ISO CAN FD CRC field, so it is higher than before for the same traffic. The report line no longer says "(estimate, no stuff bits)" and names the data phase bit rate when the capture has bit-rate switched frames.
- `wire_bits()` returns the nominal and data phase bits separately.
- A multiplexed signal without a multiplexor, a second multiplexor in a message, and a multiplexor value that does not fit are now DBC errors.
- Extended multiplexing is decoded instead of skipped, and the CLI no longer warns about skipped multiplexed signals.
- The live view keeps the last decoded value of multiplexed signals that are not present in the latest frame.

## [1.0.0] - 2026-11-04

### Added
- `canscan` command line with `monitor`, `record`, `stats`, `replay` and `generate` commands.
- SocketCAN capture and transmit for classical CAN and CAN FD, with identifier filters (`ID`, `ID:MASK`, `ID~MASK`).
- DBC parser (`BO_`, `SG_`, `BA_ "GenMsgCycleTime"`) with Intel/Motorola byte order, signed/unsigned signals, factor/offset and extended IDs.
- Live decoded signal table and bus-load statistics with per-ID periods.
- candump-compatible recording and timed replay, including CAN FD and RTR frames.
- Traffic generator driven by a DBC, plus log replay as hardware-free input for every command.
- `scripts/setup_vcan.sh` to create a CAN FD capable virtual interface.
- Unit tests via CTest, GitHub Actions CI (GCC, Clang, ASan/UBSan, static analysis, coverage), CodeQL, API documentation and release packaging.

[1.0.0]: https://github.com/bekirhankarakurt/can-bus-analyzer/releases/tag/v1.0.0
