# Device decoders

One source file per batch of devices: `batchNN.cpp`.

A batch file defines `std::vector<DecoderEntry> batchNN()` in `dect2::subghz`, listing protocol number and decode routine.
Everything else stays in an anonymous namespace in that file.

To add a batch: create `batchNN.cpp` and append `SUBGHZ_BATCH(batchNN)` to `batches.inc`. Nothing else changes: the build picks up
every `.cpp` here, and names, codings and timings are already in `../protocol_table.inc`.

A decode routine returns the number of records it emitted, or a `Reject` value.

Tests: `tests/sensors/test_sensors_devNN.cpp` (picked up automatically).
