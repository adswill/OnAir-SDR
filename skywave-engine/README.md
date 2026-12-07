# Skywave engine

The helper program behind OnAir's Skywave tab (GPL-3.0-or-later). CMake builds it with cargo and puts it next to OnAir.

No server address is kept in this folder. A build takes one from the environment variable `SKYWAVE_DEFAULT_SERVER`; without it the
engine says that no server is configured. `SKYWAVE_SERVER` overrides it when the engine runs.

    cargo build --release --locked --manifest-path engine-host/Cargo.toml
