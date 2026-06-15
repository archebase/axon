# axon-system

`axon-system` is the local Axon system monitor service. Phase 1 provides the
standalone service skeleton, basic status reporting, and graceful shutdown.
Phase 2 adds host CPU, memory, disk, and network metrics to `/rpc/state` and
`/rpc/metrics`. Phase 3 adds read-only recorder and transfer process health
monitoring through `/rpc/processes`.
Phase 4 adds local alert evaluation and log/file delivery through `/rpc/alerts`.

## Build

```bash
cmake -S . -B build -DAXON_BUILD_TESTS=ON
cmake --build build --target axon_system test_system_service test_resource_collector test_system_config
```

## Smoke Test

```bash
./build/axon_system/axon-system --config apps/axon_system/config/system.yaml --state-dir /tmp/axon-system
./build/axon_system/axon-system --version
curl http://127.0.0.1:8091/health
curl http://127.0.0.1:8091/rpc/state
curl http://127.0.0.1:8091/rpc/metrics
curl http://127.0.0.1:8091/rpc/processes
curl http://127.0.0.1:8091/rpc/alerts
curl -X POST http://127.0.0.1:8091/rpc/quit
```

Metrics use bytes for memory, disk, and network counters; network rates use
bytes per second; CPU usage is reported as a percentage. The service
intentionally has no ROS or middleware dependencies.

Configured `disk_paths` are part of service health. A missing path is reported
as unavailable and moves `/health` to `degraded`; keep `/axon` on production
recorders, and adjust `disk_paths` on development machines where that mount does
not exist.

The default config includes warning and critical alerts for
`disk.available_bytes` on `labels.path_id: recording_data`. `recording_data`
should point at the filesystem that contains recorder MCAP output and transfer
backlog staging; update the path when robot templates use a different
`dataset.path` or transfer `scanner.data_dir`. Treat warning alerts as capacity
planning signals: check upload backlog, confirm cleanup policy, and schedule
space reclamation. Treat critical alerts as an active recording risk: stop
nonessential recording work and remove or move already uploaded artifacts before
the recorder disk hard limit refuses new tasks or pauses writes. Recorder
`disk_usage` status remains local to recorder RPC state; `axon-system` emits
filesystem-level disk alerts from its resource collector so operators still get
host capacity signals when recorder is unavailable.

The recorder process probe polls `/rpc/status` by default and mirrors recorder
`writer_health` into `/rpc/processes` under
`processes.recorder.health.writer_health`. Alert rules can read process health
values with `process.<id>.<json.path>` metrics; the default config includes
warning rules for topic queue pressure, writer batch queue pressure, drop rate,
and max writer stall duration, plus critical rules for 95% queue pressure,
drop ratio at or above 1%, writer queue overflow, and 5 second writer stalls.
The default recorder probe reads
`/var/lib/axon/secrets/recorder_http.token` and sends it as a Bearer token when
present, matching the packaged recorder HTTP profile. If the configured token
file is missing or empty, `/rpc/processes` reports `health.auth.loaded: false`
and an `health.auth.error` without exposing token content, then still attempts
the HTTP probe without credentials for development compatibility. These alerts
are passive only and do not pause, stop, or change recorder queue behavior.

By default, `axon-system` loads `/etc/axon/system.yaml` when it exists. CLI
arguments such as `--host`, `--port`, and `--state-dir` override the config
file.

The default process monitor watches `axon-recorder` and `axon-transfer` via
agent pid file candidates first, then falls back to `/proc/*/cmdline` matching.
