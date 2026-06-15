# Axon Transfer Application

`axon-transfer` is the standalone upload daemon for recording artifacts. It scans the local
recording directory, persists upload state in SQLite, uploads MCAP files to S3-compatible storage,
and reports operator-facing status over the fleet WebSocket.

`config/transfer_config.yaml` is also a Keystone-ready `transfer.yaml` template. `axon_config`
renders the device identity and fleet WebSocket base URL after registration; edit the S3 destination
and scanner settings per deployment before uploading it to Keystone.

## Completion Contract

The scanner supports two completion modes:

- `require_json_sidecar: false`: MCAP-only mode. A recording is upload-ready only when
  `<task_id>.mcap` and `<task_id>.mcap.done` both exist. The marker mtime must be at least as new as
  the MCAP mtime, so a file that changes after the marker is skipped.
- `require_json_sidecar: true`: legacy mode. A recording is upload-ready only when `<task_id>.mcap`
  and `<task_id>.json` both exist. The JSON sidecar is still uploaded after the MCAP object.

`completion_marker_suffix` defaults to `.done`. `min_ready_age_ms` can add a quiet period for both
the MCAP and completion sentinel when deployments need extra protection against filesystem latency.

The packaged sample keeps `require_json_sidecar: true` for backward compatibility with existing
MCAP+JSON deployments. New sidecar-optional fleets should switch it to `false` after recorder
finalization is configured to write the `.done` marker.

## Upload State

Upload state is stored in `uploader.state_db_path` and survives process restarts. Records include:

- local MCAP path and optional JSON sidecar path
- S3 object key, factory id, device id, and task id
- MCAP file size and SHA-256 checksum
- status, retry count, last error, next retry time, and completion time

The active upload statuses are:

- `pending`: queued but not yet claimed by a worker
- `active`: currently uploading
- `retry-wait`: waiting for exponential backoff before retry
- `uploaded_wait_ack`: S3 upload completed and local cleanup is waiting for fleet ACK
- `completed`: ACK/cleanup finished, or cleanup is disabled
- `skipped`: upload intentionally skipped by policy
- `failed`: retry budget exhausted or a permanent local/S3 error occurred

Older `uploading` records are migrated to `active` on startup.

## Status Reporting

The WebSocket status payload exposes counts for pending, active, retry-wait, waiting-ACK,
completed, skipped, and failed uploads. It also includes pending bytes, aggregate bytes uploaded,
current throughput, destination summary (`bucket`, `endpoint_url`, `region`), and per-upload
diagnostic fields such as `checksum_sha256`, `file_size_bytes`, `s3_key`, `retry_count`,
`last_error`, and `next_retry_at`.

Credentials are intentionally omitted from status payloads and logs.

## Configuration

Example scanner configuration:

```yaml
scanner:
  data_dir: "/tmp/axon/recording"
  require_json_sidecar: false
  completion_marker_suffix: ".done"
  min_ready_age_ms: 0
```

Example uploader configuration:

```yaml
uploader:
  state_db_path: "/tmp/axon/transfer/transfer_state.db"
  delete_after_upload: true
  failed_uploads_dir: "/tmp/axon/transfer/failed_uploads/"
  num_workers: 2
  bandwidth_limit_mbps: 0
  s3:
    endpoint_url: "https://s3.amazonaws.com"
    bucket: "axon-recordings"
    region: "cn-northwest-1"
```

`uploader.policy` is an optional filtered upload policy. It is disabled by
default to preserve existing MCAP+JSON and MCAP-only uploads. When enabled, each
rule has a stable `name`, `priority`, topic and message-type filter sets
(`include_exact`, `include_regex`, `exclude_exact`, `exclude_regex`), a
`trigger`, and optional `bandwidth_limit_mbps`. Empty include lists mean a rule
starts from all topics or types before applying excludes. The config loader
parses this schema, and the transfer core can extract MCAP topic/type summaries,
evaluate rules in priority order, and write filtered MCAP copies from an
evaluated topic set. In `dry_run`, transfer keeps the legacy raw upload path and
stores the evaluated filter metadata. In non-dry-run mode, transfer uploads a
filtered MCAP artifact from `staging_dir`; if the source recording has a JSON
sidecar, transfer writes a matching filtered sidecar with updated actual topics,
file size, checksum, and upload-policy metadata. MCAP-only source recordings stay
MCAP-only. Empty matches are recorded as `skipped` instead of creating empty
MCAP files. Existing staging artifacts are reused when the policy hash, source
checksum, and actual topic set still match; policy or source changes generate a
new artifact path. Periodic staging cleanup removes old unreferenced
`.filtered.mcap` and `.filtered.json` files while preserving every path still
referenced by upload state. Configure this with `staging_cleanup_age_hours` and
`staging_cleanup_interval_ms`; set either value to `0` to disable it. The
top-level `uploader.bandwidth_limit_mbps` setting applies a process-wide
outbound S3 cap in network Mbps; `0` disables throttling. Per-rule
`bandwidth_limit_mbps` is stored with the upload record, included in the policy
hash and filtered sidecar metadata, and applied to matching uploads when the
top-level process-wide cap is disabled. When both top-level and per-rule limits
are set, the shared top-level limiter takes precedence to preserve the aggregate
process-wide cap.

Policy triggers are runtime gates. Legacy uploads remain completion-gated, while
policy-enabled scans can also inspect MCAP candidates without a completion
sidecar or marker. A rule is eligible only when its filters match and at least
one trigger is ready: `on_task_complete` with the configured completion sentinel,
`min_file_size_mb` when the source MCAP reaches the threshold, or `interval_sec`
when the source MCAP has been quiet since its last write for that many seconds.
Deferred candidates do not write upload state, so later scans can pick them up.
Candidate uploads without a ready sidecar are treated as MCAP-only uploads.

Upload status records already expose artifact metadata fields such as
`artifact_type`, `source_path`, `artifact_path`, `filter_hash`, `actual_topics`,
`priority`, `bandwidth_limit_mbps`, `policy_dry_run`, and `generation_status`.
The progress object also exposes `throttle.enabled`, `throttle.active`,
`throttle.limit_mbps`, `throttle.limit_bytes_per_sec`,
`throttle.active_upload_limit_bytes_per_sec`,
`throttle.pending_upload_limit_bytes_per_sec`, and
`throttle.current_bytes_per_sec`.

Upload scheduling is priority-aware. Explicit upload requests can provide a
priority, and policy rules can assign one; policy rule priority wins when a
filtered policy rule matches. Higher priority pending uploads run before lower
priority pending uploads, while equal-priority uploads keep FIFO order. A
bounded fairness window promotes the oldest lower-priority item after repeated
high-priority dequeues, so low-priority uploads cannot starve indefinitely.
Delayed retries keep their retry wake-up time first, then re-enter the
priority-aware pending queue when ready.

`AWS_ACCESS_KEY_ID`, `AWS_SECRET_ACCESS_KEY`, `AXON_S3_BUCKET`, `AXON_S3_ENDPOINT`,
`AXON_TRANSFER_DATA_DIR`, and `AXON_TRANSFER_WS_URL` can override selected YAML fields.

## Migration Notes

For MCAP-first deployments, recorder finalization writes `<task_id>.mcap.done` after the MCAP writer
is closed and metadata handling is complete. Switch transfer configs to `require_json_sidecar:
false` to consume that marker. Legacy MCAP+JSON deployments can keep `require_json_sidecar: true`
without changing object layout.

When `require_json_sidecar: false`, transfer does not require or upload `<task_id>.json`. Fleet
indexers that previously depended on the JSON sidecar should read `axon.task`, `axon.device`,
`axon.recording`, and `axon.topics` metadata from the MCAP file instead. Mixed fleets can run both
modes by assigning devices to separate transfer configs or by keeping JSON sidecars enabled until
cloud-side metadata extraction supports MCAP metadata fallback.
