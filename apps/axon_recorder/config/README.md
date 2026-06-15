# Axon Recorder Configuration Files

This directory contains configuration files for the Axon recorder. The ROS1 and ROS2
samples are also Keystone-ready `recorder.yaml` templates for `axon_config register`.

## Configuration Files

### ROS1 Configuration
- **[default_config_ros1.yaml](default_config_ros1.yaml)** - Default configuration for ROS1 (Noetic)
  - Sets `profile: ros1`
  - Sets `rpc.mode: ws_client` and fills the RPC URL during registration
  - Use with ROS1 plugin: `libaxon_ros1_plugin.so`

### ROS2 Configuration
- **[default_config_ros2.yaml](default_config_ros2.yaml)** - Default configuration for ROS2 (Humble/Jazzy/Rolling)
  - Sets `profile: ros2`
  - Sets `rpc.mode: ws_client` and fills the RPC URL during registration
  - Use with ROS2 plugin: `libaxon_ros2_plugin.so`

## Usage

### Method 1: Keystone Template Workflow

Edit the `subscriptions` list for the robot type, then upload the file to Keystone as
`recorder.yaml`. `axon_config register` renders the WebSocket RPC URL and writes the final
config to `/etc/axon/recorder.yaml`. The ROS1/ROS2 templates also render
`rpc.ws_client.auth_token_file` from `{{ ws_client_auth_token_file }}` and
populate `security.callback_allowlist` from the Keystone base URL.

### Method 2: Plugin path in config file

Set the `plugin.path` in the config file. For local-only runs without Keystone, also change
`rpc.mode` to `http_server` or replace `rpc.ws_client.url` with a concrete WebSocket URL:

```bash
# ROS1
./axon_recorder --config config/default_config_ros1.yaml

# ROS2
./axon_recorder --config config/default_config_ros2.yaml
```

For Keystone deployments that require recorder WebSocket authentication, prefer
`rpc.ws_client.auth_token_file` over inline `auth_token`. The recorder trims
leading/trailing whitespace from the file and sends it as a Bearer token during
the WebSocket handshake. If both fields are empty, no WebSocket authentication
header is sent. If both are set, `auth_token_file` wins; a configured but empty
or unreadable token file is treated as a startup error instead of falling back
to the inline token.

Local HTTP/WebSocket RPC auth is controlled by `http_server.auth_token` or
`http_server.auth_token_file`. When `auth_token_file` is set and missing, the
recorder generates a random token file atomically before starting the local RPC
server. Clients can send either `Authorization: Bearer <token>` or
`X-API-Key: <token>`; missing credentials return `401`, and invalid credentials
return `403`. Leaving both fields empty preserves the legacy unauthenticated
local RPC behavior.

For installed robot deployments, prefer binding the local recorder RPC surface to
loopback and using the package-managed token file:

```yaml
http_server:
  host: "127.0.0.1"
  port: 8080
  auth_token: ""
  auth_token_file: /var/lib/axon/secrets/recorder_http.token

security:
  strict_local_http: true
```

The Debian `axon-recorder` package creates `/var/lib/axon/secrets` with
`axon:axon` ownership so the recorder can generate `recorder_http.token` and the
local Panel/agent can read it. Source-tree development configs keep
`auth_token_file` empty unless that directory exists and is writable. On fresh
installs, package postinst applies the loopback/token/strict-local profile only
when it creates a missing `/etc/axon/recorder.yaml`; existing configs are left
unchanged.

`security.strict_local_http` enables stricter local HTTP browser access rules.
When enabled, requests without an `Origin` header still work for local scripts,
but CORS responses are only emitted for loopback browser origins such as
`http://localhost:*` or `http://127.0.0.1:*`; other browser origins are rejected
with `403`. The active mode is exposed in `/health` and `/rpc/status`.

Callback URL restrictions are configured under `security.callback_allowlist`.
When `allowed_hosts` and `allowed_path_prefixes` are empty, existing callback
behavior is unchanged. Once populated, `start_callback_url` and
`finish_callback_url` must match the configured host or `host:port` entries and
path prefixes before `/rpc/config` is accepted. `allowed_schemes` defaults to
`http` and `https` when omitted. Keystone recorder templates can use
`{{ keystone_callback_allowed_host }}` and
`{{ keystone_callback_allowed_path_prefix }}` to render the allowlist from the
registration context. The ROS1/ROS2 Keystone-ready templates already include
these placeholders; when Keystone has not issued a `ws_client` token, the rendered
`rpc.ws_client.auth_token_file` remains empty for compatibility.

Browser-based panel deployments cannot attach custom headers to WebSocket
handshakes. The packaged `axon-panel` service reads
`/var/lib/axon/secrets/recorder_http.token` and exposes same-origin HTTP RPC and
SSE state/stat proxies so browser JavaScript does not handle the token directly.
Direct browser WebSocket remains opt-in for trusted, unauthenticated endpoints.

`/rpc/status` includes a passive `writer_health` section for recorder write-path
observability. It reports queue pressure, drop rate, writer queue overflow, and
long write-duration/partial-failure indicators. Alerts are suppressed outside
the `recording` state so paused, stopped, and drain phases do not look like
active writer stalls, while raw counters remain visible for diagnostics.

`subscribe_topic` can add topics while the recorder is in `ready` state. Static
subscriptions restore their configured message type automatically. For topics
outside the static config, `message_type` may be omitted only when the loaded
middleware plugin supports topic discovery, such as the ROS2 plugin ABI v1.4
path; otherwise provide `message_type` explicitly. Resolved topics report
`source: "discovered"` when middleware discovery filled the type.

Configured subscriptions may also use `topic_regex` instead of `name`. Regex
subscriptions are expanded from middleware topic discovery when a task config is
accepted, before recording starts. `message_type` may be omitted when discovery
finds exactly one type for each matched topic; if it is provided, discovered
topics must report that same type. Required regex subscriptions make
`/rpc/config` fail fast when no allowed discovered topics match.

In `rpc.mode: ws_client`, the recorder sends a `config_applied` notification
after accepting a task config or ready-state topic edit. The payload includes
the final `topics`, any `topic_qos`, plus `resolved_topics` rows with
`topic`, `message_type`, `source`, `required`, and `qos` so Keystone can display
the exact set that will be recorded.

### Method 3: Plugin path via command line

```bash
# ROS1
./axon_recorder --config config/default_config_ros1.yaml --plugin /path/to/libaxon_ros1_plugin.so

# ROS2
./axon_recorder --config config/default_config_ros2.yaml --plugin /path/to/libaxon_ros2_plugin.so
```

## Configuration Sections

### Plugin
- `path`: Path to the plugin shared library (`.so` file)
  - If specified, the recorder will automatically load the plugin on startup
  - If empty, the `--plugin` command line argument must be provided
  - Common locations:
    - Build: `middlewares/ros1/build/axon_ros1_plugin/libaxon_ros1_plugin.so`
    - Install: `/usr/local/lib/axon/plugins/libaxon_ros1_plugin.so`
- `config`: Optional JSON configuration passed to the plugin during initialization
  - ROS1: `{"node_name": "custom_name", "namespace": "/custom_ns"}`
  - ROS2: `{"node_name": "custom_name", "namespace": "/custom_ns"}`

### Dataset
- `path`: Output directory for MCAP files
- `output_file`: MCAP filename
- `queue_size`: Per-topic message queue capacity

### Subscriptions
List of topics to record with batching settings:
- `name`: Topic name
- `topic_regex`: Regex topic selector expanded from middleware discovery. Use
  either `name` or `topic_regex`, not both.
- `message_type`: ROS message type. Required for exact `name` subscriptions;
  optional for `topic_regex` when discovery resolves one type per topic.
- `batch_size`: Number of messages to batch before writing
- `flush_interval_ms`: Maximum time to wait before flushing (ms)
- `qos_depth`: Backward-compatible ROS2 subscription history depth (default `10`).
- `required`: Optional boolean. Required topics cannot be removed by `unsubscribe_topic`;
  startup fails if a required topic is excluded by `recording.topic_policy`, and
  `/rpc/config` fails if a required `topic_regex` resolves to no allowed topics.
- `qos`: Optional ROS2 QoS object. Any empty field falls back to the default.
  - `mode`: `auto` to detect publisher QoS when available
  - `depth`: History depth, or `auto` (default `10`)
  - `reliability`: `reliable`, `best_effort`, or `auto` (default `reliable`)
  - `durability`: `volatile`, `transient_local`, or `auto` (default `volatile`)
  - `history`: `keep_last`, `keep_all`, or `auto` (default `keep_last`)

QoS depth controls the ROS2 middleware queue, not the recorder's
`dataset.queue_size` worker queue.

### Recording
- `profile`: ROS profile (`ros1` or `ros2`)
- `compression`: MCAP compression (`none`, `zstd`, `lz4`)
- `compression_level`: Compression level preset (applies to both zstd and lz4).
  Maps recorder/CLI values to MCAP presets: `0`=Default, `1`=Fastest, `2`=Fast, `3`=Default, `4`=Slow, `>=5`=Slowest.
  This is *not* the native zstd (1-19) or lz4 (1-12) range; the underlying MCAP C++ library only exposes 5 presets.
- `writer_batch`: Mixed-topic MCAP writer batching profile
  - `enabled`: Enable the central writer queue and mixed-topic `write_batch()` path
  - `max_messages`: Maximum messages per MCAP batch; default/recommended `256`
  - `max_bytes_mb`: Maximum payload bytes per MCAP batch in MiB; default/recommended `8`
  - `flush_interval_ms`: Maximum partial-batch wait; default/recommended `10`
  - `queue_capacity`: Central writer queue depth; default/recommended `8192`
  - A lower-latency profile can use `max_messages: 128`, `max_bytes_mb: 4`,
    `flush_interval_ms: 5`; avoid raising to `512`/`16 MiB` unless a local
    benchmark shows a throughput benefit, because it increases max write duration.
- `max_disk_usage_gb`: Backward-compatible alias for `disk_usage.hard_limit_gb`
- `disk_usage`: Recorder-managed disk budget
  - `enabled`: Enable warn/hard disk guard checks
  - `warn_usage_gb`: Log warning and expose `disk_usage.state=warn`
  - `hard_limit_gb`: Refuse new recordings and pause active writes at hard limit
  - `max_task_size_gb`: Optional per-task MCAP size limit (`0` disables)
  - `cleanup_enabled`: Delete oldest completed `.mcap`/`.json` files before refusing start
  - `cleanup_target_gb`: Cleanup target when cleanup is enabled
  - `cleanup_upload_backlog`: Also allow cleanup in failed upload backlog directory
- `topic_policy`: Optional recorder-side topic allow/deny policy
  - `allow_exact`, `allow_regex`: When either allow list is non-empty, a topic must match
    at least one allow rule
  - `deny_exact`, `deny_regex`: Deny rules take precedence over allow rules
  - `include_exact`/`include_regex` and `exclude_exact`/`exclude_regex` are accepted aliases

Run `axon-recorder --validate-config --config <path>` to validate a recorder YAML
without loading plugins or starting RPC. The command prints JSON with `valid`,
`topic_policy.included_topics`, `topic_policy.excluded_topics`, and any
`topic_policy.required_violations`.

### Logging
- `console`: Console logging configuration
- `file`: File logging configuration

### Upload
- `enabled`: Enable/disable automatic S3 upload
- `s3`: S3-compatible storage configuration
- `retry`: Retry policy for uploads
- `state_db_path`: SQLite database for crash recovery
- `policy`: Optional filtered upload policy, separate from S3/retry settings
  - `enabled`: Enable filtered upload artifact planning
  - `dry_run`: Evaluate policy without uploading filtered artifacts
  - `staging_dir`: Directory for derived upload artifacts
  - `staging_cleanup_age_hours`: Delete unreferenced staging artifacts older than this age
  - `staging_cleanup_interval_ms`: Periodic staging cleanup interval
  - `rules`: Named rules with `priority`, topic/message-type filters,
    `trigger`, and optional `bandwidth_limit_mbps`

Upload policy filters use `include_exact`, `include_regex`, `exclude_exact`,
and `exclude_regex` under `topics` and `message_types`. Empty include lists mean
the rule starts from all topics/types and then applies excludes. The recorder
configuration parser stores and validates the policy schema; filtered MCAP
artifact generation and transfer queue integration are implemented separately.

## Environment Variables

Logging can be configured via environment variables:
- `AXON_LOG_LEVEL` - Global log level
- `AXON_LOG_CONSOLE_LEVEL` - Console log level
- `AXON_LOG_FILE_LEVEL` - File log level
- `AXON_LOG_FILE_DIR` - Log file directory
- `AXON_LOG_FORMAT` - Log format (`json` or `text`)
- `AXON_LOG_FILE_ENABLED` - Enable file logging
- `AXON_LOG_CONSOLE_ENABLED` - Enable console logging
