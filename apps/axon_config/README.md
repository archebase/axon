# Axon Config Application

Robot initialization, configuration collection, and device registration tool.

## Commands

```bash
axon-config init
axon-config scan
axon-config enable
axon-config disable
axon-config status
axon-config register --factory "Factory Shanghai" --robot-type SynGloves --keystone-url http://keystone:8080
axon-config refresh
```

The dispatcher also exposes shortcuts for registration and config refresh:

```bash
axon register --factory "Factory Shanghai" --robot-type SynGloves --keystone-url http://keystone:8080
axon refresh
```

## Keystone Device Registration

`register` sends a JSON request to Keystone:

```http
POST /api/v1/devices/register
Content-Type: application/json
```

```json
{
  "factory": "Factory Shanghai",
  "robot_type": "SynGloves"
}
```

On success, Keystone returns `201 Created`, `axon-config` persists the registration state to
`/etc/axon/device.json`, and prints the JSON response to stdout. If the response contains a
`ws_client_auth_token`, the printed and persisted registration state is sanitized so the token
content is never echoed. On failure, `axon-config` prints the HTTP status and response body to
stderr and exits non-zero.

Keystone may include these optional fields to provision recorder `ws_client` authentication:

```json
{
  "ws_client_auth_token": "opaque-token-issued-by-keystone",
  "ws_client_auth_token_file": "/var/lib/axon/secrets/ws_client.token"
}
```

`ws_client_auth_token` is written atomically to `ws_client_auth_token_file` with mode `0600`.
If Keystone omits `ws_client_auth_token_file`, `axon-config` uses
`/var/lib/axon/secrets/ws_client.token`, or the path provided by
`--ws-client-token-file`. The token value is removed from `device.json`, status output, template
context, and command stdout; only the token file path is persisted.

After a successful registration, `register` downloads runtime config templates from Keystone:

```text
GET <keystone>/api/v1/robot_types/<robot_type_id>/configs/recorder.yaml
GET <keystone>/api/v1/robot_types/<robot_type_id>/configs/transfer.yaml
```

The downloaded templates are saved under `/etc/axon/templates/` as `recorder.yaml.tpl`
and `transfer.yaml.tpl`. `axon-config` renders them with the local registration context
and writes `/etc/axon/recorder.yaml` and `/etc/axon/transfer.yaml`, replacing the
package-installed defaults only after both templates download and render successfully.
Use `--config-dir <dir>` to write elsewhere, or `--skip-config-download` to skip the
template/config step while still saving `device.json`. If Keystone returns `404` for a
config path, the command prints a warning, leaves existing templates/configs unchanged,
and keeps the registration successful. Writing to `/etc/axon` requires sufficient
permissions.

Templates use `{{ name }}` placeholders. Available values include Keystone response
fields and local derived fields:

```yaml
device_id: "{{ device_id }}"
factory_id: "{{ factory_id }}"
robot_type_id: "{{ robot_type_id }}"
robot_id: "{{ robot_id }}"
keystone_url: "{{ keystone_url }}"
recorder_rpc_url: "{{ recorder_rpc_url }}"
transfer_ws_url: "{{ transfer_ws_url }}"
ws_client_auth_token_file: "{{ ws_client_auth_token_file }}"
keystone_callback_allowed_host: "{{ keystone_callback_allowed_host }}"
keystone_callback_allowed_path_prefix: "{{ keystone_callback_allowed_path_prefix }}"
```

Nested JSON values can also be addressed with dotted names, for example
`{{ endpoints.transfer_ws_url }}` or `{{ callback_allowlist.allowed_host }}`.
Unknown placeholders fail the command and leave existing rendered configs
unchanged.

Recorder templates can opt in to callback URL restrictions with the derived
Keystone callback values:

```yaml
security:
  callback_allowlist:
    allowed_hosts:
      - "{{ keystone_callback_allowed_host }}"
    allowed_path_prefixes:
      - "{{ keystone_callback_allowed_path_prefix }}"
```

`keystone_callback_allowed_host` is derived from the Keystone base URL host and
optional port, with URL userinfo stripped. `keystone_callback_allowed_path_prefix`
defaults to `/api/axon/callbacks/`; if the Keystone base URL includes a path such
as `http://keystone.local/tenant-a`, the derived prefix becomes
`/tenant-a/api/axon/callbacks/`.

The repository samples are Keystone-ready starting points:

- `apps/axon_recorder/config/default_config_ros1.yaml` -> Keystone `recorder.yaml`
- `apps/axon_recorder/config/default_config_ros2.yaml` -> Keystone `recorder.yaml`
- `apps/axon_transfer/config/transfer_config.yaml` -> Keystone `transfer.yaml`

For a new robot type, edit the recorder `subscriptions` list for the ROS profile and adjust
the transfer S3 destination if needed. The registration identity and WebSocket URLs are
filled by `axon-config` after the device registers.

## Refreshing Configs

Use `refresh` after a device has already been registered and `/etc/axon/device.json`
exists:

```bash
axon-config refresh
```

`refresh` does not call Keystone's registration API and does not change `device.json`.
It reads `factory`, `robot_type`, and `keystone_url` from `device.json`, downloads the
current recorder/transfer templates, and regenerates the rendered YAML files with the
saved robot identity. Use `--keystone-url` to override the saved Keystone URL, or
`--config-dir <dir>` to refresh a non-default config directory.

The Keystone base URL can be passed with `--keystone-url` or the `AXON_KEYSTONE_URL` environment
variable:

```bash
AXON_KEYSTONE_URL=http://keystone:8080 axon register \
  --factory "Factory Shanghai" \
  --robot-type SynGloves
```
