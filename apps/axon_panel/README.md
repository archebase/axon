# AxonPanel - RPC Debugger

A Vue 3-based web interface and embedded C++ server for debugging and controlling the Axon Recorder HTTP RPC API.

## Features

- **Real-time State Monitoring**: View current recorder state and task configuration
- **Recording Statistics**: Monitor messages received, written, dropped, file size, queue depth, and writer health
- **Writer Diagnostics**: View recorder queue pressure, drop rate, writer queue overflow, partial failures, and stall duration from `/rpc/stats`
- **Topic Diagnostics**: Inspect resolved topics, required flags, topic source, message type, and topic policy exclusions
- **Control Panel**: Execute RPC commands (config, begin, pause, resume, finish, cancel)
- **Upload Policy Review**: Review filtered upload policy status and skipped reasons from local task state
- **Activity Log**: Track all RPC interactions with timestamps
- **Visual State Transitions**: See available state transitions

## Prerequisites

- Node.js 18+ and npm/yarn
- Axon Recorder running with HTTP RPC server on port 8080

## Installation

```bash
cd apps/axon_panel
npm install
```

## Development

```bash
# Start development server
npm run dev

# Build for production
npm run build

# Preview production build
npm run preview
```

## Usage

1. Start the Axon Recorder with HTTP RPC enabled:
   ```bash
   axon_recorder --config config.yaml
   ```

2. In another terminal, start the webtool:
   ```bash
   cd apps/axon_panel
   npm run dev
   ```

3. Open the URL printed by Vite.

For the embedded server, run:

```bash
axon-panel --port 8082 --rpc 8080 --rpc-auth-token-file /var/lib/axon/secrets/recorder_http.token
```

By default the embedded server proxies browser `/health` and `/rpc/*` requests to
`http://127.0.0.1:8080` and injects `Authorization: Bearer <token>` when the token
file exists. The recorder proxy only accepts loopback clients unless
`--allow-remote-rpc-proxy` or `AXON_PANEL_ALLOW_REMOTE_RPC_PROXY=true` is set.
Realtime state/stat updates use the same local proxy boundary through
`/api/panel/recorder/events`, an SSE stream that falls back to HTTP polling if it
disconnects.

## RPC Endpoints

The webtool interacts with the following RPC endpoints:

- `GET /health` - Health check
- `GET /rpc/state` - Get current state
- `GET /rpc/stats` - Get recording statistics
- `POST /rpc/config` - Set task configuration
- `POST /rpc/begin` - Start recording
- `POST /rpc/finish` - Finish recording
- `POST /rpc/pause` - Pause recording
- `POST /rpc/resume` - Resume recording
- `POST /rpc/cancel` - Cancel recording
- `POST /rpc/clear` - Clear configuration
- `POST /rpc/quit` - Quit program

See [docs/designs/rpc-api-design.md](../../docs/designs/rpc-api-design.md) for detailed API documentation.

## Configuration

The frontend uses same-origin `/health` and `/rpc/*` by default. In dev mode,
Vite proxies those requests to the recorder at `http://localhost:8080`. To change
the backend URL:

```bash
# Set environment variable
export VITE_API_BASE_URL=http://your-server:port
npm run dev
```

Direct browser WebSocket connections are disabled by default because browsers
cannot attach recorder API-key headers during the WebSocket handshake. Set
`VITE_WS_URL` or `VITE_ENABLE_DIRECT_WS=true` only for trusted deployments where
the recorder WebSocket endpoint does not require a browser-inaccessible token.

## Project Structure

```
apps/axon_panel/
├── src/
│   ├── api/           # API client
│   │   └── rpc.js
│   ├── components/    # Vue components
│   │   ├── ConnectionStatus.vue
│   │   ├── StatePanel.vue
│   │   ├── ControlPanel.vue
│   │   ├── ConfigPanel.vue
│   │   └── LogPanel.vue
│   ├── App.vue        # Root component
│   └── main.js        # Entry point
├── index.html
├── package.json
└── vite.config.js
```

## Technology Stack

- Vue 3 - Progressive JavaScript framework
- Vite - Build tool and dev server
- Axios - HTTP client
