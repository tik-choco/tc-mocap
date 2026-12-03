# mocap-local-server

Loopback-only administration HTTP and owner-only local file storage. The listener
binds only `127.0.0.1`; phone traffic uses mistlib and the authenticated link layer.
This crate contains no LAN listener, TLS/CA distribution, device WebSocket or
HTTP pairing API.

Create `ServerConfig::new(data_dir)` and supply `extra_admin_router` and optional
`admin_ui_dir`. `admin_port` defaults to 8787; zero selects a temporary port.
`LocalServer::start(config).await` returns `ServerHandle` with `admin_addr`.
`subscribe()` reports safe listener failures; `stop().await` releases the listener.
Dropping the handle initiates shutdown.

Host must exactly match `127.0.0.1:<port>` or `localhost:<port>`. API requests
require `X-Mocap-Admin: 1`. Changes, including PUT/PATCH, require the exact HTTP
Origin. Requests have a bounded per-IP rate, API bodies are limited to 8 KiB and
five seconds, and every response has `Cache-Control: no-store`. No CORS headers
are added. These guards also cover caller-supplied routes.

Static assets and private storage must be separate trees. Startup rejects
symlinks/reparse points, hidden files and private-store/key filenames in static
assets. Distribute trusted immutable assets and restart after changing them.

`write_private(path, bytes)` creates a fresh temporary file, establishes owner-only
permissions before writing any bytes, syncs and atomically replaces the target.
Windows uses a protected Owner Rights DACL; Unix uses mode 0600. `read_private`
rejects links and tightens owner-only permissions before reading. Parent
directories must already exist; use one process per data directory. Neither
helper logs paths or secret bytes.

Tests exercise the loopback listener and synthetic storage. Cameras, phones,
Quest, VRChat and real mistlib connections are unverified.
