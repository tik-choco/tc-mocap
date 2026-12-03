//! Loopback-only administration listener.
#[cfg(test)]
#[path = "server_tests.rs"]
mod tests;

use crate::{
    Error,
    guards::{self, GuardPolicy},
    store::reject_links,
};
use axum::{
    Router,
    http::{StatusCode, Uri},
    middleware,
    response::{Html, IntoResponse},
};
use std::{
    net::{Ipv4Addr, SocketAddr},
    path::{Path, PathBuf},
};
use tokio::{
    sync::{broadcast, watch},
    task::JoinHandle,
};
use tower_http::services::ServeDir;

/// Caller-owned private storage, trusted administration assets and extra routes.
#[derive(Clone)]
pub struct ServerConfig {
    pub admin_port: u16,
    pub data_dir: PathBuf,
    pub admin_ui_dir: Option<PathBuf>,
    /// Additional routes covered by the listener's common guards.
    pub extra_admin_router: Option<Router>,
    pub rate_burst: u32,
    pub rate_per_second: u32,
}
impl ServerConfig {
    /// Use port 8787 by default; port zero requests a temporary loopback port.
    pub fn new(data_dir: PathBuf) -> Self {
        Self {
            admin_port: 8787,
            data_dir,
            admin_ui_dir: None,
            extra_admin_router: None,
            rate_burst: 240,
            rate_per_second: 120,
        }
    }
}

/// Safe listener notifications contain no request or secret contents.
#[derive(Clone, Debug)]
pub enum AdminEvent {
    ListenerFailed { listener: &'static str },
}

/// Starts only a loopback HTTP administration listener.
pub struct LocalServer;

/// Owned listener; dropping the handle initiates shutdown.
pub struct ServerHandle {
    pub admin_addr: SocketAddr,
    events: broadcast::Sender<AdminEvent>,
    shutdown: watch::Sender<bool>,
    task: Option<JoinHandle<()>>,
}
impl ServerHandle {
    /// Subscribe to safe listener-failure notifications.
    pub fn subscribe(&self) -> broadcast::Receiver<AdminEvent> {
        self.events.subscribe()
    }
    /// Stop accepting requests and release the administration listener.
    pub async fn stop(mut self) {
        self.shutdown.send_replace(true);
        if let Some(mut task) = self.task.take()
            && tokio::time::timeout(std::time::Duration::from_secs(5), &mut task)
                .await
                .is_err()
        {
            task.abort();
            let _ = task.await;
        }
    }
}
impl Drop for ServerHandle {
    fn drop(&mut self) {
        self.shutdown.send_replace(true);
    }
}
impl LocalServer {
    /// Validate asset boundaries and start HTTP on 127.0.0.1 only.
    pub async fn start(mut config: ServerConfig) -> Result<ServerHandle, Error> {
        if config.rate_burst == 0 || config.rate_per_second == 0 {
            return Err(Error::Configuration);
        }
        reject_links(&config.data_dir)?;
        std::fs::create_dir_all(&config.data_dir)?;
        let data = std::fs::canonicalize(&config.data_dir)?;
        if let Some(dir) = &config.admin_ui_dir {
            reject_links(dir)?;
            let dir = std::fs::canonicalize(dir)?;
            if data.starts_with(&dir) || dir.starts_with(&data) || !dir.is_dir() {
                return Err(Error::Configuration);
            }
            validate_static_tree(&dir)?;
            config.admin_ui_dir = Some(dir);
        }
        let listener =
            tokio::net::TcpListener::bind((Ipv4Addr::LOCALHOST, config.admin_port)).await?;
        let admin_addr = listener.local_addr()?;
        let app = admin_router(config, admin_addr.port());
        let (events, _) = broadcast::channel(16);
        let (shutdown, mut stop) = watch::channel(false);
        let notifications = events.clone();
        let task = tokio::spawn(async move {
            let server = axum::serve(
                listener,
                app.into_make_service_with_connect_info::<SocketAddr>(),
            )
            .with_graceful_shutdown(async move {
                let _ = stop.wait_for(|value| *value).await;
            });
            if server.await.is_err() {
                let _ = notifications.send(AdminEvent::ListenerFailed {
                    listener: "admin-http",
                });
            }
        });
        Ok(ServerHandle {
            admin_addr,
            events,
            shutdown,
            task: Some(task),
        })
    }
}

fn private_asset(name: &str) -> bool {
    let name = name.to_ascii_lowercase();
    matches!(
        name.as_str(),
        "installation.json"
            | "devices.json"
            | "approved-devices.json"
            | "identity.json"
            | "config.json"
    ) || name.starts_with('.')
        || matches!(
            Path::new(&name).extension().and_then(|s| s.to_str()),
            Some("pem" | "key" | "pkcs8" | "p8")
        )
}
fn validate_static_tree(root: &Path) -> Result<(), Error> {
    let mut directories = vec![root.to_path_buf()];
    while let Some(dir) = directories.pop() {
        for entry in std::fs::read_dir(dir)? {
            let entry = entry?;
            let metadata = std::fs::symlink_metadata(entry.path())?;
            if crate::store::is_link(&metadata)
                || private_asset(&entry.file_name().to_string_lossy())
                || !(metadata.is_dir() || metadata.is_file())
            {
                return Err(Error::Configuration);
            }
            if metadata.is_dir() {
                directories.push(entry.path());
            }
        }
    }
    Ok(())
}

fn admin_router(config: ServerConfig, port: u16) -> Router {
    let policy = GuardPolicy::new(
        [format!("127.0.0.1:{port}"), format!("localhost:{port}")],
        config.rate_burst,
        config.rate_per_second,
    );
    let mut router = config.extra_admin_router.unwrap_or_default();
    router = if let Some(ui) = config.admin_ui_dir {
        router.fallback_service(ServeDir::new(ui))
    } else {
        router.fallback(|uri: Uri| async move {
            if uri.path() == "/" {
                Html("<!doctype html><title>tc-mocap</title><p>Local administration.</p>")
                    .into_response()
            } else {
                StatusCode::NOT_FOUND.into_response()
            }
        })
    };
    router.layer(middleware::from_fn_with_state(policy, guards::enforce))
}
