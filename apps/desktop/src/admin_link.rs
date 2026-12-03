//! Loopback pairing control; invite secrets leave only through QR SVG.
use crate::{Error, Result, link};
use axum::{
    Json, Router,
    extract::{Path, State},
    http::{StatusCode, header},
    response::{IntoResponse, Response},
    routing::{delete, get, post},
};
use mocap_transport_mistlib::LinkedTransport;
use qrcode::{QrCode, render::svg};
use serde_json::{Value, json};
use std::sync::{Arc, RwLock};

#[derive(Clone)]
pub(crate) struct Pairing {
    pub demo: bool,
    pub transport: Arc<RwLock<Option<Arc<LinkedTransport>>>>,
    pub pwa_url: String,
    pub server: Arc<RwLock<Value>>,
}
impl Pairing {
    fn transport(&self) -> Result<Arc<LinkedTransport>> {
        if self.demo {
            return Err(Error::Invalid("デモモードではスマホ接続を使用できません"));
        }
        self.transport
            .read()
            .map_err(|_| Error::Stopped)?
            .clone()
            .ok_or(Error::Stopped)
    }
    pub fn refresh(&self) {
        if self.demo {
            if let Ok(mut server) = self.server.write() {
                *server = json!({"transport":"mistlib","signaling":"disabled","room_joined":false,
                    "pwa_url":self.pwa_url,"pairing_open":false,"disabled_reason":"demo"});
            }
            return;
        }
        let status = self.transport().ok().map(|t| {
            let status = t.link_status();
            let open = t.pairing_state(link::now()).is_ok_and(|s| s.pairing_open);
            json!({"transport":"mistlib", "signaling":status.signaling, "room_joined":status.room_joined, "pwa_url":self.pwa_url, "pairing_open":open})
        }).unwrap_or_else(|| json!({"transport":"mistlib", "signaling":"failed", "room_joined":false, "pwa_url":self.pwa_url, "pairing_open":false}));
        if let Ok(mut server) = self.server.write() {
            *server = status;
        }
    }
}
fn operation(error: mocap_link::Error) -> Error {
    match error {
        mocap_link::Error::NotReady | mocap_link::Error::Expired | mocap_link::Error::Invalid => {
            Error::Invalid("ペアリング要求の期限が切れたか、対象がありません")
        }
        _ => Error::Stopped,
    }
}
pub(crate) fn router(pairing: Pairing) -> Router {
    Router::new()
        .route("/api/admin/state", get(state))
        .route("/api/admin/pairing/open", post(open))
        .route("/api/admin/pairing/close", post(close))
        .route("/api/admin/pairing/qr.svg", get(qr))
        .route("/api/admin/pairing/{id}/approve", post(approve))
        .route("/api/admin/pairing/{id}/reject", post(reject))
        .route("/api/admin/devices/{id}", delete(revoke))
        .with_state(pairing)
}
async fn state(State(p): State<Pairing>) -> Result<Json<Value>> {
    p.refresh();
    match p.transport() {
        Ok(t) => Ok(Json(serde_json::to_value(
            t.pairing_state(link::now()).map_err(operation)?,
        )?)),
        Err(_) => Ok(Json(
            json!({"pairing_open":false,"expires_at_ms":null,"pending":[],"devices":[]}),
        )),
    }
}
async fn open(State(p): State<Pairing>) -> Result<Json<Value>> {
    let invite = p.transport()?.open_invite(link::now()).map_err(operation)?;
    p.refresh();
    Ok(Json(serde_json::to_value(invite)?))
}
async fn close(State(p): State<Pairing>) -> Result<Json<Value>> {
    p.transport()?.close_invite().map_err(operation)?;
    p.refresh();
    Ok(Json(json!({"ok":true})))
}
async fn qr(State(p): State<Pairing>) -> Result<Response> {
    let url = match p
        .transport()
        .ok()
        .and_then(|t| t.invite_url(&p.pwa_url, link::now()).ok())
    {
        Some(url) => url,
        None => {
            return Ok((
                StatusCode::NOT_FOUND,
                Json(json!({"error":"pairing_closed","message":"ペアリング受付は閉じています"})),
            )
                .into_response());
        }
    };
    let svg = QrCode::new(url.as_bytes())
        .map_err(|_| Error::Stopped)?
        .render::<svg::Color>()
        .min_dimensions(320, 320)
        .build();
    Ok(([(header::CONTENT_TYPE, "image/svg+xml")], svg).into_response())
}
async fn approve(State(p): State<Pairing>, Path(id): Path<String>) -> Result<Json<Value>> {
    p.transport()?
        .approve(&id, link::now())
        .map_err(operation)?;
    p.refresh();
    Ok(Json(json!({"ok":true})))
}
async fn reject(State(p): State<Pairing>, Path(id): Path<String>) -> Result<Json<Value>> {
    p.transport()?.reject(&id, link::now()).map_err(operation)?;
    p.refresh();
    Ok(Json(json!({"ok":true})))
}
async fn revoke(State(p): State<Pairing>, Path(id): Path<String>) -> Result<Json<Value>> {
    let device: u64 = id.parse().map_err(|_| Error::Invalid("端末IDが不正です"))?;
    if device.to_string() != id {
        return Err(Error::Invalid("端末IDが不正です"));
    }
    p.transport()?
        .revoke(device, link::now())
        .map_err(operation)?;
    p.refresh();
    Ok(Json(json!({"ok":true})))
}
