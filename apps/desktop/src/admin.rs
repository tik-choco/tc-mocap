//! Fixed administration API; listener guards are installed by local-server.
use crate::{
    Config, Error, Result,
    engine::{Action, AlignmentStart, Control, calib},
    usb::Usb,
};
use axum::{
    Json, Router,
    extract::{FromRequest, FromRequestParts, Path, Request, State},
    http::header,
    response::{IntoResponse, Response},
    routing::{delete, get, post, put},
};
use mocap_calibration::{board::Board, profile::CalibrationProfile};
use mocap_core::{CameraKey, DeviceId, VrDevice};
use serde::{Deserialize, de::DeserializeOwned};
use serde_json::{Value, json};
use std::sync::{Arc, RwLock, atomic::Ordering};

#[derive(Clone)]
pub(crate) struct Admin {
    pub config: Config,
    pub control: Control,
    pub usb: Usb,
    pub downloads: crate::download::Downloads,
    pub server: Arc<RwLock<Value>>,
    pub peers: Arc<RwLock<Value>>,
    pub advertised: Arc<std::sync::atomic::AtomicBool>,
    pub discovered: Arc<std::sync::atomic::AtomicBool>,
    pub steamvr: Arc<crate::steamvr::Package>,
}
struct ApiJson<T>(T);
struct ApiPath<T>(T);
impl<S, T> FromRequestParts<S> for ApiPath<T>
where
    S: Send + Sync,
    T: DeserializeOwned + Send,
{
    type Rejection = Error;
    async fn from_request_parts(parts: &mut axum::http::request::Parts, state: &S) -> Result<Self> {
        Path::<T>::from_request_parts(parts, state)
            .await
            .map(|Path(v)| Self(v))
            .map_err(|_| Error::Invalid("URLの識別子が不正です"))
    }
}
impl<S, T> FromRequest<S> for ApiJson<T>
where
    S: Send + Sync,
    T: DeserializeOwned,
{
    type Rejection = Error;
    async fn from_request(request: Request, state: &S) -> Result<Self> {
        Json::<T>::from_request(request, state)
            .await
            .map(|Json(v)| Self(v))
            .map_err(|_| Error::Invalid("JSON本文が不正です"))
    }
}
pub(crate) fn router(admin: Admin) -> Router {
    Router::new()
        .route("/api/admin/status", get(status))
        .route("/api/admin/preview", get(preview))
        .route("/api/admin/demo/calibrate", post(demo_calibrate))
        .route("/api/admin/body-calibration/start", post(body_start))
        .route("/api/admin/body-calibration/status", get(body_status))
        .route("/api/admin/body-calibration/finish", post(body_finish))
        .route("/api/admin/body-calibration/accept", post(body_accept))
        .route("/api/admin/body-calibration/cancel", post(body_cancel))
        .route("/api/admin/vr-calibration/start", post(vr_start))
        .route("/api/admin/vr-calibration/status", get(vr_status))
        .route("/api/admin/vr-calibration/finish", post(vr_finish))
        .route("/api/admin/vr-calibration/accept", post(vr_accept))
        .route("/api/admin/vr-calibration/cancel", post(vr_cancel))
        .route("/api/admin/floor/status", get(floor_status))
        .route("/api/admin/vr-space/status", get(space_status))
        .route("/api/admin/floor/manual", post(manual_floor))
        .route("/api/admin/floor/board", post(board_floor))
        .route("/api/admin/setup/download", post(setup_download))
        .route("/api/admin/output", post(output))
        .route("/api/admin/vmc", get(vmc_get).put(vmc_put))
        .route("/api/admin/steamvr", get(steamvr_get).put(steamvr_put))
        .route("/api/admin/steamvr/install", post(steamvr_install))
        .route("/api/admin/steamvr/uninstall", post(steamvr_uninstall))
        .route("/api/admin/cameras/{key}/suspend", post(suspend))
        .route("/api/admin/cameras/{key}/resume", post(resume))
        .route("/api/admin/usb/devices", get(devices))
        .route("/api/admin/usb/{index}/start", post(usb_start))
        .route("/api/admin/usb/{index}/stop", post(usb_stop))
        .route("/api/admin/calibration/board", put(board))
        .route("/api/admin/calibration/board.svg", get(board_svg))
        .route(
            "/api/admin/calibration/{key}/session/start",
            post(session_start),
        )
        .route(
            "/api/admin/calibration/{key}/session/world",
            post(session_world),
        )
        .route(
            "/api/admin/calibration/{key}/session/finish",
            post(session_finish),
        )
        .route(
            "/api/admin/calibration/{key}/session/intrinsic/finish",
            post(intrinsic_finish),
        )
        .route(
            "/api/admin/calibration/{key}/session/cancel",
            post(session_cancel),
        )
        .route("/api/admin/calibration/{key}/import", post(import))
        .route("/api/admin/calibration/{key}", delete(remove))
        .route("/api/admin/alignment/start", post(alignment_start))
        .route("/api/admin/alignment/sample", post(alignment_sample))
        .route("/api/admin/alignment/finish", post(alignment_finish))
        .route("/api/admin/alignment/auto/start", post(auto_start))
        .route("/api/admin/alignment/auto/finish", post(auto_finish))
        .route("/api/admin/alignment/cancel", post(alignment_cancel))
        .route("/api/admin/metrics", get(metrics))
        .with_state(admin)
}
fn key(raw: &str) -> Result<CameraKey> {
    let (device, index) = raw
        .split_once(':')
        .ok_or(Error::Invalid("カメラIDが不正です"))?;
    Ok(CameraKey {
        device: DeviceId(
            device
                .parse()
                .map_err(|_| Error::Invalid("カメラIDが不正です"))?,
        ),
        index: index
            .parse()
            .map_err(|_| Error::Invalid("カメラIDが不正です"))?,
    })
}
async fn status(State(a): State<Admin>) -> Result<Json<Value>> {
    let mut value = a
        .control
        .snapshots
        .read()
        .map_err(|_| Error::Stopped)?
        .0
        .clone();
    value["demo"] = json!(a.config.demo);
    value["link"] = a.server.read().map_err(|_| Error::Stopped)?.clone();
    let mut peers = a.peers.read().map_err(|_| Error::Stopped)?.clone();
    expose_constraints(&mut value, &mut peers);
    value["privacy"] = json!({"default_mode":"keypoints_only","authenticated_peers":peers,"external_audit":"not_performed"});
    value["osc"]["oscquery_advertised"] = json!(a.advertised.load(Ordering::Acquire));
    value["osc"]["discovered"] = json!(a.discovered.load(Ordering::Acquire));
    let config = a.config.clone();
    value["setup"]=tokio::task::spawn_blocking(move ||->Result<Value>{
        Ok(json!({"usb_inference":crate::usb::usb_inference_status(&config),"board":calib::board_json(&calib::load_board(&config)?)}))
    }).await.map_err(|_|Error::Stopped)??;
    a.downloads.apply_status(&mut value["setup"])?;
    Ok(Json(value))
}
async fn preview(State(a): State<Admin>) -> Result<Json<Value>> {
    let now = mocap_core::HostClock::now();
    a.control
        .preview_requested
        .store(now.0 as u64 + 1, Ordering::Relaxed);
    let slot = a.control.preview.read().map_err(|_| Error::Stopped)?;
    let mut value = slot
        .as_ref()
        .filter(|(time, _)| now.secs_since(*time) <= 2.0)
        .map_or_else(
            || crate::engine::preview::empty(a.config.demo),
            |(time, value)| {
                let mut value = value.clone();
                value["age_ms"] = json!((now.secs_since(*time) * 1000.0).max(0.0));
                value
            },
        );
    // Do not return views that aged out between the last engine tick and this request.
    if let Some(views) = value["views"].as_array_mut() {
        let elapsed = slot
            .as_ref()
            .map_or(0.0, |(time, _)| now.secs_since(*time) * 1000.0);
        views.retain_mut(|view| {
            let age = view["age_ms"].as_f64().unwrap_or(0.0) + elapsed;
            view["age_ms"] = json!(age.max(0.0));
            age <= 2000.0
        });
        for name in ["head", "left_wrist", "right_wrist"] {
            if let Some(age) = value["vr"][name]["age_ms"].as_f64() {
                value["vr"][name]["age_ms"] = json!((age + elapsed).max(0.0));
            }
        }
    }
    Ok(Json(value))
}
async fn demo_calibrate(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::DemoCalibrate).await?))
}
async fn setup_download(State(a): State<Admin>) -> Result<(axum::http::StatusCode, Json<Value>)> {
    let downloads = a.downloads.clone();
    let started = tokio::task::spawn_blocking(move || downloads.start())
        .await
        .map_err(|_| Error::Stopped)??;
    Ok((
        axum::http::StatusCode::ACCEPTED,
        Json(json!({"started":started})),
    ))
}
/// Join live descriptor limitations without exposing internal peer metadata.
fn expose_constraints(status: &mut Value, peers: &mut Value) {
    if let Some(cameras) = status["cameras"].as_array_mut() {
        for camera in cameras {
            camera["constraints"] = peers
                .as_array()
                .into_iter()
                .flatten()
                .flat_map(|peer| peer["cameras"].as_array().into_iter().flatten())
                .find(|descriptor| descriptor["key"] == camera["key"])
                .map_or_else(
                    || camera.get("constraints").cloned().unwrap_or(Value::Null),
                    |descriptor| descriptor["constraints"].clone(),
                );
        }
    }
    if let Some(peers) = peers.as_array_mut() {
        for peer in peers {
            if let Some(peer) = peer.as_object_mut() {
                peer.remove("cameras");
            }
        }
    }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Output {
    enabled: bool,
    osc_enabled: Option<bool>,
}
async fn output(State(a): State<Admin>, ApiJson(body): ApiJson<Output>) -> Result<Json<Value>> {
    a.control.output.store(body.enabled, Ordering::Release);
    if let Some(enabled) = body.osc_enabled {
        a.control.request(Action::SetOsc(enabled)).await?;
    }
    if !body.enabled {
        a.usb.stop_all();
    }
    a.control.request(Action::Barrier).await?;
    Ok(Json(json!({"enabled":body.enabled})))
}
async fn vmc_get(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::GetVmc).await?))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SteamVrSettings {
    enabled: bool,
}

async fn steamvr_get(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::GetSteamVr).await?))
}

async fn steamvr_put(
    State(a): State<Admin>,
    ApiJson(settings): ApiJson<SteamVrSettings>,
) -> Result<Json<Value>> {
    let source = if settings.enabled {
        crate::VrSource::Steamvr
    } else {
        crate::VrSource::VrchatOsc
    };
    let running = a.control.output.load(Ordering::Acquire);
    Ok(Json(
        a.control
            .request(Action::SetVrSource(source, running))
            .await?,
    ))
}

async fn steamvr_install(State(a): State<Admin>) -> Result<Response> {
    steamvr_package(a, true).await
}

async fn steamvr_uninstall(State(a): State<Admin>) -> Result<Response> {
    steamvr_package(a, false).await
}

async fn steamvr_package(a: Admin, install: bool) -> Result<Response> {
    use crate::steamvr::InstallError;
    use axum::http::StatusCode;
    let package = a.steamvr.clone();
    let result = tokio::task::spawn_blocking(move || package.change(install))
        .await
        .map_err(|_| Error::Stopped)?;
    if let Err(error) = result {
        let status = match error {
            InstallError::DllMissing => StatusCode::NOT_FOUND,
            InstallError::Running => StatusCode::CONFLICT,
            _ => StatusCode::INTERNAL_SERVER_ERROR,
        };
        return Ok((status, Json(json!({"error":error.code()}))).into_response());
    }
    Ok(steamvr_get(State(a)).await?.into_response())
}
async fn vmc_put(
    State(a): State<Admin>,
    headers: axum::http::HeaderMap,
    ApiJson(settings): ApiJson<crate::vmc::Settings>,
) -> Result<Json<Value>> {
    let host = headers
        .get("host")
        .and_then(|h| h.to_str().ok())
        .ok_or(Error::Forbidden)?;
    if headers.get_all("origin").iter().count() != 1
        || headers.get("origin").and_then(|h| h.to_str().ok())
            != Some(format!("http://{host}").as_str())
    {
        return Err(Error::Forbidden);
    }
    Ok(Json(a.control.request(Action::SetVmc(settings)).await?))
}
async fn suspend(State(a): State<Admin>, Path(raw): Path<String>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::Suspend(key(&raw)?)).await?))
}
async fn resume(State(a): State<Admin>, Path(raw): Path<String>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::Resume(key(&raw)?)).await?))
}
async fn devices(State(a): State<Admin>) -> Result<Json<Value>> {
    if a.config.demo {
        return Ok(Json(json!([])));
    }
    Ok(Json(a.usb.devices().await?))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Mode {
    width: u32,
    height: u32,
    fps: f64,
}
async fn usb_start(
    State(a): State<Admin>,
    ApiPath(index): ApiPath<u32>,
    ApiJson(m): ApiJson<Mode>,
) -> Result<Json<Value>> {
    a.downloads.ensure_available()?;
    if a.config.demo {
        return Err(Error::Invalid("デモモードでは実カメラを使用できません"));
    }
    Ok(Json(a.usb.start(index, m.width, m.height, m.fps).await?))
}
async fn usb_stop(State(a): State<Admin>, ApiPath(index): ApiPath<u32>) -> Result<Json<Value>> {
    Ok(Json(a.usb.stop(index).await?))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BoardInput {
    squares_x: u32,
    squares_y: u32,
    square_m: f64,
    marker_m: f64,
    board_id: String,
}
async fn board(
    State(a): State<Admin>,
    headers: axum::http::HeaderMap,
    ApiJson(b): ApiJson<BoardInput>,
) -> Result<Json<Value>> {
    // The fixed server guard checks POST/DELETE; board PUT also needs same-origin.
    let host = headers
        .get("host")
        .and_then(|h| h.to_str().ok())
        .ok_or(Error::Invalid("Hostが不正です"))?;
    if headers.get_all("origin").iter().count() != 1
        || headers.get("origin").and_then(|h| h.to_str().ok())
            != Some(format!("http://{host}").as_str())
    {
        return Err(Error::Forbidden);
    }
    let board = Board {
        squares_x: b.squares_x,
        squares_y: b.squares_y,
        square_size_m: b.square_m,
        marker_size_m: b.marker_m,
        board_id: b.board_id,
    };
    calib::validate_board(&board)?;
    tokio::task::spawn_blocking(move || -> Result<()> {
        std::fs::create_dir_all(&a.config.data_dir)?;
        std::fs::write(
            a.config.data_dir.join("board.json"),
            serde_json::to_vec_pretty(&board)?,
        )?;
        Ok(())
    })
    .await
    .map_err(|_| Error::Stopped)??;
    Ok(Json(json!({"ok":true})))
}
async fn import(
    State(a): State<Admin>,
    Path(raw): Path<String>,
    ApiJson(profile): ApiJson<CalibrationProfile>,
) -> Result<Json<Value>> {
    let key = key(&raw)?;
    if profile.configuration.camera != key {
        return Err(Error::Invalid("校正のカメラIDが一致しません"));
    }
    // Ask the engine to validate the active world and VR source before persisting.
    let config = a.config.clone();
    let saved = profile.clone();
    let result = a
        .control
        .request(Action::Import(key, Box::new(profile)))
        .await?;
    tokio::task::spawn_blocking(move || calib::persist(&config, &saved))
        .await
        .map_err(|_| Error::Stopped)??;
    Ok(Json(result))
}
async fn remove(State(a): State<Admin>, Path(raw): Path<String>) -> Result<Json<Value>> {
    let key = key(&raw)?;
    if key.device == DeviceId::LOCAL {
        a.usb.set_frame_tap(key.index, None);
    }
    let result = a.control.request(Action::Delete(key)).await?;
    let path = a
        .config
        .data_dir
        .join("calibration")
        .join(format!("{}-{}.json", key.device.0, key.index));
    let intrinsic_path = a
        .config
        .data_dir
        .join("intrinsics")
        .join(format!("{}-{}.json", key.device.0, key.index));
    tokio::task::spawn_blocking(move || -> Result<()> {
        for path in [path, intrinsic_path] {
            match std::fs::remove_file(path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => return Err(e.into()),
            }
        }
        Ok(())
    })
    .await
    .map_err(|_| Error::Stopped)??;
    Ok(Json(result))
}
async fn alignment_start(
    State(a): State<Admin>,
    ApiJson(input): ApiJson<AlignmentStart>,
) -> Result<Json<Value>> {
    Ok(Json(
        a.control.request(Action::StartAlignment(input)).await?,
    ))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Sample {
    point_id: String,
    hand: String,
}
async fn alignment_sample(
    State(a): State<Admin>,
    ApiJson(s): ApiJson<Sample>,
) -> Result<Json<Value>> {
    let hand = match s.hand.as_str() {
        "left" => VrDevice::LeftWrist,
        "right" => VrDevice::RightWrist,
        _ => return Err(Error::Invalid("手はleftまたはrightを指定してください")),
    };
    Ok(Json(
        a.control
            .request(Action::SampleAlignment(s.point_id, hand))
            .await?,
    ))
}
async fn alignment_finish(State(a): State<Admin>) -> Result<Json<Value>> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    a.control.request(Action::TakeAlignment(tx)).await?;
    let collection = rx.await.map_err(|_| Error::Stopped)??;
    let generation = collection.generation;
    let report = tokio::task::spawn_blocking(move || crate::engine::fit_alignment(collection))
        .await
        .map_err(|_| Error::Stopped)??;
    Ok(Json(
        a.control
            .request(Action::CommitAlignment(generation, Box::new(report)))
            .await?,
    ))
}
async fn metrics(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(
        a.control
            .snapshots
            .read()
            .map_err(|_| Error::Stopped)?
            .1
            .clone(),
    ))
}
async fn current_configuration(
    control: &Control,
    key: CameraKey,
) -> Result<mocap_calibration::profile::CameraConfiguration> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    control
        .request(Action::CurrentConfiguration(key, tx))
        .await?;
    rx.await.map_err(|_| Error::Stopped)?
}
async fn board_svg(State(a): State<Admin>) -> Result<Response> {
    let svg = tokio::task::spawn_blocking(move || -> Result<String> {
        Ok(mocap_charuco::render_board_svg(
            &calib::board_spec(&calib::load_board(&a.config)?),
            10.0,
        ))
    })
    .await
    .map_err(|_| Error::Stopped)??;
    Ok((
        [
            (header::CONTENT_TYPE, "image/svg+xml"),
            (
                header::CONTENT_DISPOSITION,
                "attachment; filename=\"calibration-board.svg\"",
            ),
        ],
        svg,
    )
        .into_response())
}
async fn session_start(
    State(a): State<Admin>,
    ApiPath(raw): ApiPath<String>,
) -> Result<Json<Value>> {
    let key = key(&raw)?;
    let config = a.config.clone();
    let board = tokio::task::spawn_blocking(move || calib::load_board(&config))
        .await
        .map_err(|_| Error::Stopped)??;
    let (tx, rx) = tokio::sync::oneshot::channel();
    a.control
        .request(Action::StartCalibration(
            key,
            board,
            a.control.device_tx.clone(),
            tx,
        ))
        .await?;
    let session = rx.await.map_err(|_| Error::Stopped)??;
    if key.device == DeviceId::LOCAL {
        a.usb.set_frame_tap(key.index, Some(session.tap()));
    }
    Ok(Json(json!({"ok":true})))
}
async fn session(control: &Control, key: CameraKey) -> Result<calib::Session> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    control.request(Action::GetCalibration(key, tx)).await?;
    rx.await.map_err(|_| Error::Stopped)?
}
async fn session_world(
    State(a): State<Admin>,
    ApiPath(raw): ApiPath<String>,
) -> Result<Json<Value>> {
    Ok(Json(session(&a.control, key(&raw)?).await?.world().await?))
}
async fn session_finish(
    State(a): State<Admin>,
    ApiPath(raw): ApiPath<String>,
) -> Result<Json<Value>> {
    let key = key(&raw)?;
    let session = session(&a.control, key).await?;
    let profile = session.finish(calib::utc_date()?).await?;
    let stats = profile
        .quality
        .validation_reprojection
        .as_ref()
        .map(|r| json!({"reproj_median_px":r.median_px,"reproj_p95_px":r.p95_px}));
    let saved = profile.clone();
    let config = a.config.clone();
    if session.is_canceled() {
        return Err(Error::Invalid("校正収集が更新されています"));
    }
    let result = a
        .control
        .request(Action::CommitCalibration(key, session.generation, profile))
        .await?;
    tokio::task::spawn_blocking(move || {
        if result["retained_vr_profile"] == true {
            Ok(())
        } else {
            calib::persist(&config, &saved)
        }
    })
    .await
    .map_err(|_| Error::Stopped)??;
    if key.device == DeviceId::LOCAL {
        a.usb.set_frame_tap(key.index, None);
    }
    Ok(Json(json!({"ok":true,"quality":stats})))
}
async fn session_cancel(
    State(a): State<Admin>,
    ApiPath(raw): ApiPath<String>,
) -> Result<Json<Value>> {
    let key = key(&raw)?;
    let result = a.control.request(Action::CancelCalibration(key)).await?;
    if key.device == DeviceId::LOCAL {
        a.usb.set_frame_tap(key.index, None);
    }
    Ok(Json(result))
}
async fn intrinsic_finish(
    State(a): State<Admin>,
    ApiPath(raw): ApiPath<String>,
) -> Result<Json<Value>> {
    let key = key(&raw)?;
    let session = session(&a.control, key).await?;
    let p = session.intrinsic().await?;
    if session.is_canceled() || !p.valid_for(&current_configuration(&a.control, key).await?) {
        return Err(Error::Invalid("カメラ設定が変わりました"));
    }
    let config = a.config.clone();
    let saved = p.clone();
    tokio::task::spawn_blocking(move || -> Result<()> {
        let dir = config.data_dir.join("intrinsics");
        std::fs::create_dir_all(&dir)?;
        let path = dir.join(format!("{}-{}.json", key.device.0, key.index));
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, serde_json::to_vec(&saved)?)?;
        std::fs::rename(tmp, path)?;
        Ok(())
    })
    .await
    .map_err(|_| Error::Stopped)??;
    let result = a
        .control
        .request(Action::CommitIntrinsic(key, session.generation, p))
        .await?;
    if key.device == DeviceId::LOCAL {
        a.usb.set_frame_tap(key.index, None);
    }
    Ok(Json(result))
}
async fn auto_start(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::StartAutoAlignment).await?))
}
async fn auto_finish(State(a): State<Admin>) -> Result<Json<Value>> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    a.control.request(Action::TakeAutoAlignment(tx)).await?;
    let collection = rx.await.map_err(|_| Error::Stopped)??;
    let generation = collection.generation;
    let report = tokio::task::spawn_blocking(move || collection.solve())
        .await
        .map_err(|_| Error::Stopped)??;
    Ok(Json(
        a.control
            .request(Action::CommitAutoAlignment(generation, Box::new(report)))
            .await?,
    ))
}
async fn alignment_cancel(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::CancelAlignment).await?))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyStart {
    height_m: Option<f64>,
    #[serde(default)]
    mode: Option<String>,
    #[serde(default)]
    cameras: Vec<String>,
}
async fn body_start(
    State(a): State<Admin>,
    ApiJson(input): ApiJson<BodyStart>,
) -> Result<Json<Value>> {
    if input.mode.as_deref() == Some("add_camera") {
        if input.cameras.len() != 1 || input.height_m.is_some() {
            return Err(Error::Invalid(
                "追加するカメラを1台指定してください。身長は既存校正を使います",
            ));
        }
        return Ok(Json(
            a.control
                .request(Action::AddBodyCamera(key(&input.cameras[0])?))
                .await?,
        ));
    }
    if !matches!(input.mode.as_deref(), None | Some("full")) || !input.cameras.is_empty() {
        return Err(Error::Invalid("身体校正モードが不正です"));
    }
    let height_m = input
        .height_m
        .ok_or(Error::Invalid("身長を入力してください"))?;
    crate::engine::body_calib::validate_height(height_m)?;
    let result = a
        .control
        .request(Action::StartBodyCalibration(height_m))
        .await?;
    let mut config = a.config.clone();
    config.body_height_m = Some(height_m);
    tokio::task::spawn_blocking(move || config.save_preserving_output())
        .await
        .map_err(|_| Error::Stopped)??;
    Ok(Json(result))
}
async fn body_session(control: &Control) -> Result<crate::engine::body_calib::Session> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    control.request(Action::GetBodyCalibration(tx)).await?;
    rx.await.map_err(|_| Error::Stopped)?
}
async fn body_status(State(a): State<Admin>) -> Result<Json<Value>> {
    snapshot_field(&a, "body_calibration")
}
async fn body_finish(State(a): State<Admin>) -> Result<(axum::http::StatusCode, Json<Value>)> {
    body_session(&a.control).await?.finish()?;
    Ok((axum::http::StatusCode::ACCEPTED, Json(json!({"ok":true}))))
}
async fn body_accept(State(a): State<Admin>) -> Result<Json<Value>> {
    let session = body_session(&a.control).await?;
    let profiles = session.accept().await?;
    Ok(Json(
        a.control
            .request(Action::CommitBodyCalibration(session.generation, profiles))
            .await?,
    ))
}
async fn body_cancel(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(
        a.control.request(Action::CancelBodyCalibration).await?,
    ))
}

async fn vr_start(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::StartVrCalibration).await?))
}
async fn vr_session(control: &Control) -> Result<crate::engine::vr_calib::Session> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    control.request(Action::GetVrCalibration(tx)).await?;
    rx.await.map_err(|_| Error::Stopped)?
}
async fn vr_status(State(a): State<Admin>) -> Result<Json<Value>> {
    snapshot_field(&a, "vr_calibration")
}
async fn floor_status(State(a): State<Admin>) -> Result<Json<Value>> {
    snapshot_field(&a, "floor")
}
async fn space_status(State(a): State<Admin>) -> Result<Json<Value>> {
    snapshot_field(&a, "vr_space")
}
fn snapshot_field(a: &Admin, name: &str) -> Result<Json<Value>> {
    Ok(Json(
        a.control.snapshots.read().map_err(|_| Error::Stopped)?.0[name].clone(),
    ))
}
async fn vr_finish(State(a): State<Admin>) -> Result<(axum::http::StatusCode, Json<Value>)> {
    vr_session(&a.control).await?.finish()?;
    Ok((axum::http::StatusCode::ACCEPTED, Json(json!({"ok":true}))))
}
async fn vr_accept(State(a): State<Admin>) -> Result<Json<Value>> {
    let session = vr_session(&a.control).await?;
    let profiles = session.accept().await?;
    Ok(Json(
        a.control
            .request(Action::CommitVrCalibration(session.generation, profiles))
            .await?,
    ))
}
async fn vr_cancel(State(a): State<Admin>) -> Result<Json<Value>> {
    Ok(Json(a.control.request(Action::CancelVrCalibration).await?))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FloorInput {
    height_m: f64,
}
async fn manual_floor(
    State(a): State<Admin>,
    ApiJson(f): ApiJson<FloorInput>,
) -> Result<Json<Value>> {
    Ok(Json(
        a.control.request(Action::ManualFloor(f.height_m)).await?,
    ))
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FloorBoardInput {
    key: String,
}
async fn board_floor(
    State(a): State<Admin>,
    ApiJson(f): ApiJson<FloorBoardInput>,
) -> Result<Json<Value>> {
    Ok(Json(
        a.control.request(Action::BoardFloor(key(&f.key)?)).await?,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constraints_join_by_exact_camera_key_and_missing_controls_stay_unknown() {
        let mut status = json!({"cameras":[{"key":"1:0"},{"key":"1:1"},{"key":"0:0"}]});
        let mut peers = json!([{"device_id":"1","cameras":[
            {"key":"1:0","constraints":["focus_unlocked","exposure_unlocked"]},
            {"key":"1:1","constraints":[]}
        ]}]);
        expose_constraints(&mut status, &mut peers);
        assert_eq!(
            status["cameras"][0]["constraints"],
            json!(["focus_unlocked", "exposure_unlocked"])
        );
        assert_eq!(status["cameras"][1]["constraints"], json!([]));
        assert!(status["cameras"][2]["constraints"].is_null());
        assert!(peers[0].get("cameras").is_none());
        assert_eq!(peers[0]["device_id"], "1");
    }
}
