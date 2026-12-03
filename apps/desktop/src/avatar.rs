//! Private, loopback-only VRM storage for the administration preview.
use axum::{
    Json, Router,
    body::Bytes,
    extract::{DefaultBodyLimit, State},
    http::{HeaderMap, StatusCode, header},
    response::{IntoResponse, Response},
    routing::get,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{SystemTime, UNIX_EPOCH},
};

const MAX_AVATAR: usize = 128 * 1024 * 1024;
const MAX_JSON: usize = 16 * 1024 * 1024;
const MAX_METADATA: u64 = 8 * 1024;

#[derive(Clone)]
struct AvatarStore {
    directory: PathBuf,
    lock: Arc<Mutex<()>>,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Metadata {
    sha256: String,
    size: u64,
    vrm_version: String,
    title: Option<String>,
    saved_at_unix_ms: u64,
}

#[derive(Debug)]
enum ApiError {
    Invalid(&'static str),
    ContentType,
    Internal,
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        let (status, code, message) = match self {
            Self::Invalid(code) => (
                StatusCode::BAD_REQUEST,
                code,
                "VRMファイルを確認してください。",
            ),
            Self::ContentType => (
                StatusCode::UNSUPPORTED_MEDIA_TYPE,
                "invalid_content_type",
                "VRMをバイナリとして送信してください。",
            ),
            Self::Internal => (
                StatusCode::INTERNAL_SERVER_ERROR,
                "operation_failed",
                "ローカル処理に失敗しました。",
            ),
        };
        (status, Json(json!({"error": code, "message": message}))).into_response()
    }
}

pub(crate) fn router(data_dir: PathBuf) -> Router {
    let store = AvatarStore {
        directory: data_dir.join("avatar"),
        lock: Arc::new(Mutex::new(())),
    };
    Router::new()
        .route(
            "/api/admin/avatar",
            get(download).put(upload).delete(remove),
        )
        .route("/api/admin/avatar/info", get(info))
        .layer(DefaultBodyLimit::max(MAX_AVATAR))
        .with_state(store)
}

async fn upload(
    State(store): State<AvatarStore>,
    headers: HeaderMap,
    bytes: Bytes,
) -> Result<Json<Metadata>, ApiError> {
    if !headers
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .and_then(|v| v.split(';').next())
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("application/octet-stream"))
    {
        return Err(ApiError::ContentType);
    }
    tokio::task::spawn_blocking(move || store.save(&bytes))
        .await
        .map_err(|_| ApiError::Internal)?
        .map(Json)
}

async fn info(State(store): State<AvatarStore>) -> Result<Json<Value>, ApiError> {
    let current = tokio::task::spawn_blocking(move || store.load())
        .await
        .map_err(|_| ApiError::Internal)??;
    Ok(Json(match current {
        Some((metadata, _)) => {
            let mut value = serde_json::to_value(metadata).map_err(|_| ApiError::Internal)?;
            value["present"] = json!(true);
            value
        }
        None => json!({"present": false}),
    }))
}

async fn download(State(store): State<AvatarStore>) -> Result<Response, ApiError> {
    let current = tokio::task::spawn_blocking(move || store.load())
        .await
        .map_err(|_| ApiError::Internal)??;
    Ok(match current {
        Some((_, bytes)) => ([(header::CONTENT_TYPE, "model/gltf-binary")], bytes).into_response(),
        None => StatusCode::NOT_FOUND.into_response(),
    })
}

async fn remove(State(store): State<AvatarStore>) -> Result<StatusCode, ApiError> {
    tokio::task::spawn_blocking(move || store.remove())
        .await
        .map_err(|_| ApiError::Internal)??;
    Ok(StatusCode::NO_CONTENT)
}

impl AvatarStore {
    fn save(&self, bytes: &[u8]) -> Result<Metadata, ApiError> {
        if bytes.len() > MAX_AVATAR {
            return Err(ApiError::Invalid("too_large"));
        }
        let (version, title) = validate_glb(bytes, MAX_JSON)?;
        let saved_at_unix_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .ok()
            .and_then(|time| u64::try_from(time.as_millis()).ok())
            .ok_or(ApiError::Internal)?;
        let metadata = Metadata {
            sha256: format!("{:x}", Sha256::digest(bytes)),
            size: bytes.len() as u64,
            vrm_version: version.to_owned(),
            title,
            saved_at_unix_ms,
        };
        let metadata_bytes = serde_json::to_vec(&metadata).map_err(|_| ApiError::Internal)?;
        let _guard = self.lock.lock().map_err(|_| ApiError::Internal)?;
        check_path(&self.directory)?;
        std::fs::create_dir_all(&self.directory).map_err(|_| ApiError::Internal)?;
        mocap_local_server::write_private(&self.directory.join("avatar.vrm"), bytes)
            .map_err(|_| ApiError::Internal)?;
        mocap_local_server::write_private(&self.directory.join("avatar.json"), &metadata_bytes)
            .map_err(|_| ApiError::Internal)?;
        tracing::debug!(size = metadata.size, vrm_version = %metadata.vrm_version, "avatar saved");
        Ok(metadata)
    }

    fn load(&self) -> Result<Option<(Metadata, Vec<u8>)>, ApiError> {
        let _guard = self.lock.lock().map_err(|_| ApiError::Internal)?;
        let model = self.directory.join("avatar.vrm");
        let descriptor = self.directory.join("avatar.json");
        let read = || -> Option<(Metadata, Vec<u8>)> {
            if std::fs::symlink_metadata(&descriptor).ok()?.len() > MAX_METADATA {
                return None;
            }
            let metadata: Metadata =
                serde_json::from_slice(&mocap_local_server::read_private(&descriptor).ok()?)
                    .ok()?;
            if metadata.size > MAX_AVATAR as u64
                || std::fs::symlink_metadata(&model).ok()?.len() != metadata.size
                || !matches!(metadata.vrm_version.as_str(), "0.x" | "1.x")
            {
                return None;
            }
            let bytes = mocap_local_server::read_private(&model).ok()?;
            if bytes.len() as u64 != metadata.size
                || format!("{:x}", Sha256::digest(&bytes)) != metadata.sha256
            {
                return None;
            }
            Some((metadata, bytes))
        };
        Ok(read())
    }

    fn remove(&self) -> Result<(), ApiError> {
        let _guard = self.lock.lock().map_err(|_| ApiError::Internal)?;
        let model = self.directory.join("avatar.vrm");
        let descriptor = self.directory.join("avatar.json");
        check_path(&model)?;
        check_path(&descriptor)?;
        for path in [&model, &descriptor] {
            match std::fs::remove_file(path) {
                Ok(()) => {}
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                Err(_) => return Err(ApiError::Internal),
            }
        }
        Ok(())
    }
}

// Refuse existing links and Windows reparse points before creating or deleting files.
fn check_path(path: &Path) -> Result<(), ApiError> {
    for part in path.ancestors().filter(|part| !part.as_os_str().is_empty()) {
        match std::fs::symlink_metadata(part) {
            Ok(metadata) => {
                let linked = metadata.file_type().is_symlink();
                #[cfg(windows)]
                let linked = {
                    use std::os::windows::fs::MetadataExt;
                    linked || metadata.file_attributes() & 0x400 != 0
                };
                if linked {
                    return Err(ApiError::Internal);
                }
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(_) => return Err(ApiError::Internal),
        }
    }
    Ok(())
}

fn validate_glb(
    bytes: &[u8],
    json_limit: usize,
) -> Result<(&'static str, Option<String>), ApiError> {
    let word = |offset: usize| -> Option<u32> {
        Some(u32::from_le_bytes(
            bytes.get(offset..offset + 4)?.try_into().ok()?,
        ))
    };
    if bytes.get(..4) != Some(b"glTF")
        || word(4) != Some(2)
        || word(8).map(|n| n as usize) != Some(bytes.len())
    {
        return Err(ApiError::Invalid("not_glb"));
    }
    let length = word(12).ok_or(ApiError::Invalid("not_glb"))? as usize;
    if word(16) != Some(0x4e4f_534a)
        || !length.is_multiple_of(4)
        || bytes.get(20..).is_none_or(|b| length > b.len())
    {
        return Err(ApiError::Invalid("not_glb"));
    }
    if length > json_limit {
        return Err(ApiError::Invalid("too_large"));
    }
    let json: Value = serde_json::from_slice(&bytes[20..20 + length])
        .map_err(|_| ApiError::Invalid("invalid_json"))?;
    let extensions = &json["extensions"];
    let (version, hips, title) =
        if let Some(vrm) = extensions.get("VRMC_vrm").filter(|v| v.is_object()) {
            (
                "1.x",
                vrm.pointer("/humanoid/humanBones/hips/node")
                    .and_then(Value::as_u64),
                vrm.pointer("/meta/name"),
            )
        } else if let Some(vrm) = extensions.get("VRM").filter(|v| v.is_object()) {
            let hips = vrm
                .pointer("/humanoid/humanBones")
                .and_then(Value::as_array)
                .and_then(|bones| {
                    bones
                        .iter()
                        .find(|bone| bone.get("bone").and_then(Value::as_str) == Some("hips"))
                })
                .and_then(|bone| bone.get("node"))
                .and_then(Value::as_u64);
            ("0.x", hips, vrm.pointer("/meta/title"))
        } else {
            return Err(ApiError::Invalid("not_vrm"));
        };
    let node_count = json
        .get("nodes")
        .and_then(Value::as_array)
        .map_or(0, Vec::len);
    if hips.is_none_or(|node| node >= node_count as u64) {
        return Err(ApiError::Invalid("no_humanoid"));
    }
    let title = title
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(|s| s.chars().take(64).collect());
    Ok((version, title))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_local_server::{LocalServer, ServerConfig};
    use std::{
        net::SocketAddr,
        sync::atomic::{AtomicU64, Ordering},
    };
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    struct Directory(PathBuf);

    impl Directory {
        fn new() -> Self {
            static NEXT: AtomicU64 = AtomicU64::new(0);
            let path = std::env::temp_dir().join(format!(
                "mocap-avatar-test-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed)
            ));
            std::fs::create_dir_all(&path).unwrap();
            Self(path)
        }
    }
    impl Drop for Directory {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    fn glb(value: Value) -> Vec<u8> {
        let mut json = serde_json::to_vec(&value).unwrap();
        while !json.len().is_multiple_of(4) {
            json.push(b' ');
        }
        let mut bytes = Vec::new();
        bytes.extend_from_slice(b"glTF");
        bytes.extend_from_slice(&2u32.to_le_bytes());
        bytes.extend_from_slice(&((20 + json.len()) as u32).to_le_bytes());
        bytes.extend_from_slice(&(json.len() as u32).to_le_bytes());
        bytes.extend_from_slice(b"JSON");
        bytes.extend_from_slice(&json);
        bytes
    }

    fn fixture(version: &str, title: &str, padding: usize) -> Vec<u8> {
        let vrm = if version == "0.x" {
            json!({"VRM": {"meta": {"title": title}, "humanoid": {"humanBones": [{"bone": "hips", "node": 0}]}}})
        } else {
            json!({"VRMC_vrm": {"meta": {"name": title}, "humanoid": {"humanBones": {"hips": {"node": 0}}}}})
        };
        glb(
            json!({"asset":{"version":"2.0"}, "nodes":[{}], "extensions":vrm, "padding":"x".repeat(padding)}),
        )
    }

    fn code(result: Result<(&'static str, Option<String>), ApiError>) -> &'static str {
        match result {
            Err(ApiError::Invalid(code)) => code,
            _ => panic!("expected validation error"),
        }
    }

    #[test]
    fn validates_both_versions_and_rejects_bad_glb_json_and_humanoids() {
        for version in ["0.x", "1.x"] {
            let bytes = fixture(version, &format!("  {}  ", "あ".repeat(70)), 0);
            let (actual, title) = validate_glb(&bytes, MAX_JSON).unwrap();
            assert_eq!(actual, version);
            assert_eq!(title.unwrap(), "あ".repeat(64));
            assert_eq!(code(validate_glb(&bytes, 4)), "too_large");
        }
        let mut wrong_magic = fixture("1.x", "", 0);
        wrong_magic[0] = 0;
        assert_eq!(code(validate_glb(&wrong_magic, MAX_JSON)), "not_glb");
        let mut wrong_length = fixture("1.x", "", 0);
        wrong_length[8] ^= 1;
        assert_eq!(code(validate_glb(&wrong_length, MAX_JSON)), "not_glb");
        let mut wrong_chunk = fixture("1.x", "", 0);
        wrong_chunk[16] = 0;
        assert_eq!(code(validate_glb(&wrong_chunk, MAX_JSON)), "not_glb");
        let mut invalid_json = fixture("1.x", "", 0);
        invalid_json[20] = 0xff;
        assert_eq!(code(validate_glb(&invalid_json, MAX_JSON)), "invalid_json");
        assert_eq!(
            code(validate_glb(&glb(json!({"nodes":[{}]})), MAX_JSON)),
            "not_vrm"
        );
        for extensions in [
            json!({"VRM":{"humanoid":{"humanBones":[]}}}),
            json!({"VRMC_vrm":{"humanoid":{"humanBones":{}}}}),
            json!({"VRMC_vrm":{"humanoid":{"humanBones":{"hips":{"node":1}}}}}),
        ] {
            assert_eq!(
                code(validate_glb(
                    &glb(json!({"nodes":[{}],"extensions":extensions})),
                    MAX_JSON
                )),
                "no_humanoid"
            );
        }
    }

    struct Reply {
        status: u16,
        headers: String,
        body: Vec<u8>,
    }
    impl Reply {
        fn json(&self) -> Value {
            serde_json::from_slice(&self.body).unwrap()
        }
        fn no_store(&self) {
            assert!(self.headers.contains("cache-control: no-store"));
        }
    }
    async fn request(
        address: SocketAddr,
        method: &str,
        path: &str,
        headers: &str,
        body: &[u8],
    ) -> Reply {
        let mut stream = tokio::net::TcpStream::connect(address).await.unwrap();
        let request = format!(
            "{method} {path} HTTP/1.1\r\nHost: {address}\r\nConnection: close\r\nContent-Length: {}\r\n{headers}\r\n",
            body.len()
        );
        stream.write_all(request.as_bytes()).await.unwrap();
        stream.write_all(body).await.unwrap();
        let mut response = Vec::new();
        tokio::time::timeout(
            std::time::Duration::from_secs(20),
            stream.read_to_end(&mut response),
        )
        .await
        .unwrap()
        .unwrap();
        let end = response
            .windows(4)
            .position(|part| part == b"\r\n\r\n")
            .unwrap();
        let headers = String::from_utf8(response[..end].to_vec())
            .unwrap()
            .to_ascii_lowercase();
        Reply {
            status: headers.split_whitespace().nth(1).unwrap().parse().unwrap(),
            headers,
            body: response[end + 4..].to_vec(),
        }
    }
    fn authorized(address: SocketAddr) -> String {
        format!(
            "X-Mocap-Admin: 1\r\nOrigin: http://{address}\r\nContent-Type: application/octet-stream\r\n"
        )
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn guarded_http_round_trip_corruption_and_demo_directory() {
        let dir = Directory::new();
        let data = dir.0.join("demo");
        let mut config = ServerConfig::new(data.clone());
        config.admin_port = 0;
        config.extra_admin_router = Some(router(data.clone()));
        let server = LocalServer::start(config).await.unwrap();
        let address = server.admin_addr;
        let auth = authorized(address);
        let initial = request(address, "GET", "/api/admin/avatar/info", &auth, &[]).await;
        assert_eq!(initial.json(), json!({"present":false}));
        initial.no_store();
        let v0 = fixture("0.x", "  Test model  ", 0);
        let v1 = fixture("1.x", "Next", 2 * 1024 * 1024);
        let denied = request(
            address,
            "PUT",
            "/api/admin/avatar",
            &format!("Origin: http://{address}\r\nContent-Type: application/octet-stream\r\n"),
            &v0,
        )
        .await;
        assert_eq!(denied.status, 403);
        denied.no_store();
        let denied = request(address, "PUT", "/api/admin/avatar", "X-Mocap-Admin: 1\r\nOrigin: http://example.com\r\nContent-Type: application/octet-stream\r\n", &v0).await;
        assert_eq!(denied.status, 403);
        assert_eq!(
            request(address, "GET", "/api/admin/avatar", "", &[])
                .await
                .status,
            403
        );
        for (bytes, version, title) in [(&v0, "0.x", "Test model"), (&v1, "1.x", "Next")] {
            let saved = request(address, "PUT", "/api/admin/avatar", &auth, bytes).await;
            assert_eq!(saved.status, 200);
            saved.no_store();
            let metadata = saved.json();
            assert_eq!(metadata["vrm_version"], version);
            assert_eq!(metadata["title"], title);
            assert_eq!(metadata["size"], bytes.len());
            assert_eq!(metadata["sha256"], format!("{:x}", Sha256::digest(bytes)));
            assert!(metadata["saved_at_unix_ms"].as_u64().unwrap() > 0);
            let info = request(address, "GET", "/api/admin/avatar/info", &auth, &[]).await;
            assert_eq!(info.json()["present"], true);
            assert_eq!(info.json()["sha256"], metadata["sha256"]);
            let download = request(address, "GET", "/api/admin/avatar", &auth, &[]).await;
            assert_eq!(download.status, 200);
            assert!(download.headers.contains("content-type: model/gltf-binary"));
            download.no_store();
            assert_eq!(&download.body, bytes);
        }
        assert!(!dir.0.join("avatar/avatar.vrm").exists());
        let file = data.join("avatar/avatar.vrm");
        let mut corrupt = v1.clone();
        *corrupt.last_mut().unwrap() ^= 1;
        std::fs::write(&file, corrupt).unwrap();
        assert_eq!(
            request(address, "GET", "/api/admin/avatar/info", &auth, &[])
                .await
                .json(),
            json!({"present":false})
        );
        assert_eq!(
            request(address, "GET", "/api/admin/avatar", &auth, &[])
                .await
                .status,
            404
        );
        for _ in 0..2 {
            let removed = request(address, "DELETE", "/api/admin/avatar", &auth, &[]).await;
            assert_eq!(removed.status, 204);
            removed.no_store();
        }
        assert!(!file.exists());
        assert!(!data.join("avatar/avatar.json").exists());
        server.stop().await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn rejects_declared_oversize_before_body_and_preserves_other_limits() {
        let dir = Directory::new();
        let mut config = ServerConfig::new(dir.0.clone());
        config.admin_port = 0;
        config.extra_admin_router = Some(router(dir.0.clone()));
        let server = LocalServer::start(config).await.unwrap();
        let address = server.admin_addr;
        let auth = authorized(address);
        let mut stream = tokio::net::TcpStream::connect(address).await.unwrap();
        let headers = format!(
            "PUT /api/admin/avatar HTTP/1.1\r\nHost: {address}\r\n{auth}Content-Length: {}\r\n\r\n",
            MAX_AVATAR + 1
        );
        stream.write_all(headers.as_bytes()).await.unwrap();
        let mut response = [0; 2048];
        let n = tokio::time::timeout(
            std::time::Duration::from_secs(2),
            stream.read(&mut response),
        )
        .await
        .unwrap()
        .unwrap();
        let response = String::from_utf8_lossy(&response[..n]);
        assert!(response.starts_with("HTTP/1.1 413"));
        assert!(
            response
                .to_ascii_lowercase()
                .contains("cache-control: no-store")
        );
        let other = request(address, "POST", "/api/admin/avatar", &auth, &[0; 8193]).await;
        assert_eq!(other.status, 413);
        assert_eq!(other.json()["error"], "body_too_large");

        let mut first = tokio::net::TcpStream::connect(address).await.unwrap();
        let headers = format!(
            "PUT /api/admin/avatar HTTP/1.1\r\nHost: {address}\r\n{auth}Content-Length: 2\r\n\r\nx"
        );
        first.write_all(headers.as_bytes()).await.unwrap();
        // The partial body holds the only upload slot until its request completes.
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
        let busy = request(address, "PUT", "/api/admin/avatar", &auth, &[]).await;
        assert_eq!(busy.status, 503);
        assert_eq!(busy.json()["error"], "busy");
        busy.no_store();
        drop(first);
        server.stop().await;
    }
}
