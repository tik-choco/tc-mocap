//! Pinned setup downloads, isolated from camera and output workers.
#![cfg_attr(not(windows), allow(dead_code))]
#[cfg(test)]
mod tests;
#[cfg(windows)]
mod winhttp;
mod zip;

use crate::{Config, Error};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread::JoinHandle,
    time::{Duration, Instant},
};

type Result<T> = std::result::Result<T, Failure>;

/// Only reason codes cross the setup status boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
enum Failure {
    HttpsRequired,
    RedirectRefused,
    HttpError,
    SizeOverflow,
    Truncated,
    HashMismatch,
    IoFailed,
    ZipInvalid,
    Cancelled,
    #[cfg(not(windows))]
    UnsupportedPlatform,
    WorkerFailed,
    CustomPaths,
}
impl From<std::io::Error> for Failure {
    fn from(_: std::io::Error) -> Self {
        Self::IoFailed
    }
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Artifact {
    file: String,
    size: u64,
    url: String,
    sha256: String,
    redirect_urls: Vec<String>,
    entries: Vec<(String, String, String, u64)>,
}
fn artifacts() -> Result<Vec<Artifact>> {
    let artifacts: Vec<Artifact> =
        serde_json::from_str(include_str!("../../../../models/artifacts.json"))
            .map_err(|_| Failure::WorkerFailed)?;
    if artifacts.is_empty() {
        return Err(Failure::WorkerFailed);
    }
    for a in &artifacts {
        if !zip::safe_name(&a.file)
            || a.file.contains('/')
            || a.size == 0
            || a.size > zip::MAX_ARCHIVE
            || !valid_hash(&a.sha256)
            || a.entries.is_empty()
            || a.entries.iter().any(|(name, destination, hash, size)| {
                !zip::safe_name(name)
                    || !zip::safe_name(destination)
                    || !["runtime", "models"]
                        .contains(&destination.split('/').next().unwrap_or_default())
                    || !valid_hash(hash)
                    || *size == 0
                    || *size > 160 * 1024 * 1024
            })
        {
            return Err(Failure::WorkerFailed);
        }
        https_parts(&a.url)?;
        for url in &a.redirect_urls {
            https_parts(url)?;
        }
    }
    Ok(artifacts)
}
fn valid_hash(hash: &str) -> bool {
    hash.len() == 64
        && hash
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}
fn digest(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

/// Parse only preapproved absolute HTTPS URLs; no credentials or alternate ports.
fn https_parts(url: &str) -> Result<(&str, &str)> {
    let tail = url.strip_prefix("https://").ok_or(Failure::HttpsRequired)?;
    let (host, path) = tail.split_once('/').ok_or(Failure::RedirectRefused)?;
    if host.is_empty()
        || !host
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'.' || b == b'-')
        || path.is_empty()
        || url
            .chars()
            .any(|c| c.is_control() || c.is_whitespace() || c == '#' || c == '\\')
    {
        return Err(Failure::RedirectRefused);
    }
    Ok((host, &tail[host.len()..]))
}
fn allowed_url(artifact: &Artifact, url: &str) -> Result<()> {
    https_parts(url)?;
    if url != artifact.url && !artifact.redirect_urls.iter().any(|u| u == url) {
        return Err(Failure::RedirectRefused);
    }
    Ok(())
}

struct Response {
    status: u32,
    location: Option<String>,
    length: Option<u64>,
    range: Option<String>,
    body: Box<dyn Read>,
}
/// A response never follows redirects internally. The installer validates each hop.
trait Fetcher {
    fn open(&self, url: &str, offset: u64) -> Result<Response>;
}
fn fetch(fetcher: &dyn Fetcher, a: &Artifact, offset: u64, stop: &AtomicBool) -> Result<Response> {
    let mut url = a.url.clone();
    for _ in 0..6 {
        if stop.load(Ordering::Acquire) {
            return Err(Failure::Cancelled);
        }
        allowed_url(a, &url)?;
        let response = fetcher.open(&url, offset)?;
        if [301, 302, 303, 307, 308].contains(&response.status) {
            url = response.location.ok_or(Failure::RedirectRefused)?;
            allowed_url(a, &url)?;
        } else {
            return Ok(response);
        }
    }
    Err(Failure::RedirectRefused)
}
fn matches(path: &Path, size: u64, hash: &str) -> Result<bool> {
    let mut file = match File::open(path) {
        Ok(file) => file,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(false),
        Err(e) => return Err(e.into()),
    };
    if file.metadata()?.len() != size {
        return Ok(false);
    }
    let mut sha = Sha256::new();
    let mut buffer = [0; 65536];
    let mut received = 0_u64;
    loop {
        let n = file.read(&mut buffer)?;
        if n == 0 {
            break;
        }
        received += n as u64;
        if received > size {
            return Ok(false);
        }
        sha.update(&buffer[..n]);
    }
    Ok(received == size && format!("{:x}", sha.finalize()) == hash)
}
fn remove_if_present(path: &Path) -> Result<()> {
    match fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}

#[derive(Clone, Serialize)]
struct Progress {
    artifact: String,
    received_bytes: u64,
    total_bytes: u64,
}

fn archive(
    fetcher: &dyn Fetcher,
    a: &Artifact,
    cache: &Path,
    stop: &AtomicBool,
    progress: &mut dyn FnMut(Progress),
) -> Result<PathBuf> {
    fs::create_dir_all(cache)?;
    let finished = cache.join(&a.file);
    if matches(&finished, a.size, &a.sha256)? {
        return Ok(finished);
    }
    let partial = cache.join(format!("{}.part", a.file));
    let mut offset = match fs::metadata(&partial) {
        Ok(m) => m.len(),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => 0,
        Err(e) => return Err(e.into()),
    };
    if offset > a.size {
        remove_if_present(&partial)?;
        offset = 0;
    }
    if offset == a.size {
        if matches(&partial, a.size, &a.sha256)? {
            fs::rename(&partial, &finished)?;
            return Ok(finished);
        }
        remove_if_present(&partial)?;
        offset = 0;
    }
    let started = Instant::now();
    let mut response = fetch(fetcher, a, offset, stop)?;
    match response.status {
        200 => offset = 0, // Server ignored Range. Safely start again, never append.
        206 if offset > 0
            && response.range.as_deref()
                == Some(&format!("bytes {}-{}/{}", offset, a.size - 1, a.size)) => {}
        _ => return Err(Failure::HttpError),
    }
    if response
        .length
        .is_some_and(|length| length > a.size - offset)
    {
        return Err(Failure::SizeOverflow);
    }
    if response
        .length
        .is_some_and(|length| length < a.size - offset)
    {
        return Err(Failure::Truncated);
    }
    let mut sha = Sha256::new();
    if offset > 0 {
        let mut prior = File::open(&partial)?.take(offset);
        let mut buffer = [0; 65536];
        let mut hashed = 0_u64;
        loop {
            let n = prior.read(&mut buffer)?;
            if n == 0 {
                break;
            }
            hashed += n as u64;
            sha.update(&buffer[..n]);
        }
        if hashed != offset {
            return Err(Failure::IoFailed);
        }
    }
    let mut output = OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(offset == 0)
        .append(offset > 0)
        .open(&partial)?;
    let mut received = offset;
    let mut buffer = [0; 65536];
    progress(Progress {
        artifact: a.file.clone(),
        received_bytes: received,
        total_bytes: a.size,
    });
    loop {
        if stop.load(Ordering::Acquire) {
            return Err(Failure::Cancelled);
        }
        if started.elapsed() > Duration::from_secs(300) {
            return Err(Failure::HttpError);
        }
        let n = response
            .body
            .read(&mut buffer)
            .map_err(|_| Failure::HttpError)?;
        if n == 0 {
            break;
        }
        received += n as u64;
        if received > a.size {
            drop(output);
            remove_if_present(&partial)?;
            return Err(Failure::SizeOverflow);
        }
        sha.update(&buffer[..n]);
        output.write_all(&buffer[..n])?;
        progress(Progress {
            artifact: a.file.clone(),
            received_bytes: received,
            total_bytes: a.size,
        });
    }
    output.sync_all()?;
    drop(output);
    if received != a.size {
        return Err(Failure::Truncated);
    }
    if format!("{:x}", sha.finalize()) != a.sha256 {
        remove_if_present(&partial)?;
        return Err(Failure::HashMismatch);
    }
    fs::rename(&partial, &finished)?;
    tracing::info!(
        artifact = a.file,
        received_bytes = received,
        "setup archive verified"
    );
    Ok(finished)
}

fn atomic_write(path: &Path, bytes: &[u8]) -> Result<()> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let parent = path.parent().ok_or(Failure::IoFailed)?;
    fs::create_dir_all(parent)?;
    let name = path.file_name().ok_or(Failure::IoFailed)?.to_string_lossy();
    let temp = parent.join(format!(
        "{name}.{}.{}.tmp",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temp)?;
    let result = (|| {
        file.write_all(bytes)?;
        file.sync_all()?;
        drop(file);
        fs::rename(&temp, path)?;
        Ok(())
    })();
    let _ = remove_if_present(&temp);
    result
}
/// Refresh bundled metadata without fetching weights or changing download preferences.
fn refresh_manifests(data: &Path) -> Result<bool> {
    fs::create_dir_all(data.join("models"))?;
    let mut changed = false;
    for (name, bytes) in [
        (
            "person-detector.json",
            include_bytes!("../../../../models/manifests/person-detector.yolox-tiny-humanart.json")
                .as_slice(),
        ),
        (
            "wholebody.json",
            include_bytes!("../../../../models/manifests/wholebody.rtmw-dw-l-m.json").as_slice(),
        ),
        (
            "hand.json",
            include_bytes!("../../../../models/manifests/hand.rtmpose-m-hand5.json").as_slice(),
        ),
    ] {
        let path = data.join("models").join(name);
        if !matches(&path, bytes.len() as u64, &digest(bytes))? {
            mocap_local_server::write_private(&path, bytes).map_err(|_| Failure::IoFailed)?;
            changed = true;
        } else {
            // Also tighten permissions on metadata installed by older binaries.
            mocap_local_server::read_private(&path).map_err(|_| Failure::IoFailed)?;
        }
    }
    Ok(changed)
}
fn install(
    fetcher: &dyn Fetcher,
    artifacts: &[Artifact],
    data: &Path,
    stop: &AtomicBool,
    progress: &mut dyn FnMut(Progress),
) -> Result<()> {
    refresh_manifests(data)?;
    for a in artifacts {
        if stop.load(Ordering::Acquire) {
            return Err(Failure::Cancelled);
        }
        let mut pending = Vec::new();
        for entry in &a.entries {
            if !matches(&data.join(&entry.1), entry.3, &entry.2)? {
                pending.push(entry);
            }
        }
        if pending.is_empty() {
            continue;
        }
        progress(Progress {
            artifact: a.file.clone(),
            received_bytes: 0,
            total_bytes: a.size,
        });
        let path = archive(fetcher, a, &data.join("cache/usb-setup"), stop, progress)?;
        // Both reads and decompression are bounded by pinned and ZIP limits.
        let mut bytes = Vec::new();
        File::open(path)?.take(a.size + 1).read_to_end(&mut bytes)?;
        if bytes.len() as u64 != a.size || digest(&bytes) != a.sha256 {
            return Err(Failure::HashMismatch);
        }
        let zip = zip::Zip::read(&bytes)?;
        let extracted = pending
            .iter()
            .map(|entry| {
                let bytes = zip.extract(&entry.0, entry.3)?;
                if digest(&bytes) != entry.2 {
                    return Err(Failure::HashMismatch);
                }
                Ok((data.join(&entry.1), bytes))
            })
            .collect::<Result<Vec<_>>>()?;
        for (path, bytes) in extracted {
            if stop.load(Ordering::Acquire) {
                return Err(Failure::Cancelled);
            }
            atomic_write(&path, &bytes)?;
        }
    }
    Ok(())
}

#[derive(Default)]
struct State {
    running: bool,
    progress: Option<Progress>,
    failure: Option<Failure>,
}
/// One startup/retry setup worker per installation; status reads never hash large files.
#[derive(Clone)]
pub(crate) struct Downloads {
    config: Config,
    state: Arc<Mutex<State>>,
    worker: Arc<Mutex<Option<JoinHandle<()>>>>,
    stop: Arc<AtomicBool>,
}
impl Downloads {
    pub fn new(config: Config, stop: Arc<AtomicBool>) -> Self {
        let failure = refresh_manifests(&config.data_dir).err();
        Self {
            config,
            state: Arc::new(Mutex::new(State {
                failure,
                ..State::default()
            })),
            worker: Arc::default(),
            stop,
        }
    }
    /// Explicit setup requests work even when the startup download policy is off.
    pub fn start(&self) -> crate::Result<bool> {
        if self.stop.load(Ordering::Acquire) {
            return Err(Error::Stopped);
        }
        let mut worker = self.worker.lock().map_err(|_| Error::Stopped)?;
        let mut state = self.state.lock().map_err(|_| Error::Stopped)?;
        if state.running {
            return Ok(false);
        }
        if let Some(previous) = worker.take() {
            let _ = previous.join();
        }
        state.running = true;
        state.failure = None;
        state.progress = artifacts().ok().and_then(|artifacts| {
            artifacts.first().map(|a| Progress {
                artifact: a.file.clone(),
                received_bytes: 0,
                total_bytes: a.size,
            })
        });
        let this = self.clone();
        let handle = std::thread::Builder::new()
            .name("model-setup".into())
            .spawn(move || {
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| this.run()))
                    .unwrap_or(Err(Failure::WorkerFailed));
                if let Ok(mut state) = this.state.lock() {
                    state.running = false;
                    state.progress = None;
                    state.failure = result.err();
                }
                if result.is_err() {
                    tracing::warn!("setup download failed; see setup status");
                }
            });
        match handle {
            Ok(handle) => {
                *worker = Some(handle);
                Ok(true)
            }
            Err(_) => {
                state.running = false;
                state.failure = Some(Failure::WorkerFailed);
                Err(Error::Stopped)
            }
        }
    }
    fn run(&self) -> Result<()> {
        if self.config.ort_dylib.is_some() || self.config.model_manifest.is_some() {
            return Err(Failure::CustomPaths);
        }
        #[cfg(windows)]
        {
            let pinned = artifacts()?;
            install(
                &winhttp::WinHttp,
                &pinned,
                &self.config.data_dir,
                &self.stop,
                &mut |progress| {
                    if let Ok(mut state) = self.state.lock() {
                        state.progress = Some(progress);
                    }
                },
            )
        }
        #[cfg(not(windows))]
        {
            Err(Failure::UnsupportedPlatform)
        }
    }
    pub fn apply_status(&self, setup: &mut serde_json::Value) -> crate::Result<()> {
        let state = self.state.lock().map_err(|_| Error::Stopped)?;
        setup["auto_download_models"] = self.config.auto_download_models.into();
        setup["download"] = serde_json::to_value(&state.progress)?;
        setup["download_error"] = serde_json::to_value(state.failure)?;
        setup["hand_refine"] = crate::usb::hand_asset_status(&self.config).into();
        setup["hand_model"] = if crate::usb::hand_asset_status(&self.config) == "available" {
            "ready"
        } else if state.running {
            "downloading"
        } else if state.failure.is_some() {
            "download_failed"
        } else {
            "missing"
        }
        .into();
        let body_ready = crate::usb::usb_inference_status(&self.config) == "ready";
        if state.running && !body_ready {
            setup["usb_inference"] = "downloading".into();
        } else if state.failure.is_some() && !body_ready {
            setup["usb_inference"] = "download_failed".into();
        }
        Ok(())
    }
    /// Wait for verified assets before starting USB capture.
    pub fn ensure_available(&self) -> crate::Result<()> {
        // Optional hand assets must never prevent starting an already prepared body pipeline.
        if crate::usb::usb_inference_status(&self.config) == "ready" {
            return Ok(());
        }
        let state = self.state.lock().map_err(|_| Error::Stopped)?;
        if state.running {
            return Err(Error::Invalid(
                "USBモデルの準備が完了するまでお待ちください",
            ));
        }
        if state.failure.is_some() {
            return Err(Error::Invalid("USBモデルの取得を再試行してください"));
        }
        Ok(())
    }
    pub async fn shutdown(&self) {
        self.stop.store(true, Ordering::Release);
        let worker = self.worker.lock().ok().and_then(|mut worker| worker.take());
        if let Some(worker) = worker {
            let _ = tokio::task::spawn_blocking(move || worker.join()).await;
        }
    }
}
