use super::*;
use std::{cell::RefCell, collections::VecDeque, io::Cursor};

struct Directory(PathBuf);
impl Directory {
    fn new() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/test-download/tests");
        fs::create_dir_all(&root).unwrap();
        let dir = root.join(format!(
            "{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&dir).unwrap();
        Self(dir)
    }
}
impl Drop for Directory {
    fn drop(&mut self) {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test-download/tests")
            .canonicalize()
            .unwrap();
        let target = self.0.canonicalize().unwrap();
        assert!(target.starts_with(&root) && target != root);
        let _ = fs::remove_dir_all(target);
    }
}
fn artifact(bytes: &[u8]) -> Artifact {
    Artifact {
        file: "test.zip".into(),
        size: bytes.len() as u64,
        url: "https://example.com/test.zip".into(),
        redirect_urls: vec!["https://example.com/pinned.zip".into()],
        sha256: digest(bytes),
        entries: vec![],
    }
}
fn response(status: u32, bytes: &[u8]) -> Response {
    Response {
        status,
        location: None,
        length: None,
        range: None,
        body: Box::new(Cursor::new(bytes.to_vec())),
    }
}
#[derive(Default)]
struct Fake {
    responses: RefCell<VecDeque<Response>>,
    calls: RefCell<Vec<(String, u64)>>,
}
impl Fetcher for Fake {
    fn open(&self, url: &str, offset: u64) -> Result<Response> {
        self.calls.borrow_mut().push((url.to_owned(), offset));
        self.responses
            .borrow_mut()
            .pop_front()
            .ok_or(Failure::HttpError)
    }
}
fn fake(responses: Vec<Response>) -> Fake {
    Fake {
        responses: RefCell::new(responses.into()),
        ..Default::default()
    }
}
fn obtain(fake: &Fake, a: &Artifact, dir: &Directory) -> Result<PathBuf> {
    archive(fake, a, &dir.0, &AtomicBool::new(false), &mut |_| {})
}

#[test]
fn pinned_table_matches_manifests_and_has_safe_paths() {
    let list = artifacts().unwrap();
    assert_eq!(list.len(), 5);
    assert_eq!(list.iter().map(|a| a.entries.len()).sum::<usize>(), 6);
    for a in list {
        allowed_url(&a, &a.url).unwrap();
        for url in &a.redirect_urls {
            allowed_url(&a, url).unwrap();
        }
        for (_, destination, hash, _) in a.entries {
            let manifest = match destination.as_str() {
                "models/person-detector.onnx" => Some(include_str!(
                    "../../../../models/manifests/person-detector.yolox-tiny-humanart.json"
                )),
                "models/wholebody.onnx" => Some(include_str!(
                    "../../../../models/manifests/wholebody.rtmw-dw-l-m.json"
                )),
                "models/hand.onnx" => Some(include_str!(
                    "../../../../models/manifests/hand.rtmpose-m-hand5.json"
                )),
                _ => None,
            };
            if let Some(manifest) = manifest {
                let value: serde_json::Value = serde_json::from_str(manifest).unwrap();
                assert_eq!(value["sha256"], hash);
            }
        }
    }
}
#[test]
fn archive_verifies_stream_and_skips_verified_files() {
    let dir = Directory::new();
    let bytes = b"synthetic archive";
    let a = artifact(bytes);
    let fetch = fake(vec![response(200, bytes)]);
    let path = obtain(&fetch, &a, &dir).unwrap();
    assert_eq!(fs::read(&path).unwrap(), bytes);
    assert_eq!(obtain(&fetch, &a, &dir).unwrap(), path);
    assert_eq!(fetch.calls.borrow().len(), 1);
    fs::write(&path, b"corrupt").unwrap();
    fetch.responses.borrow_mut().push_back(response(200, bytes));
    obtain(&fetch, &a, &dir).unwrap();
    assert_eq!(fetch.calls.borrow().len(), 2);
}
#[test]
fn hash_size_and_truncation_never_promote_partial_files() {
    let dir = Directory::new();
    let a = artifact(b"correct");
    for (bytes, expected) in [
        (b"changed".as_slice(), Failure::HashMismatch),
        (b"too-long".as_slice(), Failure::SizeOverflow),
        (b"short".as_slice(), Failure::Truncated),
    ] {
        remove_if_present(&dir.0.join("test.zip.part")).unwrap();
        assert_eq!(
            obtain(&fake(vec![response(200, bytes)]), &a, &dir),
            Err(expected)
        );
        assert!(!dir.0.join("test.zip").exists());
        if expected != Failure::Truncated {
            assert!(!dir.0.join("test.zip.part").exists());
        }
    }
}
#[test]
fn content_length_and_range_headers_are_checked() {
    let dir = Directory::new();
    let a = artifact(b"correct");
    for (length, expected) in [(8, Failure::SizeOverflow), (6, Failure::Truncated)] {
        let mut r = response(200, b"correct");
        r.length = Some(length);
        assert_eq!(obtain(&fake(vec![r]), &a, &dir), Err(expected));
    }
    fs::write(dir.0.join("test.zip.part"), b"cor").unwrap();
    for range in [None, Some("bytes 0-6/7".into()), Some("bytes 3-6/8".into())] {
        let mut r = response(206, b"rect");
        r.range = range;
        assert_eq!(obtain(&fake(vec![r]), &a, &dir), Err(Failure::HttpError));
    }
}
#[test]
fn redirects_allow_only_pinned_https_files_before_contact() {
    let a = artifact(b"archive");
    for (location, expected) in [
        ("http://example.com/pinned.zip", Failure::HttpsRequired),
        ("https://example.com/other.zip", Failure::RedirectRefused),
        (
            "https://other.example.com/test.zip",
            Failure::RedirectRefused,
        ),
    ] {
        let mut r = response(302, b"");
        r.location = Some(location.into());
        let fetcher = fake(vec![r]);
        assert!(matches!(fetch(&fetcher, &a, 0, &AtomicBool::new(false)), Err(e) if e == expected));
        assert_eq!(fetcher.calls.borrow().len(), 1);
    }
    let mut r = response(302, b"");
    r.location = Some(a.redirect_urls[0].clone());
    let fetcher = fake(vec![r, response(200, b"archive")]);
    assert_eq!(
        fetch(&fetcher, &a, 0, &AtomicBool::new(false))
            .unwrap()
            .status,
        200
    );
    assert_eq!(fetcher.calls.borrow()[1].0, a.redirect_urls[0]);
    for url in [
        "https://user@example.com/x",
        "https://example.com:443/x",
        "https://example.com/x#secret",
        "https://example.com/x\r\ny",
    ] {
        assert!(https_parts(url).is_err());
    }
}
struct Interrupted {
    bytes: Cursor<Vec<u8>>,
}
impl Read for Interrupted {
    fn read(&mut self, buffer: &mut [u8]) -> std::io::Result<usize> {
        if self.bytes.position() == 3 {
            return Err(std::io::Error::from(std::io::ErrorKind::ConnectionReset));
        }
        self.bytes.read(&mut buffer[..3])
    }
}
#[test]
fn interrupted_download_resumes_with_final_full_hash() {
    let dir = Directory::new();
    let a = artifact(b"correct");
    let mut r = response(200, b"");
    r.body = Box::new(Interrupted {
        bytes: Cursor::new(b"cor".to_vec()),
    });
    let fetcher = fake(vec![r]);
    assert_eq!(obtain(&fetcher, &a, &dir), Err(Failure::HttpError));
    assert_eq!(fs::read(dir.0.join("test.zip.part")).unwrap(), b"cor");
    let mut r = response(206, b"rect");
    r.range = Some("bytes 3-6/7".into());
    r.length = Some(4);
    fetcher.responses.borrow_mut().push_back(r);
    let mut progress = vec![];
    archive(&fetcher, &a, &dir.0, &AtomicBool::new(false), &mut |p| {
        progress.push(p.received_bytes)
    })
    .unwrap();
    assert_eq!(fetcher.calls.borrow()[1].1, 3);
    assert_eq!(progress, [3, 7]);
    assert_eq!(fs::read(dir.0.join("test.zip")).unwrap(), b"correct");
}
#[test]
fn ignored_range_restarts_and_corrupt_prefix_cannot_pass_hash() {
    let dir = Directory::new();
    let a = artifact(b"correct");
    fs::write(dir.0.join("test.zip.part"), b"bad").unwrap();
    let mut r = response(206, b"rect");
    r.range = Some("bytes 3-6/7".into());
    assert_eq!(obtain(&fake(vec![r]), &a, &dir), Err(Failure::HashMismatch));
    fs::write(dir.0.join("test.zip.part"), b"bad").unwrap();
    obtain(&fake(vec![response(200, b"correct")]), &a, &dir).unwrap();
    assert_eq!(fs::read(dir.0.join("test.zip")).unwrap(), b"correct");
}
#[test]
fn cancellation_and_disabled_setup_never_fetch() {
    let dir = Directory::new();
    let fetcher = Fake::default();
    assert_eq!(
        archive(
            &fetcher,
            &artifact(b"x"),
            &dir.0,
            &AtomicBool::new(true),
            &mut |_| {}
        ),
        Err(Failure::Cancelled)
    );
    assert!(fetcher.calls.borrow().is_empty());
    let config = Config {
        auto_download_models: false,
        data_dir: dir.0.clone(),
        ..Default::default()
    };
    let downloads = Downloads::new(config, Arc::new(AtomicBool::new(false)));
    assert!(!downloads.state.lock().unwrap().running);
    let mut setup = serde_json::json!({"usb_inference":"runtime_missing"});
    downloads.apply_status(&mut setup).unwrap();
    assert_eq!(setup["usb_inference"], "runtime_missing");
    assert_eq!(setup["auto_download_models"], false);
    assert!(setup["download"].is_null());
    assert!(setup["download_error"].is_null());
}

#[test]
fn startup_refreshes_old_mapping_with_automatic_download_disabled() {
    use mocap_inference::{
        manifest::ModelManifest,
        postprocess::{SimccOutput, decode_simcc_details},
        preprocess::Affine2D,
    };
    let dir = Directory::new();
    fs::create_dir_all(dir.0.join("models")).unwrap();
    let path = dir.0.join("models/wholebody.json");
    let mut old: serde_json::Value = serde_json::from_slice(include_bytes!(
        "../../../../models/manifests/wholebody.rtmw-dw-l-m.json"
    ))
    .unwrap();
    old.as_object_mut().unwrap().remove("detail_mapping");
    fs::write(&path, serde_json::to_vec(&old).unwrap()).unwrap();
    let config = Config {
        data_dir: dir.0.clone(),
        auto_download_models: false,
        ..Default::default()
    };
    let mut before = crate::usb::asset_signature(&config);
    let mut loaded: ModelManifest = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    assert!(loaded.detail_mapping.is_empty());
    let downloads = Downloads::new(config.clone(), Arc::new(AtomicBool::new(false)));
    assert!(!downloads.state.lock().unwrap().running);
    assert_ne!(before, crate::usb::asset_signature(&config));
    // Same replacement gate as the running USB worker; no GPU needed for metadata decoding.
    let current = crate::usb::asset_signature(&config);
    assert!(
        crate::usb::reload_if_changed(&mut loaded, &mut before, current.clone(), || {
            Ok(serde_json::from_slice(&fs::read(&path).unwrap()).unwrap())
        })
        .unwrap()
    );
    assert!(
        !crate::usb::reload_if_changed(&mut loaded, &mut before, current, || panic!(
            "unchanged assets"
        ))
        .unwrap()
    );
    let manifest: ModelManifest = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    manifest.validate().unwrap();
    let values = vec![0.9; 133 * 4];
    let details = decode_simcc_details(
        SimccOutput {
            x: &values,
            y: &values,
            keypoints: 133,
            x_bins: 4,
            y_bins: 4,
            split_ratio: 2.0,
        },
        &loaded.detail_mapping,
        Affine2D {
            a: 1.0,
            b: 0.0,
            tx: 0.0,
            c: 0.0,
            d: 1.0,
            ty: 0.0,
        },
        0.3,
    )
    .unwrap();
    assert_eq!(details.len(), 51);
    let modified = fs::metadata(&path).unwrap().modified().unwrap();
    assert!(!refresh_manifests(&dir.0).unwrap());
    assert_eq!(modified, fs::metadata(&path).unwrap().modified().unwrap());
    let mut setup = serde_json::json!({"usb_inference":"model_missing"});
    downloads.apply_status(&mut setup).unwrap();
    assert_eq!(setup["hand_model"], "missing");
    assert!(!dir.0.join("models/hand.onnx").exists());
}

fn write16(bytes: &mut [u8], offset: usize, value: u16) {
    bytes[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
}
fn write32(bytes: &mut [u8], offset: usize, value: u32) {
    bytes[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}
fn fixture(name: &str, method: u16, flags: u16, size: Option<u32>, mode: u32) -> Vec<u8> {
    let bytes = b"synthetic model";
    let packed = if method == 0 {
        bytes.to_vec()
    } else {
        miniz_oxide::deflate::compress_to_vec(bytes, 6)
    };
    let mut local = vec![0; 30];
    let mut central = vec![0; 46];
    let mut end = vec![0; 22];
    write32(&mut local, 0, 0x04034b50);
    write16(&mut local, 4, 20);
    write16(&mut local, 6, flags);
    write16(&mut local, 8, method);
    write32(&mut local, 14, zip::crc32(bytes));
    write32(&mut local, 18, packed.len() as u32);
    write32(&mut local, 22, size.unwrap_or(bytes.len() as u32));
    write16(&mut local, 26, name.len() as u16);
    write32(&mut central, 0, 0x02014b50);
    write16(&mut central, 6, 20);
    write16(&mut central, 8, flags);
    write16(&mut central, 10, method);
    write32(&mut central, 16, zip::crc32(bytes));
    write32(&mut central, 20, packed.len() as u32);
    write32(&mut central, 24, size.unwrap_or(bytes.len() as u32));
    write16(&mut central, 28, name.len() as u16);
    write32(&mut central, 38, mode);
    write32(&mut end, 0, 0x06054b50);
    write16(&mut end, 8, 1);
    write16(&mut end, 10, 1);
    write32(&mut end, 12, (46 + name.len()) as u32);
    write32(&mut end, 16, (30 + name.len() + packed.len()) as u32);
    [
        local.as_slice(),
        name.as_bytes(),
        &packed,
        &central,
        name.as_bytes(),
        &end,
    ]
    .concat()
}
#[test]
fn zip_extracts_stored_deflated_and_checks_crc() {
    for method in [0, 8] {
        let mut bytes = fixture("models/test.onnx", method, 0, None, 0);
        let z = zip::Zip::read(&bytes).unwrap();
        assert_eq!(
            z.extract("models/test.onnx", 15).unwrap(),
            b"synthetic model"
        );
        assert!(z.extract("missing", 15).is_err());
        assert!(z.extract("models/test.onnx", 16).is_err());
        bytes[30 + "models/test.onnx".len()] ^= 1;
        assert!(
            zip::Zip::read(&bytes)
                .unwrap()
                .extract("models/test.onnx", 15)
                .is_err()
        );
    }
}
#[test]
fn zip_rejects_paths_encryption_links_bombs_and_headers() {
    for name in ["../x", "/x", "a/../x", "a\\x", "C:/x", "a\0x", "a//x"] {
        assert!(zip::Zip::read(&fixture(name, 0, 0, None, 0)).is_err());
    }
    for (method, flags, size, mode) in [
        (8, 1, None, 0),
        (8, 0, None, 0xa0000000),
        (8, 0, Some(161 * 1024 * 1024), 0),
        (8, 0, Some(1024 * 1024), 0),
        (12, 0, None, 0),
    ] {
        assert!(zip::Zip::read(&fixture("x", method, flags, size, mode)).is_err());
    }
    let bytes = fixture("x", 8, 0, None, 0);
    for (offset, width, value) in [(4, 2, 1), (10, 2, 65535), (16, 4, u32::MAX), (12, 4, 1)] {
        let mut changed = bytes.clone();
        let offset = changed.len() - 22 + offset;
        if width == 2 {
            write16(&mut changed, offset, value as u16);
        } else {
            write32(&mut changed, offset, value);
        }
        assert!(zip::Zip::read(&changed).is_err());
    }
    let mut changed = bytes.clone();
    write16(&mut changed, 6, 1);
    assert!(zip::Zip::read(&changed).is_err());
    for end in 0..bytes.len() {
        assert!(zip::Zip::read(&bytes[..end]).is_err());
    }
}
#[test]
fn installation_checks_both_hashes_and_is_idempotent() {
    let dir = Directory::new();
    let bytes = fixture("model.onnx", 8, 0, None, 0);
    let mut a = artifact(&bytes);
    a.entries.push((
        "model.onnx".into(),
        "models/test.onnx".into(),
        digest(b"synthetic model"),
        15,
    ));
    let fetcher = fake(vec![response(200, &bytes)]);
    install(
        &fetcher,
        &[a.clone()],
        &dir.0,
        &AtomicBool::new(false),
        &mut |_| {},
    )
    .unwrap();
    install(
        &fetcher,
        &[a.clone()],
        &dir.0,
        &AtomicBool::new(false),
        &mut |_| {},
    )
    .unwrap();
    assert_eq!(fetcher.calls.borrow().len(), 1);
    assert_eq!(
        fs::read(dir.0.join("models/test.onnx")).unwrap(),
        b"synthetic model"
    );
    assert!(dir.0.join("models/wholebody.json").is_file());
    fs::write(dir.0.join("models/test.onnx"), b"damaged content").unwrap();
    fs::write(dir.0.join("models/wholebody.json"), b"invalid manifest").unwrap();
    install(
        &fetcher,
        &[a.clone()],
        &dir.0,
        &AtomicBool::new(false),
        &mut |_| {},
    )
    .unwrap();
    assert_eq!(fetcher.calls.borrow().len(), 1);
    assert_eq!(
        fs::read(dir.0.join("models/test.onnx")).unwrap(),
        b"synthetic model"
    );
    assert!(
        serde_json::from_slice::<serde_json::Value>(
            &fs::read(dir.0.join("models/wholebody.json")).unwrap()
        )
        .is_ok()
    );
    a.entries[0].2 = digest(b"wrong");
    assert_eq!(
        install(&fetcher, &[a], &dir.0, &AtomicBool::new(false), &mut |_| {}),
        Err(Failure::HashMismatch)
    );
    assert_eq!(
        fs::read(dir.0.join("models/test.onnx")).unwrap(),
        b"synthetic model"
    );
}
#[test]
fn setup_status_is_payload_free_and_retry_single_flight() {
    let dir = Directory::new();
    let downloads = Downloads::new(
        Config {
            data_dir: dir.0.clone(),
            ..Default::default()
        },
        Arc::new(AtomicBool::new(false)),
    );
    {
        let mut state = downloads.state.lock().unwrap();
        state.running = true;
        state.progress = Some(Progress {
            artifact: "test.zip".into(),
            received_bytes: 3,
            total_bytes: 7,
        });
    }
    assert!(!downloads.start().unwrap());
    assert!(downloads.ensure_available().is_err());
    let mut setup = serde_json::json!({"usb_inference":"runtime_missing"});
    downloads.apply_status(&mut setup).unwrap();
    assert_eq!(setup["usb_inference"], "downloading");
    assert_eq!(setup["download"]["received_bytes"], 3);
    {
        let mut state = downloads.state.lock().unwrap();
        state.running = false;
        state.progress = None;
        state.failure = Some(Failure::HashMismatch);
    }
    downloads.apply_status(&mut setup).unwrap();
    assert_eq!(setup["usb_inference"], "download_failed");
    assert_eq!(setup["download_error"], "hash_mismatch");
    assert!(setup["download"].is_null());
    assert!(downloads.ensure_available().is_err());
    downloads.state.lock().unwrap().failure = None;
    assert!(downloads.ensure_available().is_ok());
}

#[tokio::test]
async fn failed_background_worker_can_retry_and_is_joined_on_shutdown() {
    let dir = Directory::new();
    let stop = Arc::new(AtomicBool::new(false));
    let downloads = Downloads::new(
        Config {
            data_dir: dir.0.clone(),
            ort_dylib: Some("custom.dll".into()),
            model_manifest: Some("custom.json".into()),
            auto_download_models: false,
            ..Default::default()
        },
        stop.clone(),
    );
    for _ in 0..2 {
        assert!(downloads.start().unwrap());
        let deadline = Instant::now() + Duration::from_secs(2);
        while downloads.state.lock().unwrap().running {
            assert!(Instant::now() < deadline);
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let mut setup = serde_json::json!({"usb_inference":"runtime_missing"});
        downloads.apply_status(&mut setup).unwrap();
        assert_eq!(setup["download_error"], "custom_paths");
    }
    downloads.shutdown().await;
    assert!(stop.load(Ordering::Acquire));
    assert!(downloads.worker.lock().unwrap().is_none());
    assert!(downloads.start().is_err());
    let mut recovered = serde_json::json!({"usb_inference":"ready"});
    downloads.apply_status(&mut recovered).unwrap();
    assert_eq!(recovered["usb_inference"], "download_failed");
    assert_eq!(recovered["download_error"], "custom_paths");
}

#[test]
fn optional_hand_download_never_blocks_prepared_body_assets() {
    let dir = Directory::new();
    fs::create_dir_all(dir.0.join("runtime")).unwrap();
    fs::create_dir_all(dir.0.join("models")).unwrap();
    // These placeholders test metadata availability only, never runtime execution.
    for name in [
        "onnxruntime.dll",
        "DirectML.dll",
        "onnxruntime_providers_shared.dll",
    ] {
        fs::write(dir.0.join("runtime").join(name), b"placeholder").unwrap();
    }
    for (name, bytes) in [
        (
            "wholebody",
            include_bytes!("../../../../models/manifests/wholebody.rtmw-dw-l-m.json").as_slice(),
        ),
        (
            "person-detector",
            include_bytes!("../../../../models/manifests/person-detector.yolox-tiny-humanart.json")
                .as_slice(),
        ),
    ] {
        fs::write(dir.0.join("models").join(format!("{name}.json")), bytes).unwrap();
        fs::write(
            dir.0.join("models").join(format!("{name}.onnx")),
            b"placeholder",
        )
        .unwrap();
    }
    let downloads = Downloads::new(
        Config {
            data_dir: dir.0.clone(),
            ..Default::default()
        },
        Arc::new(AtomicBool::new(false)),
    );
    for running in [false, true] {
        let mut state = downloads.state.lock().unwrap();
        state.running = running;
        state.failure = Some(Failure::HashMismatch);
        drop(state);
        assert!(downloads.ensure_available().is_ok());
        let mut setup = serde_json::json!({"usb_inference":"ready"});
        downloads.apply_status(&mut setup).unwrap();
        assert_eq!(setup["usb_inference"], "ready");
        assert_eq!(setup["hand_refine"], "unavailable");
        assert_eq!(
            setup["hand_model"],
            if running {
                "downloading"
            } else {
                "download_failed"
            }
        );
        assert_eq!(setup["download_error"], "hash_mismatch");
    }
    fs::write(dir.0.join("models/hand.onnx"), b"presence only").unwrap();
    let mut setup = serde_json::json!({"usb_inference":"ready"});
    downloads.apply_status(&mut setup).unwrap();
    assert_eq!(setup["hand_model"], "ready");
    assert_eq!(setup["usb_inference"], "ready");
}

#[test]
#[ignore = "requires prepared pinned archives; performs no network access"]
fn install_pinned_archives_offline() {
    struct Local(PathBuf);
    impl Fetcher for Local {
        fn open(&self, url: &str, offset: u64) -> Result<Response> {
            assert_eq!(offset, 0);
            let a = artifacts()?
                .into_iter()
                .find(|a| a.url == url)
                .ok_or(Failure::RedirectRefused)?;
            Ok(Response {
                status: 200,
                length: Some(a.size),
                range: None,
                location: None,
                body: Box::new(File::open(self.0.join(a.file))?),
            })
        }
    }
    let dir = Directory::new();
    let local = Local(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/downloads"));
    let pinned = artifacts().unwrap();
    assert_eq!(pinned.len(), 5);
    install(
        &local,
        &pinned,
        &dir.0,
        &AtomicBool::new(false),
        &mut |_| {},
    )
    .unwrap();
    install(
        &Fake::default(),
        &pinned,
        &dir.0,
        &AtomicBool::new(false),
        &mut |_| {},
    )
    .unwrap();
    assert!(dir.0.join("models/hand.onnx").is_file());
    assert!(dir.0.join("models/hand.json").is_file());
    assert_eq!(
        crate::usb::usb_inference_status(&Config {
            data_dir: dir.0.clone(),
            ..Default::default()
        }),
        "ready"
    );
}
