//! Local driver package installation and cached SteamVR discovery.
use crate::Config;
use serde::Deserialize;
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    fs,
    hash::{BuildHasher, RandomState},
    io,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

const DLL: &str = "driver_tc_mocap.dll";
const DLL_PATH: &str = "bin/win64/driver_tc_mocap.dll";
const MANIFEST: &str = "driver.vrdrivermanifest";
const PROFILE: &str = "resources/input/tc_mocap_tracker_profile.json";
const SETTINGS: &str = "resources/settings/default.vrsettings";
const VRPATHREG: &str = "bin/win64/vrpathreg.exe";
const MANIFEST_TEXT: &str =
    include_str!("../../../../crates/steamvr-driver/package/driver.vrdrivermanifest");
const PROFILE_TEXT: &str = include_str!(
    "../../../../crates/steamvr-driver/package/resources/input/tc_mocap_tracker_profile.json"
);

/// I/O boundary used by the installer and the SteamVR status poller.
pub(super) trait Platform: Send + Sync {
    fn app_exe(&self) -> Option<PathBuf>;
    fn vrpaths_file(&self) -> Option<PathBuf>;
    fn running_pid(&self) -> io::Result<Option<u32>>;
    fn register(&self, executable: &Path, action: Registration, path: &Path) -> io::Result<()>;
    fn read(&self, path: &Path) -> io::Result<Vec<u8>> {
        fs::read(path)
    }
    fn is_file(&self, path: &Path) -> bool {
        path.is_file()
    }
    fn canonicalize(&self, path: &Path) -> io::Result<PathBuf> {
        fs::canonicalize(path)
    }
    fn install(&self, path: &Path, files: &[(&str, &[u8])], running: bool) -> io::Result<()> {
        write_package(path, files, running)
    }
    fn remove(&self, path: &Path) -> io::Result<()> {
        remove_directory(path)
    }
}

pub(crate) struct System;

impl Platform for System {
    fn app_exe(&self) -> Option<PathBuf> {
        std::env::current_exe().ok()
    }
    fn vrpaths_file(&self) -> Option<PathBuf> {
        std::env::var_os("LOCALAPPDATA").map(|p| PathBuf::from(p).join("openvr/openvrpaths.vrpath"))
    }
    fn running_pid(&self) -> io::Result<Option<u32>> {
        vrserver_pid()
    }
    fn register(&self, executable: &Path, action: Registration, path: &Path) -> io::Result<()> {
        let mut command = std::process::Command::new(executable);
        command.args(action.args(path));
        command
            .stdin(std::process::Stdio::null())
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            use windows::Win32::System::Threading::CREATE_NO_WINDOW;
            command.creation_flags(CREATE_NO_WINDOW.0);
        }
        if command.status()?.success() {
            Ok(())
        } else {
            Err(io::Error::other("vrpathreg rejected the operation"))
        }
    }
}

#[cfg(windows)]
fn vrserver_pid() -> io::Result<Option<u32>> {
    use windows::Win32::{
        Foundation::{CloseHandle, ERROR_NO_MORE_FILES},
        System::Diagnostics::ToolHelp::{
            CreateToolhelp32Snapshot, PROCESSENTRY32W, Process32FirstW, Process32NextW,
            TH32CS_SNAPPROCESS,
        },
    };
    // The snapshot handle is local and closed after all enumeration paths.
    unsafe {
        let snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0).map_err(io::Error::other)?;
        let mut entry = PROCESSENTRY32W {
            dwSize: std::mem::size_of::<PROCESSENTRY32W>() as u32,
            ..Default::default()
        };
        let mut step = Process32FirstW(snapshot, &mut entry);
        let result = loop {
            match step {
                Ok(()) => {
                    let end = entry
                        .szExeFile
                        .iter()
                        .position(|&c| c == 0)
                        .unwrap_or(entry.szExeFile.len());
                    if String::from_utf16_lossy(&entry.szExeFile[..end])
                        .eq_ignore_ascii_case("vrserver.exe")
                    {
                        break Ok(Some(entry.th32ProcessID));
                    }
                    step = Process32NextW(snapshot, &mut entry);
                }
                Err(e) if e.code() == ERROR_NO_MORE_FILES.to_hresult() => break Ok(None),
                Err(e) => break Err(io::Error::other(e)),
            }
        };
        let _ = CloseHandle(snapshot);
        result
    }
}

#[cfg(not(windows))]
fn vrserver_pid() -> io::Result<Option<u32>> {
    Ok(None)
}

#[derive(Clone, Copy)]
pub(super) enum Registration {
    Add,
    Remove,
}

impl Registration {
    fn args(self, path: &Path) -> [&std::ffi::OsStr; 2] {
        [
            std::ffi::OsStr::new(match self {
                Self::Add => "adddriver",
                Self::Remove => "removedriver",
            }),
            path.as_os_str(),
        ]
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum InstallError {
    DllMissing,
    Running,
    Vrpathreg,
    Io,
}

impl InstallError {
    pub(crate) fn code(self) -> &'static str {
        match self {
            Self::DllMissing => "dll_missing",
            Self::Running => "steamvr_running",
            Self::Vrpathreg => "vrpathreg_failed",
            Self::Io => "io_error",
        }
    }
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct VrPaths {
    runtime: Vec<PathBuf>,
    external_drivers: Option<Vec<PathBuf>>,
}

impl VrPaths {
    fn load(platform: &dyn Platform) -> Self {
        platform
            .vrpaths_file()
            .and_then(|p| platform.read(&p).ok())
            .and_then(|bytes| serde_json::from_slice(&bytes).ok())
            .unwrap_or_default()
    }

    fn vrpathreg(&self, platform: &dyn Platform) -> Option<PathBuf> {
        self.runtime
            .iter()
            .filter(|p| p.is_absolute())
            .map(|p| p.join(VRPATHREG))
            .find(|p| platform.is_file(p))
    }

    fn registered(&self, platform: &dyn Platform, path: &Path) -> bool {
        let Ok(path) = platform.canonicalize(path) else {
            return false;
        };
        self.external_drivers.iter().flatten().any(|p| {
            p.is_absolute()
                && platform
                    .canonicalize(p)
                    .is_ok_and(|registered| registered == path)
        })
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Status {
    pub found: bool,
    pub installed: bool,
    pub registered: bool,
    pub running: bool,
    pub restart_required: bool,
    pub last_error: Option<&'static str>,
}

#[derive(Default)]
struct Cached {
    status: Status,
    pid: Option<u32>,
    changed_pid: Option<u32>,
    awaiting_driver: bool,
}

pub(crate) struct Package {
    system: Arc<dyn Platform>,
    path: PathBuf,
    settings: String,
    operations: Mutex<()>,
    cached: Mutex<Cached>,
}

impl Package {
    pub(crate) fn new(config: &Config) -> Arc<Self> {
        Self::with_platform(config, Arc::new(System))
    }

    pub(super) fn with_platform(config: &Config, system: Arc<dyn Platform>) -> Arc<Self> {
        Arc::new(Self {
            system,
            path: config.data_dir.join("steamvr").join("tc_mocap"),
            settings: json!({"driver_tc_mocap": {
                "driver_port": config.steamvr_driver_port,
                "app_port": config.steamvr_app_port,
            }})
            .to_string(),
            operations: Mutex::default(),
            cached: Mutex::default(),
        })
    }

    pub(crate) fn refresh(&self) {
        // The status poller never delays a concurrent install or uninstall.
        if let Ok(_guard) = self.operations.try_lock() {
            self.refresh_inner(self.system.running_pid().ok());
        }
    }

    fn refresh_inner(&self, process: Option<Option<u32>>) {
        let paths = VrPaths::load(&*self.system);
        let found = paths.vrpathreg(&*self.system).is_some();
        let registered = paths.registered(&*self.system, &self.path);
        let installed = self
            .bundled_dll()
            .is_ok_and(|source| self.dll_matches(&source))
            && [MANIFEST, PROFILE, SETTINGS]
                .iter()
                .all(|p| self.system.is_file(&self.path.join(p)));
        let mut cached = self.cached.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(pid) = process {
            cached.pid = pid;
            if cached.changed_pid != pid {
                cached.changed_pid = None;
            }
        }
        cached.status.found = found;
        cached.status.installed = installed;
        cached.status.registered = registered;
        cached.status.running = cached.pid.is_some();
    }

    pub(super) fn status(&self, connected: bool) -> Status {
        let mut cached = self.cached.lock().unwrap_or_else(|e| e.into_inner());
        if connected {
            cached.awaiting_driver = false;
        }
        Status {
            restart_required: cached.status.running
                && (cached.changed_pid.is_some() || cached.awaiting_driver),
            ..cached.status
        }
    }

    pub(crate) fn change(&self, install: bool) -> Result<(), InstallError> {
        let _guard = self.operations.lock().map_err(|_| InstallError::Io)?;
        // Recheck for mutations even if the poller's cached process state is recent.
        let process = self.system.running_pid().map_err(|_| InstallError::Io);
        let result = process.and_then(|pid| {
            if install {
                self.install(pid)
            } else {
                self.uninstall(pid)
            }
        });
        self.refresh_inner(process.ok());
        self.cached
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .status
            .last_error = result.as_ref().err().map(|e| e.code());
        result
    }

    fn bundled_dll(&self) -> Result<Vec<u8>, InstallError> {
        let path = self
            .system
            .app_exe()
            .ok_or(InstallError::Io)?
            .with_file_name(DLL);
        self.system.read(&path).map_err(|error| {
            if error.kind() == io::ErrorKind::NotFound {
                InstallError::DllMissing
            } else {
                InstallError::Io
            }
        })
    }

    fn dll_matches(&self, dll: &[u8]) -> bool {
        self.system
            .read(&self.path.join(DLL_PATH))
            .is_ok_and(|installed| Sha256::digest(installed) == Sha256::digest(dll))
    }

    fn install(&self, pid: Option<u32>) -> Result<(), InstallError> {
        let dll = self.bundled_dll()?;
        if pid.is_some() && !self.dll_matches(&dll) {
            return Err(InstallError::Running);
        }
        let paths = VrPaths::load(&*self.system);
        let executable = paths
            .vrpathreg(&*self.system)
            .ok_or(InstallError::Vrpathreg)?;
        let files = [
            (MANIFEST, MANIFEST_TEXT.as_bytes()),
            (PROFILE, PROFILE_TEXT.as_bytes()),
            (SETTINGS, self.settings.as_bytes()),
            (DLL_PATH, dll.as_slice()),
        ];
        let mut changed = files.iter().any(|(name, expected)| {
            self.system.read(&self.path.join(name)).ok().as_deref() != Some(*expected)
        });
        if changed {
            self.system
                .install(&self.path, &files, pid.is_some())
                .map_err(|_| InstallError::Io)?;
        }
        if !paths.registered(&*self.system, &self.path) {
            self.register(&executable, Registration::Add)?;
            changed = true;
        }
        if changed {
            let mut cached = self.cached.lock().unwrap_or_else(|e| e.into_inner());
            cached.changed_pid = pid;
            cached.awaiting_driver = true;
        }
        Ok(())
    }

    fn uninstall(&self, pid: Option<u32>) -> Result<(), InstallError> {
        if pid.is_some() {
            return Err(InstallError::Running);
        }
        let paths = VrPaths::load(&*self.system);
        let executable = paths
            .vrpathreg(&*self.system)
            .ok_or(InstallError::Vrpathreg)?;
        self.register(&executable, Registration::Remove)?;
        self.system
            .remove(&self.path)
            .map_err(|_| InstallError::Io)?;
        let mut cached = self.cached.lock().unwrap_or_else(|e| e.into_inner());
        cached.changed_pid = None;
        cached.awaiting_driver = false;
        Ok(())
    }

    fn register(&self, exe: &Path, action: Registration) -> Result<(), InstallError> {
        let path = std::path::absolute(&self.path).map_err(|_| InstallError::Io)?;
        self.system
            .register(exe, action, &path)
            .map_err(|_| InstallError::Vrpathreg)
    }
}

fn remove_directory(path: &Path) -> io::Result<()> {
    match fs::remove_dir_all(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        result => result,
    }
}

fn write_package(path: &Path, files: &[(&str, &[u8])], running: bool) -> io::Result<()> {
    let parent = path
        .parent()
        .ok_or_else(|| io::Error::other("package parent missing"))?;
    let nonce = RandomState::new().hash_one(path);
    let stage = parent.join(format!("package-{nonce:016x}"));
    fs::create_dir_all(parent)?;
    fs::create_dir(&stage)?;
    let result = (|| {
        for (name, bytes) in files
            .iter()
            .filter(|(name, _)| !running || *name != DLL_PATH)
        {
            let file = stage.join(name);
            if let Some(parent) = file.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::write(file, bytes)?;
        }
        if running {
            // Preserve the loaded DLL. Each ancillary file is replaced by rename.
            for (name, _) in files.iter().filter(|(name, _)| *name != DLL_PATH) {
                let destination = path.join(name);
                if let Some(parent) = destination.parent() {
                    fs::create_dir_all(parent)?;
                }
                fs::rename(stage.join(name), destination)?;
            }
            return Ok(());
        }
        let backup = parent.join(format!("backup-{nonce:016x}"));
        let had_previous = match fs::rename(path, &backup) {
            Ok(()) => true,
            Err(error) if error.kind() == io::ErrorKind::NotFound => false,
            Err(error) => return Err(error),
        };
        if let Err(error) = fs::rename(&stage, path) {
            if had_previous {
                fs::rename(&backup, path)?;
            }
            return Err(error);
        }
        if had_previous {
            remove_directory(&backup)?;
        }
        Ok(())
    })();
    let _ = remove_directory(&stage);
    result
}

#[cfg(test)]
pub(crate) mod test_support {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    pub(crate) struct FakePlatform {
        root: PathBuf,
        pub pid: AtomicU32,
        calls: Mutex<Vec<(PathBuf, [std::ffi::OsString; 2])>>,
    }

    impl FakePlatform {
        pub(crate) fn new(root: &Path) -> Arc<Self> {
            let fake = Arc::new(Self {
                root: root.to_owned(),
                pid: AtomicU32::new(0),
                calls: Mutex::default(),
            });
            fs::create_dir_all(fake.runtime().join("bin/win64")).unwrap();
            fs::write(fake.runtime().join(VRPATHREG), []).unwrap();
            fake.write_paths(None);
            fake
        }

        fn runtime(&self) -> PathBuf {
            self.root.join("runtime")
        }

        fn write_paths(&self, registered: Option<PathBuf>) {
            fs::write(
                self.vrpaths_file().unwrap(),
                json!({
                    "runtime": [self.root.join("missing"), self.runtime()],
                    "external_drivers": registered.into_iter().collect::<Vec<_>>(),
                })
                .to_string(),
            )
            .unwrap();
        }

        pub(crate) fn write_dll(&self, bytes: &[u8]) {
            fs::write(self.root.join(DLL), bytes).unwrap();
        }

        pub(crate) fn package(self: &Arc<Self>, config: &Config) -> Arc<Package> {
            Package::with_platform(config, self.clone())
        }
    }

    impl Platform for FakePlatform {
        fn app_exe(&self) -> Option<PathBuf> {
            Some(self.root.join("desktop.exe"))
        }
        fn vrpaths_file(&self) -> Option<PathBuf> {
            Some(self.root.join("openvrpaths.vrpath"))
        }
        fn running_pid(&self) -> io::Result<Option<u32>> {
            let pid = self.pid.load(Ordering::Relaxed);
            Ok((pid != 0).then_some(pid))
        }
        fn register(&self, exe: &Path, action: Registration, path: &Path) -> io::Result<()> {
            assert!(path.exists());
            self.calls.lock().unwrap().push((
                exe.to_owned(),
                action.args(path).map(std::ffi::OsStr::to_owned),
            ));
            // SteamVR may record another spelling of the same directory.
            self.write_paths(matches!(action, Registration::Add).then(|| path.join(".")));
            Ok(())
        }
    }

    #[test]
    fn install_replaces_whole_package_and_registers_with_fixed_args() {
        let directory = crate::tests::Directory::new();
        let fake = FakePlatform::new(&directory.0);
        let config = Config {
            data_dir: directory.0.join("app data"),
            steamvr_driver_port: 40001,
            steamvr_app_port: 40002,
            ..Default::default()
        };
        let package = fake.package(&config);
        package.refresh();
        assert!(package.status(false).found);
        assert_eq!(package.change(true).unwrap_err().code(), "dll_missing");

        fake.write_dll(b"first");
        fake.pid.store(7, Ordering::Relaxed);
        assert_eq!(package.change(true).unwrap_err().code(), "steamvr_running");
        assert!(!package.path.exists());
        fake.pid.store(0, Ordering::Relaxed);
        package.change(true).unwrap();
        let status = package.status(false);
        assert!(status.installed && status.registered && !status.restart_required);
        assert_eq!(fs::read(package.path.join(DLL_PATH)).unwrap(), b"first");
        let settings: serde_json::Value =
            serde_json::from_slice(&fs::read(package.path.join(SETTINGS)).unwrap()).unwrap();
        assert_eq!(
            settings,
            json!({"driver_tc_mocap":{"driver_port":40001,"app_port":40002}})
        );
        assert_eq!(
            fs::read(package.path.join(MANIFEST)).unwrap(),
            MANIFEST_TEXT.as_bytes()
        );
        assert_eq!(
            fs::read(package.path.join(PROFILE)).unwrap(),
            PROFILE_TEXT.as_bytes()
        );
        assert_eq!(
            fake.calls.lock().unwrap().as_slice(),
            &[(
                fake.runtime().join(VRPATHREG),
                ["adddriver".into(), package.path.as_os_str().into()],
            )]
        );

        // A failure while staging never removes or partially replaces the original.
        assert!(
            write_package(
                &package.path,
                &[("x", b"file"), ("x/child", b"invalid")],
                false
            )
            .is_err()
        );
        assert_eq!(fs::read(package.path.join(DLL_PATH)).unwrap(), b"first");
        assert_eq!(
            fs::read_dir(package.path.parent().unwrap())
                .unwrap()
                .count(),
            1
        );
        fake.pid.store(8, Ordering::Relaxed);
        package.refresh();
        assert!(package.status(false).restart_required);
        assert!(!package.status(true).restart_required);
        assert_eq!(package.change(false).unwrap_err().code(), "steamvr_running");
        fake.write_dll(b"second");
        assert_eq!(package.change(true).unwrap_err().code(), "steamvr_running");
        assert_eq!(fs::read(package.path.join(DLL_PATH)).unwrap(), b"first");
        fake.pid.store(0, Ordering::Relaxed);
        package.change(true).unwrap();
        assert_eq!(fs::read(package.path.join(DLL_PATH)).unwrap(), b"second");
        package.change(false).unwrap();
        assert!(!package.path.exists());
        let status = package.status(false);
        assert!(!status.installed && !status.registered && status.last_error.is_none());
        assert_eq!(
            fake.calls.lock().unwrap().last().unwrap().1[0],
            "removedriver"
        );

        let vrpath = fake.vrpaths_file().unwrap();
        fs::write(&vrpath, b"{invalid").unwrap();
        package.refresh();
        assert!(!package.status(false).found);
        fs::remove_file(vrpath).unwrap();
        package.refresh();
        assert!(!package.status(false).found);
    }
}
