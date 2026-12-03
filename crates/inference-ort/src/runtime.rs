//! Explicit dynamic runtime initialization and observed execution providers.

use mocap_inference::{
    InferenceError,
    manifest::{ModelManifest, OutputSpec},
};
use ort::{
    ep,
    session::{Session, SessionOutputs},
    value::{TensorElementType, TensorRef},
};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeSet,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

/// Pinned runtime release and C API baseline.
pub const RUNTIME_VERSION: &str = "1.24.2";

/// Ordered session EP preferences; TensorRT is an opt-in FP16 experiment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Provider {
    Cuda,
    TensorRtFp16,
    DirectMl,
    Cpu,
}
impl Provider {
    fn dispatch(self) -> ep::ExecutionProviderDispatch {
        match self {
            Self::Cuda => ep::CUDA::default().build(),
            Self::TensorRtFp16 => ep::TensorRT::default().with_fp16(true).build(),
            Self::DirectMl => ep::DirectML::default().build(),
            Self::Cpu => ep::CPU::default().build(),
        }
    }
}

/// Local-only runtime configuration; no implicit library search or download.
#[derive(Debug, Clone)]
pub struct RuntimeConfig {
    pub dylib: Option<PathBuf>,
    pub providers: Vec<Provider>,
    /// Reject a graph executed only on CPU; mixed graphs are reported explicitly.
    pub forbid_cpu_fallback: bool,
}
impl Default for RuntimeConfig {
    fn default() -> Self {
        Self {
            dylib: None,
            providers: vec![Provider::DirectMl, Provider::Cpu],
            forbid_cpu_fallback: true,
        }
    }
}

pub(crate) fn error(message: &str) -> InferenceError {
    InferenceError::Runtime(message.into())
}
pub(crate) fn ort_result<T, E>(value: Result<T, E>, operation: &str) -> Result<T, InferenceError> {
    value.map_err(|_| error(operation))
}

/// Load once before any other ort use, disable telemetry and suppress raw runtime logs.
pub fn initialize(config: &RuntimeConfig) -> Result<(), InferenceError> {
    static INITIALIZED: Mutex<Option<PathBuf>> = Mutex::new(None);
    let path = config
        .dylib
        .clone()
        .or_else(|| std::env::var_os("MOCAP_ORT_DYLIB").map(PathBuf::from))
        .ok_or_else(|| error("set a runtime DLL path or MOCAP_ORT_DYLIB"))?;
    let path = path
        .canonicalize()
        .map_err(|_| error("runtime library does not exist"))?;
    let mut loaded = INITIALIZED
        .lock()
        .map_err(|_| error("runtime initialization lock failed"))?;
    if let Some(existing) = loaded.as_ref() {
        return if existing == &path {
            Ok(())
        } else {
            Err(error("runtime already initialized with another library"))
        };
    }
    crate::dylib::validate(&path, RUNTIME_VERSION)?;
    let environment = ort_result(
        ort::init_from(&path),
        "cannot load the pinned runtime library",
    )?;
    if !environment
        .with_telemetry(false)
        .with_logger(Arc::new(|_, _, _, _, _| {}))
        .commit()
    {
        return Err(error(
            "ort was initialized elsewhere; privacy configuration cannot be verified",
        ));
    }
    *loaded = Some(path);
    Ok(())
}

/// Check simple numeric version comparisons against the pinned runtime.
pub fn check_runtime_requirement(requirement: &str) -> Result<(), InferenceError> {
    let clauses = requirement
        .strip_prefix("ONNX Runtime ")
        .ok_or_else(|| error("unsupported runtime requirement syntax"))?;
    for clause in clauses.split(',') {
        let clause = clause.trim();
        let (operator, version) = [">=", "<=", ">", "<", "="]
            .iter()
            .find_map(|op| clause.strip_prefix(op).map(|v| (*op, v)))
            .ok_or_else(|| error("unsupported runtime version comparison"))?;
        let parts: Vec<u32> = version
            .split('.')
            .map(str::parse)
            .collect::<Result<_, _>>()
            .map_err(|_| error("invalid runtime version"))?;
        let requested: [u32; 3] = parts
            .try_into()
            .map_err(|_| error("runtime version must have three components"))?;
        let actual = [1, 24, 2];
        let matches = match operator {
            ">=" => actual >= requested,
            "<=" => actual <= requested,
            ">" => actual > requested,
            "<" => actual < requested,
            "=" => actual == requested,
            _ => false,
        };
        if !matches {
            return Err(error("model requires a different runtime version"));
        }
    }
    Ok(())
}

/// Extract EPs from synthetic-run kernel events; no EP evidence is an error.
pub fn providers_from_profile(
    json: &str,
    forbid_cpu_fallback: bool,
) -> Result<String, InferenceError> {
    let events: serde_json::Value =
        serde_json::from_str(json).map_err(|_| error("invalid runtime profile"))?;
    let events = events
        .as_array()
        .ok_or_else(|| error("runtime profile is not an event array"))?;
    let providers: BTreeSet<_> = events
        .iter()
        .filter(|event| event["cat"] == "Node")
        .filter_map(|event| event["args"]["provider"].as_str())
        .filter(|name| !name.is_empty())
        .collect();
    if providers.is_empty() {
        return Err(error("runtime supplied no kernel EP evidence"));
    }
    if providers.iter().any(|name| {
        ![
            "CPUExecutionProvider",
            "CUDAExecutionProvider",
            "TensorrtExecutionProvider",
            "DmlExecutionProvider",
        ]
        .contains(name)
    }) {
        return Err(error("runtime used an unconfigured EP"));
    }
    if forbid_cpu_fallback && providers.iter().all(|name| *name == "CPUExecutionProvider") {
        return Err(error("CPU-only fallback rejected"));
    }
    Ok(providers.into_iter().collect::<Vec<_>>().join("+"))
}

struct ProbeDirectory(PathBuf);
impl ProbeDirectory {
    fn new() -> Result<Self, InferenceError> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let dir = std::env::temp_dir().join(format!(
            "mocap-ep-probe-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir(&dir)
            .map_err(|_| error("cannot create temporary EP probe directory"))?;
        Ok(Self(
            dir.canonicalize()
                .map_err(|_| error("cannot resolve probe directory"))?,
        ))
    }
    fn read(&self, path: &Path) -> Result<String, InferenceError> {
        let path = path
            .canonicalize()
            .map_err(|_| error("EP profile is missing"))?;
        if path.parent() != Some(self.0.as_path()) {
            return Err(error("unexpected EP profile location"));
        }
        std::fs::read_to_string(path).map_err(|_| error("cannot read EP profile"))
    }
}

fn validate_outputs(
    outputs: &SessionOutputs<'_>,
    names: &[String],
    manifest: &ModelManifest,
) -> Result<(), InferenceError> {
    let expected = if matches!(manifest.output, OutputSpec::Heatmap) {
        1
    } else {
        2
    };
    if names.len() != expected || (expected == 2 && names[0] == names[1]) {
        return Err(error("output count disagrees with manifest"));
    }
    let tensor = |index: usize, ty: TensorElementType| -> Result<Vec<i64>, InferenceError> {
        let value = outputs
            .get(&names[index])
            .ok_or_else(|| error("warmup output missing"))?;
        if value.dtype().tensor_type() != Some(ty) {
            return Err(error("output dtype disagrees with manifest"));
        }
        Ok(value
            .dtype()
            .tensor_shape()
            .ok_or_else(|| error("output is not a tensor"))?
            .to_vec())
    };
    let first = tensor(0, TensorElementType::Float32)?;
    let count = manifest.keypoint_count as i64;
    let valid = match manifest.output {
        OutputSpec::Simcc { split_ratio } => {
            let second = tensor(1, TensorElementType::Float32)?;
            first
                == [
                    1,
                    count,
                    (manifest.input.shape[3] as f32 * split_ratio).round() as i64,
                ]
                && second
                    == [
                        1,
                        count,
                        (manifest.input.shape[2] as f32 * split_ratio).round() as i64,
                    ]
        }
        OutputSpec::Heatmap => {
            first.len() == 4 && first[0] == 1 && first[1] == count && first[2] > 0 && first[3] > 0
        }
        OutputSpec::DetectorDetsLabels => {
            let second = tensor(1, TensorElementType::Int64)?;
            first.len() == 3
                && first[0] == 1
                && first[1] >= 0
                && first[2] == 5
                && second == [1, first[1]]
        }
    };
    if !valid {
        return Err(error("output shape disagrees with manifest"));
    }
    Ok(())
}
impl Drop for ProbeDirectory {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// One verified graph and reusable host input buffer.
pub struct ModelSession {
    pub(crate) session: Session,
    pub(crate) manifest: ModelManifest,
    pub(crate) buffer: Vec<f32>,
    pub(crate) batch_buffer: Vec<f32>,
    pub(crate) dynamic_batch: bool,
    pub(crate) output_names: Vec<String>,
    pub execution_provider: String,
    /// Session construction plus first synthetic run, including compilation.
    pub first_run_time: Duration,
}

fn input_shape_matches(shape: &[i64], expected: [usize; 4]) -> bool {
    shape.len() == 4
        && shape
            .iter()
            .enumerate()
            .zip(expected)
            .all(|((axis, &got), want)| (axis == 0 && got == -1) || got == want as i64)
}

impl ModelSession {
    /// Load a single-file ONNX graph, warm it up and observe actual kernel EPs.
    pub fn load(
        config: &RuntimeConfig,
        manifest_path: &Path,
        weights_dir: &Path,
        output_names: Vec<String>,
    ) -> Result<Self, InferenceError> {
        if config.providers.is_empty() {
            return Err(error("EP preference list is empty"));
        }
        if config
            .providers
            .iter()
            .enumerate()
            .any(|(i, p)| config.providers[..i].contains(p))
        {
            return Err(error("duplicate EP preference"));
        }
        let manifest = ModelManifest::load(manifest_path, weights_dir)?;
        check_runtime_requirement(&manifest.required_runtime)?;
        initialize(config)?;
        // Rehash the exact bytes passed to ORT to avoid a hash/load file race.
        let bytes = std::fs::read(weights_dir.join(&manifest.weights))
            .map_err(|_| error("cannot read verified model"))?;
        manifest.verify_reader(bytes.as_slice())?;
        let started = Instant::now();
        let profile = ProbeDirectory::new()?;
        let builder = ort_result(Session::builder(), "cannot create session builder")?;
        let builder = ort_result(
            builder.with_no_environment_execution_providers(),
            "cannot isolate session EPs",
        )?;
        let builder = ort_result(
            builder.with_execution_providers(
                config
                    .providers
                    .iter()
                    .map(|p| p.dispatch())
                    .collect::<Vec<_>>(),
            ),
            "cannot register session EPs",
        )?;
        // DirectML requires sequential execution and disabled memory patterns.
        let builder = ort_result(
            builder.with_parallel_execution(false),
            "cannot set sequential execution",
        )?;
        let builder = ort_result(
            builder.with_memory_pattern(!config.providers.contains(&Provider::DirectMl)),
            "cannot set memory pattern",
        )?;
        let mut builder = ort_result(
            builder.with_profiling(profile.0.join("synthetic")),
            "cannot enable synthetic EP probe",
        )?;
        let mut session = ort_result(
            builder.commit_from_memory(&bytes),
            "cannot create model session",
        )?;
        let inputs = session.inputs();
        if inputs.len() != 1
            || inputs[0].name() != manifest.input.name
            || inputs[0].dtype().tensor_type() != Some(TensorElementType::Float32)
            || !inputs[0]
                .dtype()
                .tensor_shape()
                .is_some_and(|shape| input_shape_matches(shape, manifest.input.shape))
        {
            return Err(error("model input disagrees with manifest"));
        }
        let dynamic_batch = inputs[0]
            .dtype()
            .tensor_shape()
            .is_some_and(|shape| shape[0] == -1);
        let output_names = if output_names.is_empty() {
            session
                .outputs()
                .iter()
                .map(|output| output.name().to_owned())
                .collect()
        } else {
            output_names
        };
        if output_names.is_empty()
            || output_names.iter().any(|name| {
                name.is_empty() || !session.outputs().iter().any(|out| out.name() == name)
            })
        {
            return Err(error("configured outputs are missing"));
        }
        let buffer = vec![0.0; manifest.input.shape.iter().product()];
        let input = ort_result(
            TensorRef::from_array_view((manifest.input.shape, buffer.as_slice())),
            "cannot create warmup input",
        )?;
        let outputs = ort_result(
            session.run(ort::inputs![manifest.input.name.as_str()=>input]),
            "synthetic warmup failed",
        )?;
        validate_outputs(&outputs, &output_names, &manifest)?;
        drop(outputs);
        let first_run_time = started.elapsed();
        let path = ort_result(session.end_profiling(), "cannot end EP probe")?;
        let execution_provider =
            providers_from_profile(&profile.read(Path::new(&path))?, config.forbid_cpu_fallback)?;
        // Also verify that observed EPs came from the configured preference list.
        for observed in execution_provider.split('+') {
            let configured = match observed {
                "CPUExecutionProvider" => Provider::Cpu,
                "CUDAExecutionProvider" => Provider::Cuda,
                "TensorrtExecutionProvider" => Provider::TensorRtFp16,
                "DmlExecutionProvider" => Provider::DirectMl,
                _ => return Err(error("unknown EP")),
            };
            if configured != Provider::Cpu && !config.providers.contains(&configured) {
                return Err(error("unexpected runtime EP"));
            }
        }
        Ok(Self {
            session,
            manifest,
            buffer,
            batch_buffer: Vec::new(),
            dynamic_batch,
            output_names,
            execution_provider,
            first_run_time,
        })
    }
    /// Read the validated model metadata.
    pub fn manifest(&self) -> &ModelManifest {
        &self.manifest
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn input_metadata_validates_real_hand_shape_and_batch_axis() {
        assert!(input_shape_matches(&[-1, 3, 256, 256], [1, 3, 256, 256]));
        assert!(input_shape_matches(&[1, 3, 256, 256], [1, 3, 256, 256]));
        assert!(!input_shape_matches(&[-1, 3, 256, 256], [1, 3, 256, 192]));
        assert!(!input_shape_matches(&[-1, 3, -1, 256], [1, 3, 256, 256]));
        assert!(!input_shape_matches(&[2, 3, 256, 256], [1, 3, 256, 256]));
    }
    #[test]
    fn reports_actual_providers_and_rejects_silent_cpu() {
        let cpu = r#"[{"cat":"Node","args":{"provider":"CPUExecutionProvider"}}]"#;
        assert!(providers_from_profile(cpu, true).is_err());
        assert_eq!(
            providers_from_profile(cpu, false).expect("CPU"),
            "CPUExecutionProvider"
        );
        let mixed = r#"[{"cat":"Node","args":{"provider":"CUDAExecutionProvider"}},{"cat":"Node","args":{"provider":"CPUExecutionProvider"}}]"#;
        assert_eq!(
            providers_from_profile(mixed, true).expect("mixed"),
            "CPUExecutionProvider+CUDAExecutionProvider"
        );
        assert!(providers_from_profile("[]", false).is_err());
        assert!(providers_from_profile("bad", false).is_err());
        assert!(
            providers_from_profile(
                r#"[{"cat":"Node","args":{"provider":"RemoteExecutionProvider"}}]"#,
                false
            )
            .is_err()
        );
    }
    #[test]
    fn validates_runtime_requirements() {
        assert!(check_runtime_requirement("ONNX Runtime >=1.24.2,<1.25.0").is_ok());
        assert!(check_runtime_requirement("ONNX Runtime =1.24.2").is_ok());
        assert!(check_runtime_requirement("ONNX Runtime >=1.25.0").is_err());
        assert!(check_runtime_requirement("ONNX Runtime <1.24.2").is_err());
        assert!(check_runtime_requirement("other").is_err());
    }
}
