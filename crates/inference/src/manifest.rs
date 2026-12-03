//! Local model metadata and streaming weight verification.

use crate::InferenceError;
use mocap_core::{DetailPoint, Joint};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{collections::HashSet, fs::File, io::Read, path::Path};

/// Bundled JSON Schema; loading it never requires a network request.
pub const MODEL_MANIFEST_SCHEMA: &str = include_str!("../../../models/manifest.schema.json");

/// Channel order after conversion to RGB pixels.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum ColorOrder {
    RGB,
    BGR,
}

/// Geometry before normalization. Existing manifests retain top-down affine crops.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ResizeMode {
    #[default]
    RoiAffine,
    Letterbox,
}

/// Placement of the resized image inside the padded tensor.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PadAnchor {
    #[default]
    Center,
    TopLeft,
}

fn one() -> usize {
    1
}

/// Float32 input; normalization is `(pixel_0_to_255 - mean) / std`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputSpec {
    pub name: String,
    pub shape: [usize; 4],
    pub color_order: ColorOrder,
    pub mean: [f32; 3],
    pub std: [f32; 3],
    #[serde(default)]
    pub resize_mode: ResizeMode,
    #[serde(default)]
    pub pad_anchor: PadAnchor,
    /// Values in 0..255, in the specified channel order, before normalization.
    #[serde(default)]
    pub pad_value: [f32; 3],
    #[serde(default)]
    pub pad_to_square: bool,
    /// Static tensor dimensions must already include divisor padding.
    #[serde(default = "one")]
    pub size_divisor: usize,
}

impl InputSpec {
    /// Validate batch-one NCHW and finite normalization.
    pub fn validate(&self) -> Result<(), InferenceError> {
        let [n, c, h, w] = self.shape;
        if self.name.trim().is_empty()
            || n != 1
            || c != 3
            || h == 0
            || w == 0
            || h > 8192
            || w > 8192
            || self.size_divisor == 0
            || !h.is_multiple_of(self.size_divisor)
            || !w.is_multiple_of(self.size_divisor)
            || (self.pad_to_square && h != w)
            || self
                .pad_value
                .iter()
                .any(|v| !v.is_finite() || !(0.0..=255.0).contains(v))
            || self.mean.iter().any(|v| !v.is_finite())
            || self.std.iter().any(|v| !v.is_finite() || *v <= 0.0)
            || (0..3).any(|c| {
                !((0.0 - self.mean[c]) / self.std[c]).is_finite()
                    || !((255.0 - self.mean[c]) / self.std[c]).is_finite()
            })
        {
            return Err(invalid("invalid input specification"));
        }
        Ok(())
    }
}

/// Output tensor semantics; names are supplied by the runtime configuration.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum OutputSpec {
    Simcc { split_ratio: f32 },
    Heatmap,
    DetectorDetsLabels,
}

/// Explicit weight redistribution status, independent of the code license.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Redistribution {
    Allowed,
    NotAllowed,
    Unverified,
}

/// One model index mapped to a stable numeric semantic joint ID.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointMapping {
    pub model_index: usize,
    pub joint_id: u16,
}

/// One model index mapped to a stable detail point ID.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DetailMapping {
    pub model_index: usize,
    pub detail_id: u8,
}

/// Versioned local manifest; templates with unpinned hashes cannot be loaded.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelManifest {
    pub model_id: String,
    pub revision: String,
    pub provider: String,
    pub weights: String,
    pub sha256: String,
    pub input: InputSpec,
    pub output: OutputSpec,
    pub keypoint_count: usize,
    pub joint_mapping: Vec<JointMapping>,
    #[serde(default)]
    pub detail_mapping: Vec<DetailMapping>,
    pub weights_license: String,
    pub training_data_terms: String,
    pub redistribution: Redistribution,
    pub required_runtime: String,
}

pub(crate) fn invalid(message: &str) -> InferenceError {
    InferenceError::Manifest(message.into())
}

impl ModelManifest {
    /// Validate metadata and mapping without opening weights.
    pub fn validate(&self) -> Result<(), InferenceError> {
        self.input.validate()?;
        if [
            &self.model_id,
            &self.revision,
            &self.provider,
            &self.weights_license,
            &self.training_data_terms,
            &self.required_runtime,
        ]
        .iter()
        .any(|s| s.trim().is_empty())
        {
            return Err(invalid("required metadata is empty"));
        }
        if self.weights.is_empty()
            || self.weights == "."
            || self.weights == ".."
            || self.weights.contains(['/', '\\', ':'])
            || self.sha256.len() != 64
            || !self.sha256.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err(invalid("weights must be a file name with a pinned SHA-256"));
        }
        let detector = matches!(self.output, OutputSpec::DetectorDetsLabels);
        if (detector
            && (self.keypoint_count != 0
                || !self.joint_mapping.is_empty()
                || !self.detail_mapping.is_empty()))
            || (!detector
                && (self.keypoint_count == 0
                    || self.keypoint_count > 1024
                    || (self.joint_mapping.is_empty() && self.detail_mapping.is_empty())))
        {
            return Err(invalid("invalid keypoint count or mapping"));
        }
        if let OutputSpec::Simcc { split_ratio } = self.output
            && (!split_ratio.is_finite() || split_ratio <= 0.0 || split_ratio > 16.0)
        {
            return Err(invalid("invalid SimCC split ratio"));
        }
        let mut indices = HashSet::new();
        let mut joints = HashSet::new();
        for entry in &self.joint_mapping {
            if entry.model_index >= self.keypoint_count
                || Joint::from_u16(entry.joint_id).is_none()
                || !indices.insert(entry.model_index)
                || !joints.insert(entry.joint_id)
            {
                return Err(invalid("invalid or duplicate joint mapping"));
            }
        }
        indices.clear();
        let mut details = HashSet::new();
        for entry in &self.detail_mapping {
            if entry.model_index >= self.keypoint_count
                || DetailPoint::try_from(entry.detail_id).is_err()
                || !indices.insert(entry.model_index)
                || !details.insert(entry.detail_id)
            {
                return Err(invalid("invalid or duplicate detail mapping"));
            }
        }
        Ok(())
    }

    /// Read metadata and verify weights using a fixed-size hash buffer.
    pub fn load(manifest_path: &Path, weights_dir: &Path) -> Result<Self, InferenceError> {
        let file = File::open(manifest_path).map_err(|_| invalid("cannot open manifest"))?;
        let manifest: Self = serde_json::from_reader(file.take(1024 * 1024))
            .map_err(|_| invalid("invalid manifest JSON"))?;
        manifest.validate()?;
        let file = File::open(weights_dir.join(&manifest.weights))
            .map_err(|_| invalid("cannot open weights"))?;
        manifest.verify_reader(file)?;
        Ok(manifest)
    }

    /// Hash bytes incrementally; no model or image data is logged.
    pub fn verify_reader(&self, mut reader: impl Read) -> Result<(), InferenceError> {
        self.validate()?;
        let mut hash = Sha256::new();
        let mut buffer = [0_u8; 64 * 1024];
        loop {
            let count = reader
                .read(&mut buffer)
                .map_err(|_| invalid("cannot read weights"))?;
            if count == 0 {
                break;
            }
            hash.update(&buffer[..count]);
        }
        if hex::encode(hash.finalize()).eq_ignore_ascii_case(&self.sha256) {
            Ok(())
        } else {
            Err(InferenceError::HashMismatch)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn manifest() -> ModelManifest {
        ModelManifest {
            model_id: "pose-test".into(),
            revision: "1".into(),
            provider: "local".into(),
            weights: "pose.onnx".into(),
            sha256: hex::encode(Sha256::digest(b"abc")),
            input: InputSpec {
                name: "input".into(),
                shape: [1, 3, 2, 2],
                color_order: ColorOrder::RGB,
                mean: [0.0; 3],
                std: [1.0; 3],
                resize_mode: ResizeMode::default(),
                pad_anchor: PadAnchor::default(),
                pad_value: [0.0; 3],
                pad_to_square: false,
                size_divisor: 1,
            },
            output: OutputSpec::Simcc { split_ratio: 2.0 },
            keypoint_count: 23,
            joint_mapping: crate::joint_maps::wholebody_body_feet(),
            detail_mapping: Vec::new(),
            weights_license: "unverified".into(),
            training_data_terms: "unverified".into(),
            redistribution: Redistribution::Unverified,
            required_runtime: "ONNX Runtime >=1.24.2,<1.25.0".into(),
        }
    }
    #[test]
    fn streaming_hash_and_mapping_validation() {
        let mut m = manifest();
        assert!(m.verify_reader(&b"abc"[..]).is_ok());
        assert!(matches!(
            m.verify_reader(&b"abd"[..]),
            Err(InferenceError::HashMismatch)
        ));
        m.joint_mapping[0].joint_id = 99;
        assert!(m.validate().is_err());
        m.joint_mapping = crate::joint_maps::wholebody_body_feet();
        m.joint_mapping[1].model_index = 0;
        assert!(m.validate().is_err());
        m.joint_mapping = crate::joint_maps::wholebody_body_feet();
        m.joint_mapping[1].joint_id = 0;
        assert!(m.validate().is_err());
    }
    #[test]
    fn rejects_templates_traversal_and_bad_normalization() {
        let mut m = manifest();
        m.weights = "../pose.onnx".into();
        assert!(m.validate().is_err());
        m.weights = "pose.onnx".into();
        m.sha256 = "TO_BE_PINNED".into();
        assert!(m.validate().is_err());
        m.sha256 = hex::encode(Sha256::digest(b"abc"));
        m.input.std[0] = 0.0;
        assert!(m.validate().is_err());
        m.input.std[0] = f32::MIN_POSITIVE / 100.0;
        assert!(m.validate().is_err());
    }
    #[test]
    fn loader_checks_the_local_file() {
        let path = std::env::temp_dir().join(format!("mocap-manifest-test-{}", std::process::id()));
        std::fs::create_dir(&path).expect("fresh test directory");
        let m = manifest();
        std::fs::write(
            path.join("manifest.json"),
            serde_json::to_vec(&m).expect("JSON"),
        )
        .expect("manifest");
        std::fs::write(path.join("pose.onnx"), b"abc").expect("weights");
        assert!(ModelManifest::load(&path.join("manifest.json"), &path).is_ok());
        std::fs::write(path.join("pose.onnx"), b"bad").expect("weights");
        assert!(matches!(
            ModelManifest::load(&path.join("manifest.json"), &path),
            Err(InferenceError::HashMismatch)
        ));
        std::fs::remove_dir_all(path).expect("cleanup");
    }

    #[test]
    fn bundled_templates_require_pinning_and_have_valid_metadata() {
        let schema: serde_json::Value =
            serde_json::from_str(MODEL_MANIFEST_SCHEMA).expect("schema JSON");
        assert_eq!(schema["type"], "object");
        for template in [
            include_str!("../../../models/manifests/wholebody.template.json"),
            include_str!("../../../models/manifests/person-detector.template.json"),
        ] {
            let mut m: ModelManifest = serde_json::from_str(template).expect("template metadata");
            assert_eq!(m.redistribution, Redistribution::Unverified);
            assert!(m.validate().is_err());
            m.sha256 = hex::encode(Sha256::digest(b"abc"));
            assert!(m.validate().is_ok());
        }
    }
    #[test]
    fn pinned_manifests_and_backwards_compatible_geometry() {
        for json in [
            include_str!("../../../models/manifests/person-detector.yolox-tiny-humanart.json"),
            include_str!("../../../models/manifests/wholebody.rtmw-dw-l-m.json"),
            include_str!("../../../models/manifests/hand.rtmpose-m-hand5.json"),
        ] {
            let m: ModelManifest = serde_json::from_str(json).expect("pinned manifest");
            assert!(m.validate().is_ok());
            assert_eq!(m.redistribution, Redistribution::Unverified);
        }
        let mut input: InputSpec = serde_json::from_str(r#"{"name":"input","shape":[1,3,256,192],"color_order":"RGB","mean":[0,0,0],"std":[1,1,1]}"#).expect("old input");
        assert_eq!(input.resize_mode, ResizeMode::RoiAffine);
        assert_eq!(input.pad_anchor, PadAnchor::Center);
        assert_eq!(input.size_divisor, 1);
        input.size_divisor = 0;
        assert!(input.validate().is_err());
        input.size_divisor = 31;
        assert!(input.validate().is_err());
        input.size_divisor = 1;
        input.pad_to_square = true;
        assert!(input.validate().is_err());
        input.pad_to_square = false;
        input.pad_value[0] = f32::NAN;
        assert!(input.validate().is_err());
    }
    #[test]
    fn detail_mapping_is_optional_bounded_and_unique() {
        let old = manifest();
        let mut value = serde_json::to_value(&old).unwrap();
        value.as_object_mut().unwrap().remove("detail_mapping");
        let parsed: ModelManifest = serde_json::from_value(value).unwrap();
        assert!(parsed.detail_mapping.is_empty());
        assert!(parsed.validate().is_ok());
        let mut whole: ModelManifest = serde_json::from_str(include_str!(
            "../../../models/manifests/wholebody.rtmw-dw-l-m.json"
        ))
        .unwrap();
        let map = crate::joint_maps::wholebody_details();
        assert_eq!(
            whole
                .detail_mapping
                .iter()
                .map(|m| (m.model_index, m.detail_id))
                .collect::<Vec<_>>(),
            map.iter()
                .map(|m| (m.model_index, m.detail_id))
                .collect::<Vec<_>>()
        );
        assert_eq!(map.len(), 51);
        assert_eq!((map[0].model_index, map[20].model_index), (91, 111));
        assert_eq!((map[21].model_index, map[41].model_index), (112, 132));
        assert_eq!(
            map[42..].iter().map(|m| m.model_index).collect::<Vec<_>>(),
            [65, 68, 62, 59, 77, 71, 50, 53, 31]
        );
        whole.detail_mapping[0].detail_id = 51;
        assert!(whole.validate().is_err());
        whole.detail_mapping = map;
        whole.detail_mapping[1].detail_id = 0;
        assert!(whole.validate().is_err());
        whole.detail_mapping[1].detail_id = 1;
        whole.detail_mapping[1].model_index = 91;
        assert!(whole.validate().is_err());
        whole.detail_mapping[1].model_index = 133;
        assert!(whole.validate().is_err());
    }
}
