use crate::{ProtocolError, limits, pb};
use mocap_core::{
    DETAIL_COUNT, DetailObservation2D, DetailPoint, ImageSize, Joint, Observation2D, TimestampKind,
};
use std::collections::HashSet;

fn string(value: &str, max: usize, field: &'static str) -> Result<(), ProtocolError> {
    if value.len() > max {
        Err(ProtocolError::StringTooLong(field))
    } else {
        Ok(())
    }
}

fn identifier(value: &str, field: &'static str) -> Result<(), ProtocolError> {
    string(value, limits::MAX_MODEL_ID_BYTES, field)?;
    if value.is_empty() {
        return Err(ProtocolError::MissingField(field));
    }
    Ok(())
}

fn finite(value: f32, field: &'static str) -> Result<(), ProtocolError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(ProtocolError::NonFinite(field))
    }
}

fn nonnegative(value: f32, field: &'static str) -> Result<(), ProtocolError> {
    finite(value, field)?;
    if value < 0.0 {
        return Err(ProtocolError::OutOfRange(field));
    }
    Ok(())
}

fn score(value: f32, field: &'static str) -> Result<f32, ProtocolError> {
    finite(value, field)?;
    if !(-limits::SCORE_EPSILON..=1.0 + limits::SCORE_EPSILON).contains(&value) {
        return Err(ProtocolError::OutOfRange(field));
    }
    Ok(value.clamp(0.0, 1.0))
}

/// Validate dimensions before using them for coordinate bounds.
pub fn validate_image_size(size: ImageSize) -> Result<(), ProtocolError> {
    for dimension in [size.width, size.height] {
        if !(limits::MIN_IMAGE_DIMENSION..=limits::MAX_IMAGE_DIMENSION).contains(&dimension) {
            return Err(ProtocolError::OutOfRange("image_size"));
        }
    }
    Ok(())
}

fn coordinates(u: f32, v: f32, size: ImageSize) -> Result<(), ProtocolError> {
    for (value, dimension, field) in [(u, size.width, "u"), (v, size.height, "v")] {
        finite(value, field)?;
        let dimension = dimension as f32;
        let margin = dimension * limits::COORDINATE_MARGIN;
        if !(-margin..=dimension + margin).contains(&value) {
            return Err(ProtocolError::OutOfRange(field));
        }
    }
    Ok(())
}

fn orientation(value: i32) -> Result<pb::Orientation, ProtocolError> {
    let value =
        pb::Orientation::try_from(value).map_err(|_| ProtocolError::InvalidEnum("orientation"))?;
    if value == pb::Orientation::Unspecified {
        return Err(ProtocolError::OutOfRange("orientation"));
    }
    Ok(value)
}

macro_rules! validated_wire {
    ($name:ident, $wire:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, PartialEq)]
        pub struct $name(pb::$wire);

        impl $name {
            /// Borrow checked wire fields without permitting mutation.
            pub fn as_pb(&self) -> &pb::$wire {
                &self.0
            }

            /// Recover the owned checked wire message.
            pub fn into_pb(self) -> pb::$wire {
                self.0
            }
        }
    };
}

validated_wire!(
    ValidatedHello,
    Hello,
    "Checked version negotiation and processing mode."
);
validated_wire!(
    ValidatedCapabilities,
    Capabilities,
    "Checked device capabilities."
);
validated_wire!(
    ValidatedTimeSync,
    TimeSync,
    "Checked device clock round trip."
);
validated_wire!(
    ValidatedCameraDescriptor,
    CameraDescriptor,
    "Checked camera geometry descriptor."
);
validated_wire!(
    ValidatedCalibrationObservation,
    CalibrationObservation,
    "Checked board observations in a known image."
);
validated_wire!(
    ValidatedHealth,
    Health,
    "Checked optional device health values."
);
validated_wire!(
    ValidatedGoodbye,
    Goodbye,
    "Checked bounded disconnect reason."
);

/// Validate a compatible version range; mode selection still requires device consent.
pub fn validate_hello(value: &pb::Hello) -> Result<ValidatedHello, ProtocolError> {
    if value.min_protocol_version == 0
        || value.min_protocol_version > value.max_protocol_version
        || !(value.min_protocol_version..=value.max_protocol_version)
            .contains(&crate::PROTOCOL_VERSION)
    {
        return Err(ProtocolError::Version);
    }
    let mode =
        pb::ProcessingMode::try_from(value.mode).map_err(|_| ProtocolError::InvalidEnum("mode"))?;
    if mode == pb::ProcessingMode::Unspecified {
        return Err(ProtocolError::OutOfRange("mode"));
    }
    string(
        &value.app_version,
        limits::MAX_APP_VERSION_BYTES,
        "app_version",
    )?;
    Ok(ValidatedHello(value.clone()))
}

/// Validate advertised model identifiers and camera count.
pub fn validate_capabilities(
    value: &pb::Capabilities,
) -> Result<ValidatedCapabilities, ProtocolError> {
    if value.model_ids.len() > limits::MAX_MODEL_IDS {
        return Err(ProtocolError::TooMany("model_ids"));
    }
    for id in &value.model_ids {
        identifier(id, "model_id")?;
    }
    if value.max_cameras == 0 || value.max_cameras > limits::MAX_CAMERAS as u32 {
        return Err(ProtocolError::OutOfRange("max_cameras"));
    }
    Ok(ValidatedCapabilities(value.clone()))
}

/// Validate ordering within the device clock, without comparing host and device time.
pub fn validate_time_sync(value: &pb::TimeSync) -> Result<ValidatedTimeSync, ProtocolError> {
    if value.device_send_ns < value.device_receive_ns {
        return Err(ProtocolError::TimeBackwards);
    }
    Ok(ValidatedTimeSync(*value))
}

/// Validate actual image settings, orientation and a known facing label.
pub fn validate_camera_descriptor(
    value: &pb::CameraDescriptor,
) -> Result<ValidatedCameraDescriptor, ProtocolError> {
    validate_image_size(ImageSize {
        width: value.width,
        height: value.height,
    })?;
    nonnegative(value.fps, "fps")?;
    if value.fps == 0.0 {
        return Err(ProtocolError::OutOfRange("fps"));
    }
    orientation(value.orientation)?;
    string(&value.facing, limits::MAX_MODEL_ID_BYTES, "facing")?;
    if !["", "environment", "user", "external"].contains(&value.facing.as_str()) {
        return Err(ProtocolError::OutOfRange("facing"));
    }
    Ok(ValidatedCameraDescriptor(value.clone()))
}

/// Validate board coordinates against the descriptor for this camera and epoch.
pub fn validate_calibration_observation(
    value: &pb::CalibrationObservation,
    image_size: ImageSize,
) -> Result<ValidatedCalibrationObservation, ProtocolError> {
    validate_image_size(image_size)?;
    identifier(&value.board_id, "board_id")?;
    if value.corners.len() > limits::MAX_BOARD_CORNERS {
        return Err(ProtocolError::TooMany("corners"));
    }
    let mut seen = HashSet::with_capacity(value.corners.len());
    for corner in &value.corners {
        if !seen.insert(corner.id) {
            return Err(ProtocolError::DuplicateCorner);
        }
        coordinates(corner.u, corner.v, image_size)?;
    }
    Ok(ValidatedCalibrationObservation(value.clone()))
}

/// Validated pixel observations; timestamps remain on the named device clock.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedPose2DFrame {
    /// Session established by the authenticated transport.
    pub session_id: u64,
    /// Camera stream index on the device.
    pub camera_index: u32,
    /// Geometry revision epoch of the camera.
    pub camera_epoch: u32,
    /// Sequence within this camera epoch.
    pub sequence: u64,
    /// Model identifier used for model-specific bias handling.
    pub model_id: String,
    /// Semantic joint schema identifier.
    pub joint_schema_id: String,
    /// Model revision identifier.
    pub model_revision: String,
    /// Camera-local person track identifier.
    pub person_track_id: u32,
    /// Device timeline containing the frame timestamp.
    pub source_clock_id: u64,
    /// Frame time in device nanoseconds, before host clock mapping.
    pub frame_timestamp_ns: i64,
    /// Provenance of the frame timestamp.
    pub timestamp_kind: TimestampKind,
    /// Reported timestamp uncertainty in microseconds.
    pub timestamp_uncertainty_us: u32,
    /// Reported inference completion time in device nanoseconds.
    pub inference_end_ns: i64,
    /// Dimensions of the full calibration image.
    pub image_size: ImageSize,
    /// Reported image orientation.
    pub orientation: pb::Orientation,
    /// Model/crop-to-source mapping, retained as metadata.
    pub crop_to_image: pb::Affine2D,
    /// Intrinsics revision assumed by these observations.
    pub intrinsics_revision: u32,
    /// Observed joints only, in unmirrored distorted image pixels.
    pub joints: Vec<Observation2D>,
    /// Optional face and hand observations, in the same image pixels as joints.
    pub details: Vec<DetailObservation2D>,
    /// Optional nonnegative blur metric without a standardized scale.
    pub blur: Option<f32>,
    /// Reported inference duration in microseconds.
    pub inference_us: u32,
    /// Reported frames dropped by the sender.
    pub dropped_frames: u32,
}

/// Validate and convert semantic joints without synthesizing missing joints.
pub fn validate_pose2d_frame(
    value: &pb::Pose2DFrame,
) -> Result<ValidatedPose2DFrame, ProtocolError> {
    let image_size = ImageSize {
        width: value.image_width,
        height: value.image_height,
    };
    validate_image_size(image_size)?;
    identifier(&value.model_id, "model_id")?;
    identifier(&value.joint_schema_id, "joint_schema_id")?;
    identifier(&value.model_revision, "model_revision")?;
    let orientation = orientation(value.orientation)?;
    let timestamp_kind = match pb::TimestampKind::try_from(value.timestamp_kind)
        .map_err(|_| ProtocolError::InvalidEnum("timestamp_kind"))?
    {
        pb::TimestampKind::Unknown => TimestampKind::Unknown,
        pb::TimestampKind::Sensor => TimestampKind::Sensor,
        pb::TimestampKind::Driver => TimestampKind::Driver,
        pb::TimestampKind::MediaTimeline => TimestampKind::MediaTimeline,
        pb::TimestampKind::PresentationEstimate => TimestampKind::PresentationEstimate,
        pb::TimestampKind::Arrival => TimestampKind::Arrival,
    };
    let crop = value
        .crop_to_image
        .as_ref()
        .ok_or(ProtocolError::MissingField("crop_to_image"))?;
    for element in [crop.a, crop.b, crop.tx, crop.c, crop.d, crop.ty] {
        finite(element, "crop_to_image")?;
    }
    if let Some(blur) = value.blur {
        nonnegative(blur, "blur")?;
    }
    if value.joints.len() > limits::MAX_JOINTS {
        return Err(ProtocolError::TooMany("joints"));
    }
    let mut seen = [false; mocap_core::JOINT_COUNT];
    let mut joints = Vec::with_capacity(value.joints.len());
    for observation in &value.joints {
        let joint = u16::try_from(observation.joint)
            .ok()
            .and_then(Joint::from_u16)
            .ok_or(ProtocolError::InvalidJoint)?;
        if seen[joint.index()] {
            return Err(ProtocolError::DuplicateJoint);
        }
        seen[joint.index()] = true;
        coordinates(observation.u, observation.v, image_size)?;
        joints.push(Observation2D {
            joint,
            u: observation.u,
            v: observation.v,
            score: score(observation.score, "score")?,
            visibility: observation
                .visibility
                .map(|v| score(v, "visibility"))
                .transpose()?,
        });
    }
    if value.details.len() > limits::MAX_DETAILS {
        return Err(ProtocolError::TooMany("details"));
    }
    let mut seen_details = [false; DETAIL_COUNT];
    let mut details = Vec::with_capacity(value.details.len());
    for observation in &value.details {
        let point = usize::try_from(observation.joint)
            .ok()
            .and_then(DetailPoint::from_index)
            .ok_or(ProtocolError::InvalidJoint)?;
        if std::mem::replace(&mut seen_details[point.index()], true) {
            return Err(ProtocolError::DuplicateJoint);
        }
        coordinates(observation.u, observation.v, image_size)?;
        // Detail scores are strict; do not accept a sender's out-of-range values.
        finite(observation.score, "detail_score")?;
        if !(0.0..=1.0).contains(&observation.score) {
            return Err(ProtocolError::OutOfRange("detail_score"));
        }
        if let Some(visibility) = observation.visibility {
            score(visibility, "visibility")?;
        }
        details.push(DetailObservation2D {
            point,
            u: observation.u,
            v: observation.v,
            score: observation.score,
        });
    }
    Ok(ValidatedPose2DFrame {
        session_id: value.session_id,
        camera_index: value.camera_index,
        camera_epoch: value.camera_epoch,
        sequence: value.sequence,
        model_id: value.model_id.clone(),
        joint_schema_id: value.joint_schema_id.clone(),
        model_revision: value.model_revision.clone(),
        person_track_id: value.person_track_id,
        source_clock_id: value.source_clock_id,
        frame_timestamp_ns: value.frame_timestamp_ns,
        timestamp_kind,
        timestamp_uncertainty_us: value.timestamp_uncertainty_us,
        inference_end_ns: value.inference_end_ns,
        image_size,
        orientation,
        crop_to_image: *crop,
        intrinsics_revision: value.intrinsics_revision,
        joints,
        details,
        blur: value.blur,
        inference_us: value.inference_us,
        dropped_frames: value.dropped_frames,
    })
}

/// Validate finite nonnegative rates and optional battery fraction.
pub fn validate_health(value: &pb::Health) -> Result<ValidatedHealth, ProtocolError> {
    nonnegative(value.capture_fps, "capture_fps")?;
    nonnegative(value.inference_fps, "inference_fps")?;
    let mut checked = *value;
    checked.battery_level = value
        .battery_level
        .map(|v| score(v, "battery_level"))
        .transpose()?;
    Ok(ValidatedHealth(checked))
}

/// Validate the reason length; received reasons must not be logged verbatim.
pub fn validate_goodbye(value: &pb::Goodbye) -> Result<ValidatedGoodbye, ProtocolError> {
    string(&value.reason, limits::MAX_REASON_BYTES, "reason")?;
    Ok(ValidatedGoodbye(value.clone()))
}

/// Host-to-device calibration control with a bounded board definition.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedCalibrationControl(pub pb::CalibrationControl);

/// Validate a calibration control; a disabled control may omit the board.
pub fn validate_calibration_control(
    value: &pb::CalibrationControl,
) -> Result<ValidatedCalibrationControl, ProtocolError> {
    if !(value.max_rate_hz.is_finite() && (0.0..=30.0).contains(&value.max_rate_hz)) {
        return Err(ProtocolError::OutOfRange("max_rate_hz"));
    }
    match (&value.board, value.enabled) {
        (Some(board), _) => validate_board_spec(board)?,
        (None, true) => return Err(ProtocolError::MissingField("board")),
        (None, false) => {}
    }
    Ok(ValidatedCalibrationControl(value.clone()))
}

fn validate_board_spec(board: &pb::BoardSpec) -> Result<(), ProtocolError> {
    identifier(&board.board_id, "board_id")?;
    if !(2..=64).contains(&board.squares_x) || !(2..=64).contains(&board.squares_y) {
        return Err(ProtocolError::OutOfRange("board squares"));
    }
    let sizes = board.square_m.is_finite()
        && board.marker_m.is_finite()
        && board.marker_m > 0.0
        && board.marker_m < board.square_m
        && board.square_m <= 1.0;
    if !sizes {
        return Err(ProtocolError::OutOfRange("board size"));
    }
    if board.dictionary != "DICT_4X4_50" {
        return Err(ProtocolError::OutOfRange("dictionary"));
    }
    Ok(())
}

/// Host-to-device numeric calibration progress.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedCalibrationFeedback(pub pb::CalibrationFeedback);

/// Validate bounded progress values and short identifiers.
pub fn validate_calibration_feedback(
    value: &pb::CalibrationFeedback,
) -> Result<ValidatedCalibrationFeedback, ProtocolError> {
    if !(value.coverage.is_finite() && (0.0..=1.0).contains(&value.coverage)) {
        return Err(ProtocolError::OutOfRange("coverage"));
    }
    string(&value.stage, 32, "stage")?;
    string(&value.hint, 64, "hint")?;
    Ok(ValidatedCalibrationFeedback(value.clone()))
}

/// One typed body ready for session and stateful guard checks.
#[derive(Debug, Clone, PartialEq)]
pub enum ValidatedMessage {
    Hello(ValidatedHello),
    Capabilities(ValidatedCapabilities),
    TimeSync(ValidatedTimeSync),
    CameraDescriptor(ValidatedCameraDescriptor),
    CalibrationObservation(ValidatedCalibrationObservation),
    Pose2DFrame(Box<ValidatedPose2DFrame>),
    Health(ValidatedHealth),
    Goodbye(ValidatedGoodbye),
    CalibrationControl(ValidatedCalibrationControl),
    CalibrationFeedback(ValidatedCalibrationFeedback),
}

/// Validate an envelope body; calibration requires dimensions from its current descriptor.
pub fn validate_envelope(
    envelope: &pb::Envelope,
    calibration_image_size: Option<ImageSize>,
) -> Result<ValidatedMessage, ProtocolError> {
    crate::validate_header(envelope)?;
    use pb::envelope::Body;
    match envelope.body.as_ref().ok_or(ProtocolError::MissingBody)? {
        Body::Hello(v) => validate_hello(v).map(ValidatedMessage::Hello),
        Body::Capabilities(v) => validate_capabilities(v).map(ValidatedMessage::Capabilities),
        Body::TimeSync(v) => validate_time_sync(v).map(ValidatedMessage::TimeSync),
        Body::CameraDescriptor(v) => {
            validate_camera_descriptor(v).map(ValidatedMessage::CameraDescriptor)
        }
        Body::CalibrationObservation(v) => validate_calibration_observation(
            v,
            calibration_image_size.ok_or(ProtocolError::MissingField("calibration_image_size"))?,
        )
        .map(ValidatedMessage::CalibrationObservation),
        Body::Pose2dFrame(v) => {
            validate_pose2d_frame(v).map(|v| ValidatedMessage::Pose2DFrame(Box::new(v)))
        }
        Body::Health(v) => validate_health(v).map(ValidatedMessage::Health),
        Body::Goodbye(v) => validate_goodbye(v).map(ValidatedMessage::Goodbye),
        Body::CalibrationControl(v) => {
            validate_calibration_control(v).map(ValidatedMessage::CalibrationControl)
        }
        Body::CalibrationFeedback(v) => {
            validate_calibration_feedback(v).map(ValidatedMessage::CalibrationFeedback)
        }
    }
}
