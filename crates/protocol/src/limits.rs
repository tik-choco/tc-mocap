//! Fixed resource and numeric bounds for v1 messages.

/// Maximum encoded envelope length, checked before protobuf decoding.
pub const MAX_MESSAGE_BYTES: usize = 64 * 1024;
/// Maximum transmitted joints, including ids subsequently rejected as unknown.
pub const MAX_JOINTS: usize = 64;
/// Maximum UTF-8 byte length for model, schema, revision and board identifiers.
pub const MAX_MODEL_ID_BYTES: usize = 64;
/// Maximum UTF-8 byte length of a goodbye reason.
pub const MAX_REASON_BYTES: usize = 256;
/// Maximum UTF-8 byte length of an application version.
pub const MAX_APP_VERSION_BYTES: usize = 64;
/// Maximum corners in one calibration observation.
pub const MAX_BOARD_CORNERS: usize = 512;
/// Maximum advertised models.
pub const MAX_MODEL_IDS: usize = 64;
/// Maximum camera streams tracked by one session guard.
pub const MAX_CAMERAS: usize = 64;
/// Smallest image dimension accepted in pixels.
pub const MIN_IMAGE_DIMENSION: u32 = 16;
/// Largest image dimension accepted in pixels.
pub const MAX_IMAGE_DIMENSION: u32 = 8192;
/// Fraction of each image dimension allowed outside the image on either side.
pub const COORDINATE_MARGIN: f32 = 0.5;
/// Rounding tolerance for scores; accepted values are clamped to [0, 1].
pub const SCORE_EPSILON: f32 = 1e-6;
/// Default sustained rate for one authenticated stream.
pub const DEFAULT_MESSAGES_PER_SECOND: u32 = 120;
/// Default burst capacity for one authenticated stream.
pub const DEFAULT_BURST: u32 = 120;
/// Default maximum device timestamp advance between accepted samples.
pub const DEFAULT_MAX_TIME_JUMP_NS: i64 = 5_000_000_000;
/// Maximum number of additive face/hand points per frame.
pub const MAX_DETAILS: usize = mocap_core::DETAIL_COUNT;
