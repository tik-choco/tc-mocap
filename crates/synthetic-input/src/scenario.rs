//! Lazy chronological replay with a latency-sized delivery queue.

use crate::{
    ConfigError, bounded,
    detail::DetailConfig,
    faults::{Fault, FaultEvent, FaultKind, FaultPhase, RawFrame},
    motion::{GroundTruth, Motion},
    observe::{ObservationPacket, Observer},
    rig::{Resolution, VirtualCamera, ring, validate_model},
    skeleton::Skeleton,
    vr::{VrConfig, VrGenerator, VrPacket},
};
use mocap_core::{CameraEpoch, ClockId, HostTime, Quat, SessionId, Vec3};
use serde::{Deserialize, Serialize};
use std::{
    cmp::Ordering,
    collections::{BinaryHeap, HashSet},
};

/// Serializable, seed-complete description; there is no automatic file I/O.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScenarioDescription {
    #[serde(default)]
    pub details: DetailConfig,
    pub seed: u64,
    pub duration_s: f64,
    #[serde(default)]
    pub skeleton: Skeleton,
    #[serde(default)]
    pub motion: Motion,
    pub cameras: Vec<VirtualCamera>,
    #[serde(default)]
    pub vr: Option<VrConfig>,
    #[serde(default)]
    pub faults: Vec<Fault>,
}

impl ScenarioDescription {
    /// A standing 720p camera ring, convenient for load fixtures.
    pub fn camera_ring(seed: u64, count: usize, duration_s: f64) -> Result<Self, ConfigError> {
        let skeleton = Skeleton::default();
        let description = Self {
            details: DetailConfig::default(),
            seed,
            duration_s,
            skeleton,
            motion: Motion::Stand,
            cameras: ring(count, 3.0, 1.2, skeleton.height_m, Resolution::Hd720)?,
            vr: Some(VrConfig::default()),
            faults: Vec::new(),
        };
        description.validate()?;
        Ok(description)
    }

    /// Validate a description parsed using any serde JSON consumer.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !bounded(self.duration_s, 1e-6, 86400.0)
            || self.cameras.len() > 32
            || self.faults.len() > 1024
        {
            return Err(ConfigError("invalid duration, camera count or fault count"));
        }
        self.skeleton.validate()?;
        self.motion.validate(&self.skeleton)?;
        let mut keys = HashSet::new();
        for camera in &self.cameras {
            if !keys.insert(camera.key) {
                return Err(ConfigError("duplicate camera key"));
            }
            camera.stream.validate()?;
            validate_model(&camera.model)?;
        }
        if let Some(vr) = &self.vr {
            vr.validate()?;
        }
        for fault in &self.faults {
            fault.validate()?;
            if !keys.contains(&fault.camera) || fault.end_s > self.duration_s {
                return Err(ConfigError(
                    "fault references unknown camera or exceeds scenario duration",
                ));
            }
            if let FaultKind::Flood { multiplier } = fault.effect {
                let camera = self
                    .cameras
                    .iter()
                    .find(|c| c.key == fault.camera)
                    .ok_or(ConfigError("unknown fault camera"))?;
                if camera.stream.fps * multiplier as f64 > 10000.0 {
                    return Err(ConfigError("flood exceeds 10000 frames per second"));
                }
                if camera.stream.frame_jitter_s > 0.49 / (camera.stream.fps * multiplier as f64) {
                    return Err(ConfigError("exposure jitter exceeds half a flood period"));
                }
            }
        }
        Ok(())
    }

    /// Build a validated lazy replay iterator.
    pub fn replay(&self) -> Result<Scenario, ConfigError> {
        Scenario::new(self.clone())
    }
}

/// Delivered replay payload. Invalid wire fields have a separate variant.
#[derive(Debug, Clone, PartialEq)]
pub enum EventKind {
    Observation(Box<ObservationPacket>),
    RawObservation(Box<RawFrame>),
    Vr(VrPacket),
    Fault(FaultEvent),
}

/// Events are ordered by delivery/transition time, with deterministic tie breaks.
#[derive(Debug, Clone, PartialEq)]
pub struct ScenarioEvent {
    pub at: HostTime,
    pub kind: EventKind,
}

struct Stream {
    camera: VirtualCamera,
    observer: Observer,
    nominal_s: f64,
    next_exposure: HostTime,
    sequence: u64,
}

struct Queued {
    order: u64,
    event: ScenarioEvent,
}

impl PartialEq for Queued {
    fn eq(&self, other: &Self) -> bool {
        self.event.at == other.event.at && self.order == other.order
    }
}
impl Eq for Queued {}
impl Ord for Queued {
    fn cmp(&self, other: &Self) -> Ordering {
        (other.event.at, other.order).cmp(&(self.event.at, self.order))
    }
}
impl PartialOrd for Queued {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Time-ordered iterator; captures stop at duration, pending deliveries are drained.
pub struct Scenario {
    description: ScenarioDescription,
    streams: Vec<Stream>,
    vr: VrGenerator,
    vr_sequence: u64,
    queue: BinaryHeap<Queued>,
    order: u64,
}

impl Scenario {
    /// Seed camera and VR streams independently and queue fault transitions.
    pub fn new(description: ScenarioDescription) -> Result<Self, ConfigError> {
        description.validate()?;
        let streams = description
            .cameras
            .iter()
            .enumerate()
            .map(|(index, camera)| {
                let mut observer = Observer::new(
                    description
                        .seed
                        .wrapping_add((index as u64 + 1).wrapping_mul(0x9e3779b97f4a7c15)),
                );
                let next_exposure = observer.exposure_time(&camera.stream, 0.0);
                Stream {
                    camera: camera.clone(),
                    observer,
                    nominal_s: 0.0,
                    next_exposure,
                    sequence: 0,
                }
            })
            .collect();
        let mut scenario = Self {
            vr: VrGenerator::new(description.seed ^ 0xa0761d6478bd642f),
            description,
            streams,
            vr_sequence: 0,
            queue: BinaryHeap::new(),
            order: 0,
        };
        for fault in scenario.description.faults.clone() {
            for (time, phase) in [
                (fault.start_s, FaultPhase::Started),
                (fault.end_s, FaultPhase::Ended),
            ] {
                scenario.enqueue(ScenarioEvent {
                    at: HostTime::from_secs_f64(time),
                    kind: EventKind::Fault(FaultEvent {
                        fault: fault.clone(),
                        phase,
                    }),
                });
            }
        }
        Ok(scenario)
    }

    /// Query noiseless tracker and joint references independently of replay cadence.
    pub fn truth_at(&self, time_s: f64) -> GroundTruth {
        let mut truth = self
            .description
            .motion
            .sample(&self.description.skeleton, time_s);
        // Motion::sample already supplies the default detail geometry.
        if self.description.details != DetailConfig::default() {
            self.description.details.apply(&mut truth);
        }
        truth
    }

    fn enqueue(&mut self, event: ScenarioEvent) {
        self.queue.push(Queued {
            order: self.order,
            event,
        });
        self.order += 1;
    }

    fn next_capture(&self) -> Option<(HostTime, Option<usize>)> {
        let end = HostTime::from_secs_f64(self.description.duration_s);
        let camera = self
            .streams
            .iter()
            .enumerate()
            .filter(|(_, stream)| stream.next_exposure < end)
            .min_by_key(|(index, stream)| (stream.next_exposure, *index))
            .map(|(index, stream)| (stream.next_exposure, Some(index)));
        let vr = self
            .description
            .vr
            .as_ref()
            .map(|config| {
                (
                    HostTime::from_secs_f64(self.vr_sequence as f64 / config.fps),
                    None,
                )
            })
            .filter(|(time, _)| *time < end);
        match (camera, vr) {
            (Some(c), Some(v)) => Some(if c.0 <= v.0 { c } else { v }),
            (c, v) => c.or(v),
        }
    }

    fn capture_camera(&mut self, index: usize, time: HostTime) {
        let mut truth = self.truth_at(time.as_secs_f64());
        // Preserve the exact scheduled nanosecond timestamp.
        truth.time = time;
        let stream = &mut self.streams[index];
        let faults: Vec<_> = self
            .description
            .faults
            .iter()
            .filter(|f| f.camera == stream.camera.key)
            .collect();
        let active: Vec<_> = faults.iter().copied().filter(|f| f.active(time)).collect();
        let multiplier = active
            .iter()
            .filter_map(|f| match f.effect {
                FaultKind::Flood { multiplier } => Some(multiplier),
                _ => None,
            })
            .max()
            .unwrap_or(1);
        stream.nominal_s += 1.0 / (stream.camera.stream.fps * multiplier as f64);
        let sampled = stream
            .observer
            .exposure_time(&stream.camera.stream, stream.nominal_s);
        stream.next_exposure = HostTime(sampled.0.max(time.0 + 1));
        // Cross rate transitions exactly. Redrawing jitter at a boundary could
        // repeatedly schedule the same nominal frame just before that boundary.
        if let Some(boundary) = faults
            .iter()
            .filter(|f| matches!(f.effect, FaultKind::Flood { .. }))
            .flat_map(|f| {
                [
                    HostTime::from_secs_f64(f.start_s),
                    HostTime::from_secs_f64(f.end_s),
                ]
            })
            .filter(|boundary| *boundary > time && *boundary < stream.next_exposure)
            .min()
        {
            stream.next_exposure = boundary;
            stream.nominal_s = boundary.as_secs_f64() - stream.camera.stream.frame_offset_s;
        }
        let sequence = stream.sequence;
        stream.sequence += 1;
        if active.iter().any(|f| {
            matches!(
                f.effect,
                FaultKind::CameraStall | FaultKind::Disconnect | FaultKind::DeviceLock
            )
        }) {
            return;
        }
        if active
            .iter()
            .any(|f| matches!(f.effect, FaultKind::MirrorPerson))
        {
            for joint in &mut truth.joints {
                joint.x = -joint.x;
            }
            if let Some(details) = &mut truth.details {
                for point in &mut details.points {
                    point.x = -point.x;
                }
            }
        }
        let mut packet = stream.observer.observe(&stream.camera, &truth, sequence);
        let ended = |fault: &&Fault| time >= HostTime::from_secs_f64(fault.end_s);
        let epoch_count = faults
            .iter()
            .copied()
            .filter(ended)
            .filter(|f| matches!(f.effect, FaultKind::DeviceLock | FaultKind::Disconnect))
            .count();
        let sessions = faults
            .iter()
            .copied()
            .filter(ended)
            .filter(|f| matches!(f.effect, FaultKind::Disconnect))
            .count();
        packet.observation.epoch = CameraEpoch(1 + epoch_count as u32);
        packet.session = SessionId(1 + sessions as u64);
        let resets: Vec<_> = faults
            .iter()
            .filter(|f| {
                matches!(f.effect, FaultKind::ClockReset)
                    && time >= HostTime::from_secs_f64(f.start_s)
            })
            .collect();
        let reset_at = resets
            .iter()
            .map(|f| HostTime::from_secs_f64(f.start_s))
            .max();
        packet.clock_mapping = stream.camera.stream.clock.mapping(
            ClockId(index as u64 * 2048 + resets.len() as u64 + 1),
            time,
            reset_at,
        );
        packet.source_timestamp_ns = packet.clock_mapping.to_device(time);
        let mut invalid = None;
        for fault in active {
            match &fault.effect {
                FaultKind::BadCalibration {
                    translation_m,
                    rotation_rad,
                } => {
                    let delta =
                        Quat::from_euler_angles(rotation_rad[0], rotation_rad[1], rotation_rad[2]);
                    packet.calibration.extrinsics.rotation =
                        delta * packet.calibration.extrinsics.rotation;
                    packet.calibration.extrinsics.translation = delta
                        * packet.calibration.extrinsics.translation
                        + Vec3::from(*translation_m);
                }
                FaultKind::NonSynchronized { offset_s } => {
                    packet.observation.frame_time = time.add_secs(*offset_s)
                }
                FaultKind::SwapLeftRight => {
                    for joint in &mut packet.observation.joints {
                        joint.joint = joint.joint.mirrored();
                    }
                }
                FaultKind::FaceDropout => {
                    packet.observation.details.retain(|d| !d.point.is_face());
                }
                FaultKind::SwapHands => {
                    for detail in &mut packet.observation.details {
                        if let Some((side, index)) = detail.point.hand_point() {
                            let opposite = mocap_core::HandSide::BOTH[1 - side.index()];
                            detail.point = mocap_core::DetailPoint::hand(opposite, index).unwrap();
                        }
                    }
                }
                FaultKind::Invalid { values } => invalid = Some(*values),
                _ => {}
            }
        }
        packet.observation.received_at.0 = packet
            .observation
            .received_at
            .0
            .max(packet.observation.frame_time.0 + 1);
        let at = packet.observation.received_at;
        let kind = if let Some(values) = invalid {
            EventKind::RawObservation(Box::new(RawFrame::corrupt(packet, values)))
        } else {
            EventKind::Observation(Box::new(packet))
        };
        self.enqueue(ScenarioEvent { at, kind });
    }
}

impl Iterator for Scenario {
    type Item = ScenarioEvent;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let next_capture = self.next_capture();
            if let Some(first) = self.queue.peek()
                && next_capture.is_none_or(|(time, _)| first.event.at <= time)
            {
                return self.queue.pop().map(|queued| queued.event);
            }
            let (time, camera) = next_capture?;
            if let Some(index) = camera {
                self.capture_camera(index, time);
            } else if let Some(config) = &self.description.vr {
                let truth = self.truth_at(time.as_secs_f64());
                let packets = self.vr.sample(config, &truth);
                self.vr_sequence += 1;
                for packet in packets {
                    self.enqueue(ScenarioEvent {
                        at: packet.sample.received_at,
                        kind: EventKind::Vr(packet),
                    });
                }
            }
        }
    }
}
