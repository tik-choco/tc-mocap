//! Dynamic camera lifecycle and smooth, quality-gated contribution weights.

use mocap_core::{CameraEpoch, CameraKey, ClockId, HostTime, SessionId};
use std::collections::BTreeMap;
use std::time::Duration;

/// Lifecycle states; discovery alone never permits capture or contribution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Discovered,
    Pairing,
    Authorized,
    WarmingUp,
    TimeSyncing,
    Calibrating,
    Validating,
    Active,
    Degraded,
    Recalibrating,
    Disconnected,
    Suspended,
    Rejected,
}

impl State {
    /// Whether this state represents a live device connection.
    pub fn is_connected(self) -> bool {
        matches!(
            self,
            Self::Pairing
                | Self::Authorized
                | Self::WarmingUp
                | Self::TimeSyncing
                | Self::Calibrating
                | Self::Validating
                | Self::Active
                | Self::Degraded
                | Self::Recalibrating
        )
    }

    /// Whether capture may run after explicit authorization and warmup start.
    pub fn allows_capture(self) -> bool {
        matches!(
            self,
            Self::WarmingUp
                | Self::TimeSyncing
                | Self::Calibrating
                | Self::Validating
                | Self::Active
                | Self::Degraded
                | Self::Recalibrating
        )
    }
}

/// Evidence supplied by the network, clock and calibration validators for this session.
/// These flags are trusted validation results, never values taken directly from a peer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ValidationEvidence {
    pub session: SessionId,
    pub epoch: CameraEpoch,
    pub clock: ClockId,
    pub calibration_revision: u32,
    pub network_validated: bool,
    pub session_validated: bool,
    pub epoch_validated: bool,
    pub clock_validated: bool,
    pub calibration_profile_validated: bool,
}

/// Input from trusted lifecycle controllers, without personal labels or payload data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    PairingStarted,
    Authorized {
        session: SessionId,
        epoch: CameraEpoch,
    },
    WarmupStarted,
    FramesFlowing,
    ClockLocked {
        clock: ClockId,
    },
    CalibrationReady {
        revision: u32,
    },
    ValidationPassed {
        evidence: ValidationEvidence,
    },
    ValidationFailed,
    QualityDropped,
    QualityRecovered,
    GeometryChanged {
        epoch: CameraEpoch,
    },
    Reconnected {
        session: SessionId,
        epoch: CameraEpoch,
    },
    Lost,
    UserSuspend,
    Revoke,
}

/// Last successful state-change reason, safe for normal diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransitionReason {
    Discovery,
    PairingStarted,
    Authorized,
    WarmupStarted,
    FramesFlowing,
    ClockLocked,
    CalibrationReady,
    ValidationPassed,
    ValidationFailed,
    QualityDropped,
    QualityRecovered,
    GeometryChanged,
    Reconnected,
    Lost,
    UserSuspend,
    Revoke,
}

impl Event {
    fn reason(self) -> TransitionReason {
        match self {
            Self::PairingStarted => TransitionReason::PairingStarted,
            Self::Authorized { .. } => TransitionReason::Authorized,
            Self::WarmupStarted => TransitionReason::WarmupStarted,
            Self::FramesFlowing => TransitionReason::FramesFlowing,
            Self::ClockLocked { .. } => TransitionReason::ClockLocked,
            Self::CalibrationReady { .. } => TransitionReason::CalibrationReady,
            Self::ValidationPassed { .. } => TransitionReason::ValidationPassed,
            Self::ValidationFailed => TransitionReason::ValidationFailed,
            Self::QualityDropped => TransitionReason::QualityDropped,
            Self::QualityRecovered => TransitionReason::QualityRecovered,
            Self::GeometryChanged { .. } => TransitionReason::GeometryChanged,
            Self::Reconnected { .. } => TransitionReason::Reconnected,
            Self::Lost => TransitionReason::Lost,
            Self::UserSuspend => TransitionReason::UserSuspend,
            Self::Revoke => TransitionReason::Revoke,
        }
    }
}

/// Smooth ramp duration and degraded target weight, shared by all registered cameras.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WeightConfig {
    pub ramp_duration: Duration,
    pub degraded_weight: f32,
}

impl Default for WeightConfig {
    fn default() -> Self {
        Self {
            ramp_duration: Duration::from_secs(1),
            degraded_weight: 0.25,
        }
    }
}

/// Typed failures; invalid transitions do not mutate the camera or panic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum RegistryError {
    #[error("camera is not registered")]
    UnknownCamera,
    #[error("camera is already registered")]
    AlreadyRegistered,
    #[error("event {reason:?} is invalid in state {state:?}")]
    InvalidTransition {
        state: State,
        reason: TransitionReason,
    },
    #[error("transition time moved backwards")]
    NonMonotonicTime,
    #[error("ramp must be positive and degraded weight must be finite in [0, 1)")]
    InvalidWeightConfig,
    #[error("reconnect must establish a new session")]
    StaleSession,
    #[error("geometry change must advance the camera epoch")]
    StaleEpoch,
    #[error("network, session, epoch, clock or calibration revalidation is missing")]
    IncompleteValidation,
}

#[derive(Debug, Clone, Copy)]
struct Ramp {
    start: HostTime,
    from: f32,
    to: f32,
}

impl Ramp {
    fn value(self, now: HostTime, duration: Duration) -> f32 {
        // i128 subtraction avoids overflow at the HostTime contract's boundaries.
        let elapsed = (i128::from(now.0) - i128::from(self.start.0)).max(0) as f64;
        let t = (elapsed / duration.as_nanos() as f64).clamp(0.0, 1.0) as f32;
        let smooth = t * t * (3.0 - 2.0 * t);
        (self.from + (self.to - self.from) * smooth).clamp(0.0, 1.0)
    }
}

/// Read-only camera lifecycle record. Calibration states remain visible in diagnostics.
#[derive(Debug, Clone)]
pub struct CameraEntry {
    key: CameraKey,
    state: State,
    reason: TransitionReason,
    transitioned_at: HostTime,
    authorized: bool,
    session: Option<SessionId>,
    epoch: Option<CameraEpoch>,
    clock: Option<ClockId>,
    calibration_revision: Option<u32>,
    ramp: Ramp,
}

impl CameraEntry {
    /// Stable camera identity.
    pub fn key(&self) -> CameraKey {
        self.key
    }

    /// Current lifecycle state.
    pub fn state(&self) -> State {
        self.state
    }

    /// Last successful transition's fixed reason.
    pub fn last_reason(&self) -> TransitionReason {
        self.reason
    }

    /// Host time of the last successful transition.
    pub fn transitioned_at(&self) -> HostTime {
        self.transitioned_at
    }

    /// Session to which validation must be bound, if authorization has started.
    pub fn session(&self) -> Option<SessionId> {
        self.session
    }

    /// Current geometry epoch, retained across disconnection for comparison.
    pub fn epoch(&self) -> Option<CameraEpoch> {
        self.epoch
    }

    fn weight(&self, now: HostTime, config: WeightConfig) -> f32 {
        if matches!(self.state, State::Active | State::Degraded) {
            self.ramp.value(now, config.ramp_duration)
        } else {
            0.0
        }
    }

    fn validate(&self, e: ValidationEvidence) -> Result<(), RegistryError> {
        if !e.network_validated
            || !e.session_validated
            || !e.epoch_validated
            || !e.clock_validated
            || !e.calibration_profile_validated
            || Some(e.session) != self.session
            || Some(e.epoch) != self.epoch
            || Some(e.clock) != self.clock
            || Some(e.calibration_revision) != self.calibration_revision
        {
            return Err(RegistryError::IncompleteValidation);
        }
        Ok(())
    }

    fn transition(
        &mut self,
        event: Event,
        now: HostTime,
        config: WeightConfig,
    ) -> Result<State, RegistryError> {
        if now < self.transitioned_at {
            return Err(RegistryError::NonMonotonicTime);
        }
        let invalid = || RegistryError::InvalidTransition {
            state: self.state,
            reason: event.reason(),
        };
        let next = match (self.state, event) {
            // Global exit events deliberately override every lifecycle state.
            (_, Event::Lost) => State::Disconnected,
            (_, Event::UserSuspend) => State::Suspended,
            (_, Event::Revoke) => State::Rejected,
            (
                State::Discovered | State::Disconnected | State::Suspended | State::Rejected,
                Event::PairingStarted,
            ) => State::Pairing,
            (State::Pairing, Event::Authorized { .. }) => State::Authorized,
            (State::Authorized, Event::WarmupStarted) => State::WarmingUp,
            (State::WarmingUp, Event::FramesFlowing) => State::TimeSyncing,
            (State::TimeSyncing, Event::ClockLocked { .. }) => State::Calibrating,
            (State::Calibrating | State::Recalibrating, Event::CalibrationReady { .. }) => {
                State::Validating
            }
            (State::Validating, Event::ValidationPassed { evidence }) => {
                self.validate(evidence)?;
                State::Active
            }
            (State::Validating, Event::ValidationFailed) => State::Recalibrating,
            (State::Active, Event::QualityDropped) => State::Degraded,
            (State::Degraded, Event::QualityRecovered) => State::Active,
            (
                State::Calibrating
                | State::Validating
                | State::Active
                | State::Degraded
                | State::Recalibrating,
                Event::GeometryChanged { epoch },
            ) => {
                if self.epoch.is_none_or(|old| epoch.0 <= old.0) {
                    return Err(RegistryError::StaleEpoch);
                }
                State::Recalibrating
            }
            (State::Disconnected | State::Suspended, Event::Reconnected { session, epoch })
                if self.authorized =>
            {
                if Some(session) == self.session {
                    return Err(RegistryError::StaleSession);
                }
                if self.epoch.is_some_and(|old| epoch.0 < old.0) {
                    return Err(RegistryError::StaleEpoch);
                }
                State::Authorized
            }
            _ => return Err(invalid()),
        };

        let previous_weight = self.weight(now, config);
        match event {
            Event::Authorized { session, epoch } | Event::Reconnected { session, epoch } => {
                self.authorized = true;
                self.session = Some(session);
                self.epoch = Some(epoch);
                self.clock = None;
                self.calibration_revision = None;
            }
            Event::ClockLocked { clock } => self.clock = Some(clock),
            Event::CalibrationReady { revision } => self.calibration_revision = Some(revision),
            Event::GeometryChanged { epoch } => {
                self.epoch = Some(epoch);
                self.calibration_revision = None;
            }
            Event::Lost | Event::UserSuspend => {
                self.clock = None;
                self.calibration_revision = None;
            }
            Event::ValidationFailed => {
                self.calibration_revision = None;
            }
            Event::Revoke | Event::PairingStarted => {
                self.authorized = false;
                self.clock = None;
                self.calibration_revision = None;
            }
            _ => {}
        }
        self.ramp = match next {
            State::Active => Ramp {
                start: now,
                from: previous_weight,
                to: 1.0,
            },
            // A camera still ramping up must never gain weight on quality loss.
            State::Degraded => Ramp {
                start: now,
                from: previous_weight,
                to: previous_weight.min(config.degraded_weight),
            },
            _ => Ramp {
                start: now,
                from: 0.0,
                to: 0.0,
            },
        };
        self.state = next;
        self.reason = event.reason();
        self.transitioned_at = now;
        Ok(next)
    }
}

/// Dynamic registry counts at one host time; contributing means weight is positive.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Counts {
    pub registered: usize,
    pub connected: usize,
    pub contributing: usize,
}

/// Registry of any number of cameras. Removal never resets another camera.
#[derive(Debug, Default)]
pub struct Registry {
    cameras: BTreeMap<CameraKey, CameraEntry>,
    config: WeightConfig,
}

impl Registry {
    /// Construct a registry with a validated smooth-ramp configuration.
    pub fn new(config: WeightConfig) -> Result<Self, RegistryError> {
        if config.ramp_duration.is_zero()
            || !config.degraded_weight.is_finite()
            || !(0.0..1.0).contains(&config.degraded_weight)
        {
            return Err(RegistryError::InvalidWeightConfig);
        }
        Ok(Self {
            cameras: BTreeMap::new(),
            config,
        })
    }

    /// Register discovery for diagnostics only; this does not start capture.
    pub fn register(&mut self, key: CameraKey, now: HostTime) -> Result<(), RegistryError> {
        if self.cameras.contains_key(&key) {
            return Err(RegistryError::AlreadyRegistered);
        }
        self.cameras.insert(
            key,
            CameraEntry {
                key,
                state: State::Discovered,
                reason: TransitionReason::Discovery,
                transitioned_at: now,
                authorized: false,
                session: None,
                epoch: None,
                clock: None,
                calibration_revision: None,
                ramp: Ramp {
                    start: now,
                    from: 0.0,
                    to: 0.0,
                },
            },
        );
        Ok(())
    }

    /// Apply a trusted lifecycle event atomically, returning the new state.
    pub fn apply(
        &mut self,
        key: CameraKey,
        event: Event,
        now: HostTime,
    ) -> Result<State, RegistryError> {
        self.cameras
            .get_mut(&key)
            .ok_or(RegistryError::UnknownCamera)?
            .transition(event, now, self.config)
    }

    /// Read a record without exposing mutable state or bypassing validation.
    pub fn get(&self, key: CameraKey) -> Option<&CameraEntry> {
        self.cameras.get(&key)
    }

    /// Iterate every camera, including discovery, calibration and disconnected entries.
    pub fn iter(&self) -> impl Iterator<Item = &CameraEntry> {
        self.cameras.values()
    }

    /// Return smooth contribution weight; absent or unvalidated cameras contribute zero.
    pub fn weight(&self, key: CameraKey, now: HostTime) -> f32 {
        self.cameras
            .get(&key)
            .map_or(0.0, |camera| camera.weight(now, self.config))
    }

    /// Count all registered, currently connected, and currently contributing cameras.
    pub fn counts(&self, now: HostTime) -> Counts {
        Counts {
            registered: self.cameras.len(),
            connected: self
                .cameras
                .values()
                .filter(|c| c.state.is_connected())
                .count(),
            contributing: self
                .cameras
                .values()
                .filter(|c| c.weight(now, self.config) > 0.0)
                .count(),
        }
    }

    /// Forget an entry without affecting any other camera.
    pub fn remove(&mut self, key: CameraKey) -> Result<CameraEntry, RegistryError> {
        self.cameras
            .remove(&key)
            .ok_or(RegistryError::UnknownCamera)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::DeviceId;

    fn key(index: u32) -> CameraKey {
        CameraKey {
            device: DeviceId(1),
            index,
        }
    }

    fn evidence(session: u64, epoch: u32) -> ValidationEvidence {
        ValidationEvidence {
            session: SessionId(session),
            epoch: CameraEpoch(epoch),
            clock: ClockId(session),
            calibration_revision: epoch,
            network_validated: true,
            session_validated: true,
            epoch_validated: true,
            clock_validated: true,
            calibration_profile_validated: true,
        }
    }

    fn warm_and_validate(
        registry: &mut Registry,
        camera: CameraKey,
        session: u64,
        epoch: u32,
        now: HostTime,
    ) {
        for (event, state) in [
            (Event::WarmupStarted, State::WarmingUp),
            (Event::FramesFlowing, State::TimeSyncing),
            (
                Event::ClockLocked {
                    clock: ClockId(session),
                },
                State::Calibrating,
            ),
            (
                Event::CalibrationReady { revision: epoch },
                State::Validating,
            ),
            (
                Event::ValidationPassed {
                    evidence: evidence(session, epoch),
                },
                State::Active,
            ),
        ] {
            assert_eq!(registry.weight(camera, now), 0.0);
            assert_eq!(registry.apply(camera, event, now), Ok(state));
        }
    }

    fn activate(registry: &mut Registry, camera: CameraKey, now: HostTime) {
        registry.register(camera, now).expect("discovery");
        assert!(
            !registry
                .get(camera)
                .expect("registered")
                .state()
                .allows_capture()
        );
        assert_eq!(
            registry.apply(camera, Event::PairingStarted, now),
            Ok(State::Pairing)
        );
        assert_eq!(
            registry.apply(
                camera,
                Event::Authorized {
                    session: SessionId(1),
                    epoch: CameraEpoch(1)
                },
                now
            ),
            Ok(State::Authorized)
        );
        warm_and_validate(registry, camera, 1, 1, now);
    }

    #[test]
    fn happy_path_and_smooth_quality_weights() {
        let mut registry = Registry::default();
        activate(&mut registry, key(0), HostTime(0));
        assert_eq!(registry.weight(key(0), HostTime(0)), 0.0);
        assert_eq!(registry.weight(key(0), HostTime(250_000_000)), 0.15625);
        assert_eq!(registry.weight(key(0), HostTime(500_000_000)), 0.5);
        assert_eq!(registry.weight(key(0), HostTime(1_000_000_000)), 1.0);
        registry
            .apply(key(0), Event::QualityDropped, HostTime(1_000_000_000))
            .expect("degrade");
        assert_eq!(registry.weight(key(0), HostTime(1_000_000_000)), 1.0);
        assert_eq!(registry.weight(key(0), HostTime(1_500_000_000)), 0.625);
        assert_eq!(registry.weight(key(0), HostTime(2_000_000_000)), 0.25);
        registry
            .apply(key(0), Event::QualityRecovered, HostTime(2_000_000_000))
            .expect("recover");
        assert_eq!(registry.weight(key(0), HostTime(2_000_000_000)), 0.25);
        assert_eq!(registry.weight(key(0), HostTime(2_500_000_000)), 0.625);
        assert_eq!(registry.weight(key(0), HostTime(3_000_000_000)), 1.0);
        assert_eq!(
            registry.get(key(0)).expect("camera").last_reason(),
            TransitionReason::QualityRecovered
        );
    }

    #[test]
    fn reconnect_repeats_all_gates_and_rejects_stale_evidence() {
        let mut registry = Registry::default();
        activate(&mut registry, key(0), HostTime(0));
        let now = HostTime(2_000_000_000);
        registry
            .apply(key(0), Event::Lost, now)
            .expect("disconnect");
        assert_eq!(registry.weight(key(0), now), 0.0);
        assert_eq!(
            registry.apply(
                key(0),
                Event::Reconnected {
                    session: SessionId(1),
                    epoch: CameraEpoch(1)
                },
                now
            ),
            Err(RegistryError::StaleSession)
        );
        assert_eq!(
            registry.apply(
                key(0),
                Event::Reconnected {
                    session: SessionId(2),
                    epoch: CameraEpoch(0)
                },
                now
            ),
            Err(RegistryError::StaleEpoch)
        );
        assert_eq!(
            registry.apply(
                key(0),
                Event::Reconnected {
                    session: SessionId(2),
                    epoch: CameraEpoch(2)
                },
                now
            ),
            Ok(State::Authorized)
        );
        assert!(
            registry
                .apply(
                    key(0),
                    Event::ValidationPassed {
                        evidence: evidence(2, 2)
                    },
                    now
                )
                .is_err()
        );
        for event in [
            Event::WarmupStarted,
            Event::FramesFlowing,
            Event::ClockLocked { clock: ClockId(2) },
            Event::CalibrationReady { revision: 2 },
        ] {
            registry.apply(key(0), event, now).expect("reconnect gate");
            assert_eq!(registry.weight(key(0), now), 0.0);
        }
        let good = evidence(2, 2);
        let mut invalid = vec![
            evidence(1, 2),
            evidence(2, 1),
            ValidationEvidence {
                clock: ClockId(1),
                ..good
            },
            ValidationEvidence {
                calibration_revision: 1,
                ..good
            },
        ];
        invalid.extend([
            ValidationEvidence {
                network_validated: false,
                ..good
            },
            ValidationEvidence {
                session_validated: false,
                ..good
            },
            ValidationEvidence {
                epoch_validated: false,
                ..good
            },
            ValidationEvidence {
                clock_validated: false,
                ..good
            },
            ValidationEvidence {
                calibration_profile_validated: false,
                ..good
            },
        ]);
        for evidence in invalid {
            assert_eq!(
                registry.apply(key(0), Event::ValidationPassed { evidence }, now),
                Err(RegistryError::IncompleteValidation)
            );
            assert_eq!(
                registry.get(key(0)).expect("camera").state(),
                State::Validating
            );
            assert_eq!(registry.weight(key(0), now), 0.0);
        }
        registry
            .apply(key(0), Event::ValidationPassed { evidence: good }, now)
            .expect("revalidated");
        assert_eq!(registry.weight(key(0), now), 0.0);
        assert_eq!(registry.weight(key(0), HostTime(3_000_000_000)), 1.0);
    }

    #[test]
    fn movement_and_validation_failure_remove_contribution_until_recalibrated() {
        let mut registry = Registry::default();
        activate(&mut registry, key(0), HostTime(0));
        let now = HostTime(2_000_000_000);
        registry
            .apply(key(0), Event::QualityDropped, now)
            .expect("degraded");
        assert_eq!(
            registry.apply(
                key(0),
                Event::GeometryChanged {
                    epoch: CameraEpoch(1)
                },
                now
            ),
            Err(RegistryError::StaleEpoch)
        );
        assert_eq!(
            registry.apply(
                key(0),
                Event::GeometryChanged {
                    epoch: CameraEpoch(2)
                },
                now
            ),
            Ok(State::Recalibrating)
        );
        assert_eq!(registry.weight(key(0), now), 0.0);
        assert!(
            registry
                .apply(key(0), Event::QualityRecovered, now)
                .is_err()
        );
        registry
            .apply(key(0), Event::CalibrationReady { revision: 2 }, now)
            .expect("calibrated");
        assert_eq!(
            registry.apply(key(0), Event::ValidationFailed, now),
            Ok(State::Recalibrating)
        );
        assert_eq!(registry.weight(key(0), now), 0.0);
        registry
            .apply(key(0), Event::CalibrationReady { revision: 3 }, now)
            .expect("retry");
        let e = ValidationEvidence {
            calibration_revision: 3,
            ..evidence(1, 2)
        };
        assert_eq!(
            registry.apply(key(0), Event::ValidationPassed { evidence: e }, now),
            Ok(State::Active)
        );
        assert_eq!(registry.weight(key(0), HostTime(2_500_000_000)), 0.5);
    }

    #[test]
    fn thirty_two_cameras_counts_and_independent_departure() {
        let mut registry = Registry::default();
        for index in 0..32 {
            activate(&mut registry, key(index), HostTime(0));
        }
        let now = HostTime(2_000_000_000);
        assert_eq!(registry.iter().count(), 32);
        assert_eq!(
            registry.counts(now),
            Counts {
                registered: 32,
                connected: 32,
                contributing: 32
            }
        );
        registry.apply(key(0), Event::Lost, now).expect("departure");
        registry
            .apply(key(1), Event::UserSuspend, now)
            .expect("suspend");
        registry.apply(key(2), Event::Revoke, now).expect("revoke");
        registry
            .apply(
                key(3),
                Event::GeometryChanged {
                    epoch: CameraEpoch(2),
                },
                now,
            )
            .expect("move");
        assert_eq!(
            registry.counts(now),
            Counts {
                registered: 32,
                connected: 29,
                contributing: 28
            }
        );
        for index in 4..32 {
            assert_eq!(registry.weight(key(index), now), 1.0);
        }
        registry.remove(key(0)).expect("forget");
        assert_eq!(registry.counts(now).registered, 31);
        assert_eq!(registry.weight(key(32), now), 0.0);
        assert_eq!(
            registry.apply(key(32), Event::Lost, now),
            Err(RegistryError::UnknownCamera)
        );
    }

    #[test]
    fn exits_from_every_state_are_immediate_and_revocation_blocks_reconnect() {
        let mut base = Registry::default();
        activate(&mut base, key(0), HostTime(0));
        let entry = base.get(key(0)).expect("camera").clone();
        for state in [
            State::Discovered,
            State::Pairing,
            State::Authorized,
            State::WarmingUp,
            State::TimeSyncing,
            State::Calibrating,
            State::Validating,
            State::Active,
            State::Degraded,
            State::Recalibrating,
            State::Disconnected,
            State::Suspended,
            State::Rejected,
        ] {
            for (event, next) in [
                (Event::Lost, State::Disconnected),
                (Event::UserSuspend, State::Suspended),
                (Event::Revoke, State::Rejected),
            ] {
                let mut camera = CameraEntry {
                    state,
                    ..entry.clone()
                };
                assert_eq!(
                    camera.transition(event, HostTime(2_000_000_000), WeightConfig::default()),
                    Ok(next)
                );
                assert_eq!(
                    camera.weight(HostTime(i64::MAX), WeightConfig::default()),
                    0.0
                );
            }
        }
        base.apply(key(0), Event::Revoke, HostTime(1))
            .expect("revoke");
        base.apply(key(0), Event::Lost, HostTime(1))
            .expect("lost after revoke");
        assert!(
            base.apply(
                key(0),
                Event::Reconnected {
                    session: SessionId(2),
                    epoch: CameraEpoch(2)
                },
                HostTime(1)
            )
            .is_err()
        );
        base.apply(key(0), Event::UserSuspend, HostTime(1))
            .expect("suspend");
        assert!(
            base.apply(
                key(0),
                Event::Reconnected {
                    session: SessionId(2),
                    epoch: CameraEpoch(2)
                },
                HostTime(1)
            )
            .is_err()
        );
    }

    #[test]
    fn invalid_events_and_times_leave_state_unchanged() {
        let mut registry = Registry::default();
        registry.register(key(0), HostTime(10)).expect("register");
        assert_eq!(
            registry.register(key(0), HostTime(10)),
            Err(RegistryError::AlreadyRegistered)
        );
        for event in [
            Event::WarmupStarted,
            Event::FramesFlowing,
            Event::ClockLocked { clock: ClockId(1) },
            Event::CalibrationReady { revision: 1 },
            Event::ValidationPassed {
                evidence: evidence(1, 1),
            },
            Event::QualityRecovered,
            Event::Reconnected {
                session: SessionId(1),
                epoch: CameraEpoch(1),
            },
        ] {
            assert!(matches!(
                registry.apply(key(0), event, HostTime(11)),
                Err(RegistryError::InvalidTransition { .. })
            ));
        }
        assert_eq!(
            registry.apply(key(0), Event::PairingStarted, HostTime(9)),
            Err(RegistryError::NonMonotonicTime)
        );
        let camera = registry.get(key(0)).expect("camera");
        assert_eq!(camera.state(), State::Discovered);
        assert_eq!(camera.last_reason(), TransitionReason::Discovery);
        assert_eq!(camera.transitioned_at(), HostTime(10));
        assert_eq!(
            registry.counts(HostTime(11)),
            Counts {
                registered: 1,
                connected: 0,
                contributing: 0
            }
        );
    }

    #[test]
    fn configuration_and_host_time_extremes_are_safe() {
        for config in [
            WeightConfig {
                ramp_duration: Duration::ZERO,
                ..WeightConfig::default()
            },
            WeightConfig {
                degraded_weight: f32::NAN,
                ..WeightConfig::default()
            },
            WeightConfig {
                degraded_weight: f32::INFINITY,
                ..WeightConfig::default()
            },
            WeightConfig {
                degraded_weight: -0.1,
                ..WeightConfig::default()
            },
            WeightConfig {
                degraded_weight: 1.0,
                ..WeightConfig::default()
            },
        ] {
            assert_eq!(
                Registry::new(config).err(),
                Some(RegistryError::InvalidWeightConfig)
            );
        }
        let config = WeightConfig {
            ramp_duration: Duration::from_secs(2),
            degraded_weight: 0.1,
        };
        let mut registry = Registry::new(config).expect("configuration");
        activate(&mut registry, key(0), HostTime(i64::MIN));
        assert_eq!(registry.weight(key(0), HostTime(i64::MIN)), 0.0);
        assert_eq!(
            registry.weight(key(0), HostTime(i64::MIN + 1_000_000_000)),
            0.5
        );
        assert_eq!(registry.weight(key(0), HostTime(i64::MAX)), 1.0);
        let mut early = Registry::default();
        activate(&mut early, key(0), HostTime(0));
        early
            .apply(key(0), Event::QualityDropped, HostTime(100_000_000))
            .expect("early degradation");
        let initial = early.weight(key(0), HostTime(100_000_000));
        assert!(initial < 0.25);
        assert!(early.weight(key(0), HostTime(1_100_000_000)) <= initial);
        assert_eq!(early.weight(key(0), HostTime(-1)), initial);
    }
}
