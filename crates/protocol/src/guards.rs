//! Bounded state for one authenticated session; discard it on reconnect.

use crate::{ProtocolError, limits};
use mocap_core::HostTime;
use std::collections::HashMap;

/// Outcome of accepting a sequence, including calibration-invalidating epoch changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SequenceDecision {
    /// First accepted observation for this camera.
    First,
    /// Sequence increased within the existing epoch.
    Advanced,
    /// A newer epoch invalidates the previous camera geometry.
    EpochChanged { previous_epoch: u32 },
}

/// Sequence high-water marks per camera and epoch, scoped to one session/message family.
#[derive(Debug, Default)]
pub struct SequenceGuard {
    cameras: HashMap<u32, (u32, u64)>,
}

impl SequenceGuard {
    /// Accept only increasing sequences; newer epochs restart the sequence space.
    /// Old epochs are rejected, so reordered packets cannot roll back calibration.
    pub fn check(
        &mut self,
        camera_index: u32,
        camera_epoch: u32,
        sequence: u64,
    ) -> Result<SequenceDecision, ProtocolError> {
        let decision = match self.cameras.get(&camera_index) {
            None => {
                if self.cameras.len() >= limits::MAX_CAMERAS {
                    return Err(ProtocolError::StreamLimit);
                }
                SequenceDecision::First
            }
            Some(&(epoch, previous)) => {
                if camera_epoch < epoch {
                    return Err(ProtocolError::StaleEpoch);
                }
                if camera_epoch > epoch {
                    SequenceDecision::EpochChanged {
                        previous_epoch: epoch,
                    }
                } else if sequence > previous {
                    SequenceDecision::Advanced
                } else {
                    return Err(ProtocolError::StaleSequence);
                }
            }
        };
        self.cameras.insert(camera_index, (camera_epoch, sequence));
        Ok(decision)
    }

    /// Clear all high-water marks when the authenticated session changes.
    pub fn reset(&mut self) {
        self.cameras.clear();
    }
}

/// Token bucket for one stream; use host arrival time, never a remote timestamp.
#[derive(Debug, Clone)]
pub struct RateGuard {
    rate_per_second: u32,
    burst: u32,
    tokens: f64,
    last: Option<HostTime>,
}

impl Default for RateGuard {
    fn default() -> Self {
        Self {
            rate_per_second: limits::DEFAULT_MESSAGES_PER_SECOND,
            burst: limits::DEFAULT_BURST,
            tokens: f64::from(limits::DEFAULT_BURST),
            last: None,
        }
    }
}

impl RateGuard {
    /// Configure a positive sustained rate and burst capacity.
    pub fn new(rate_per_second: u32, burst: u32) -> Result<Self, ProtocolError> {
        if rate_per_second == 0 || burst == 0 {
            return Err(ProtocolError::GuardConfig);
        }
        Ok(Self {
            rate_per_second,
            burst,
            tokens: f64::from(burst),
            last: None,
        })
    }

    /// Charge one message. Invoke before decoding, including for invalid messages.
    pub fn check(&mut self, now: HostTime) -> Result<(), ProtocolError> {
        if let Some(last) = self.last {
            let elapsed = i128::from(now.0) - i128::from(last.0);
            if elapsed < 0 {
                return Err(ProtocolError::TimeBackwards);
            }
            self.tokens = (self.tokens + elapsed as f64 * 1e-9 * f64::from(self.rate_per_second))
                .min(f64::from(self.burst));
        }
        self.last = Some(now);
        if self.tokens < 1.0 {
            return Err(ProtocolError::RateLimited);
        }
        self.tokens -= 1.0;
        Ok(())
    }
}

/// Device time guard for one camera/epoch/clock and message family.
#[derive(Debug, Clone)]
pub struct TimeJumpGuard {
    max_forward_ns: i64,
    previous: Option<i64>,
}

impl Default for TimeJumpGuard {
    fn default() -> Self {
        Self {
            max_forward_ns: limits::DEFAULT_MAX_TIME_JUMP_NS,
            previous: None,
        }
    }
}

impl TimeJumpGuard {
    /// Configure the largest accepted device timestamp increment.
    pub fn new(max_forward_ns: i64) -> Result<Self, ProtocolError> {
        if max_forward_ns <= 0 {
            return Err(ProtocolError::GuardConfig);
        }
        Ok(Self {
            max_forward_ns,
            previous: None,
        })
    }

    /// Reject jumps without replacing the last accepted timestamp.
    pub fn check(&mut self, timestamp_ns: i64) -> Result<(), ProtocolError> {
        if let Some(previous) = self.previous {
            let delta = i128::from(timestamp_ns) - i128::from(previous);
            if delta < 0 {
                return Err(ProtocolError::TimeBackwards);
            }
            if delta > i128::from(self.max_forward_ns) {
                return Err(ProtocolError::TimeJump);
            }
        }
        self.previous = Some(timestamp_ns);
        Ok(())
    }

    /// Reset only after the caller validates a new session, camera epoch or clock.
    pub fn reset(&mut self) {
        self.previous = None;
    }
}
