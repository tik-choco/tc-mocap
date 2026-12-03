use mocap_core::{DETAIL_COUNT, DetailObservation2D, HostTime, Pose2DObservation};

/// Latest accepted detail frame; independent of body interpolation and allocation-free.
pub(super) struct DetailFrame {
    pub time: Option<HostTime>,
    pub uncertainty_s: f64,
    pub points: [Option<DetailObservation2D>; DETAIL_COUNT],
}

impl Default for DetailFrame {
    fn default() -> Self {
        Self {
            time: None,
            uncertainty_s: 0.0,
            points: [None; DETAIL_COUNT],
        }
    }
}

impl DetailFrame {
    pub fn update(&mut self, observation: &Pose2DObservation) {
        if self.time.is_some_and(|old| old >= observation.frame_time) {
            return;
        }
        self.time = Some(observation.frame_time);
        self.uncertainty_s = observation.frame_time_uncertainty_ns as f64 * 1e-9;
        self.points.fill(None);
        for point in &observation.details {
            if !point.u.is_finite()
                || !point.v.is_finite()
                || !point.score.is_finite()
                || point.score <= 0.0
                || point.score > 1.0
            {
                continue;
            }
            let slot = &mut self.points[point.point.index()];
            if slot.is_none_or(|old| old.score < point.score) {
                *slot = Some(*point);
            }
        }
    }
}
