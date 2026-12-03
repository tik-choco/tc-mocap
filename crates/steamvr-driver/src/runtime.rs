use crate::pose::{RawFrame, TrackerSample};
use mocap_steamvr_link::{
    DeviceFrame, DeviceSlot, Entry, MAX_DATAGRAM, Message, Pose, Quality, SequenceGuard,
    TrackerFrame, TrackerSlot, decode, encode,
};
use std::hash::{BuildHasher, RandomState};
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime};

const TRACKERS: [TrackerSlot; 3] = [
    TrackerSlot::Hip,
    TrackerSlot::LeftFoot,
    TrackerSlot::RightFoot,
];
const FRESH_FOR: Duration = Duration::from_millis(300);
const CONNECTED_FOR: Duration = Duration::from_secs(2);
const READ_TIMEOUT: Duration = Duration::from_millis(100);
const MIN_SEND_INTERVAL: Duration = Duration::from_nanos(1_000_000_000u64.div_ceil(120));
const DRIVER_VERSION: u32 = 1;

#[derive(Default)]
struct TrackerState {
    sequence: SequenceGuard,
    received: Option<Instant>,
    poses: [Option<Pose>; TRACKERS.len()],
}

impl TrackerState {
    fn accept(&mut self, frame: TrackerFrame, at: Instant) {
        if !self.sequence.accept(frame.session, frame.seq) {
            return;
        }
        self.poses = [None; TRACKERS.len()];
        for entry in frame.trackers {
            if entry.quality != Quality::Lost
                && let Some(pose) = self.poses.get_mut(entry.slot as usize)
            {
                *pose = entry.pose;
            }
        }
        self.received = Some(at);
    }

    fn snapshot(&self, now: Instant) -> [TrackerSample; TRACKERS.len()] {
        let age = self.received.map(|at| now.saturating_duration_since(at));
        let connected = age.is_some_and(|age| age <= CONNECTED_FOR);
        let fresh = age.is_some_and(|age| age <= FRESH_FOR);
        self.poses
            .map(|pose| TrackerSample::new(pose.filter(|_| fresh), connected))
    }

    fn ack_session(&self) -> u64 {
        self.sequence.session().unwrap_or(0)
    }
}

struct DeviceFrames {
    start: Instant,
    session: u64,
    next_seq: u32,
    last_send: Option<Instant>,
}

impl DeviceFrames {
    fn new(start: Instant) -> Self {
        let session = RandomState::new()
            .hash_one((SystemTime::now(), std::process::id()))
            .max(1);
        Self {
            start,
            session,
            next_seq: 0,
            last_send: None,
        }
    }

    fn build(&mut self, now: Instant, ack_session: u64, raw: &RawFrame) -> Option<DeviceFrame> {
        if self
            .last_send
            .is_some_and(|last| now.duration_since(last) < MIN_SEND_INTERVAL)
        {
            return None;
        }
        self.last_send = Some(now);
        let seq = self.next_seq;
        self.next_seq = seq.wrapping_add(1);
        Some(DeviceFrame {
            session: self.session,
            seq,
            ack_session,
            driver_version: DRIVER_VERSION,
            driver_time_ns: u64::try_from(now.duration_since(self.start).as_nanos())
                .unwrap_or(u64::MAX),
            devices: entries(DeviceSlot::ALL, raw.devices),
            echoes: entries(TRACKERS, raw.echoes),
        })
    }
}

fn entries<S>(slots: [S; 3], poses: [crate::pose::RawPose; 3]) -> Vec<Entry<S>> {
    slots
        .into_iter()
        .zip(poses)
        .map(|(slot, raw)| {
            let pose = raw.pose();
            let quality = if pose.is_some() {
                Quality::Good
            } else {
                Quality::Lost
            };
            Entry {
                slot,
                quality,
                pose,
            }
        })
        .collect()
}

fn is_loopback(source: SocketAddr) -> bool {
    source.ip().is_loopback()
}

fn receive(socket: UdpSocket, trackers: &Mutex<TrackerState>, stop: &AtomicBool) {
    // Read the whole IPv4 datagram so oversized messages are rejected without
    // relying on platform-specific truncation or WSAEMSGSIZE behavior.
    let mut datagram = [0; 65_535];
    while !stop.load(Ordering::Relaxed) {
        let (length, source) = match socket.recv_from(&mut datagram) {
            Ok(received) => received,
            Err(err)
                if matches!(
                    err.kind(),
                    io::ErrorKind::TimedOut
                        | io::ErrorKind::WouldBlock
                        | io::ErrorKind::Interrupted
                        | io::ErrorKind::ConnectionReset
                        | io::ErrorKind::ConnectionRefused
                ) =>
            {
                continue;
            }
            Err(_) => break,
        };
        let received = Instant::now();
        if is_loopback(source)
            && let Ok(Message::Tracker(frame)) = decode(&datagram[..length])
        {
            trackers
                .lock()
                .unwrap_or_else(|err| err.into_inner())
                .accept(frame, received);
        }
    }
}

pub(crate) struct Runtime {
    socket: UdpSocket,
    app_address: SocketAddrV4,
    trackers: Arc<Mutex<TrackerState>>,
    frames: DeviceFrames,
    packet: Vec<u8>,
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

impl Runtime {
    pub(crate) fn start(driver_port: u16, app_port: u16) -> io::Result<Self> {
        let start = Instant::now();
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, driver_port))?;
        socket.set_read_timeout(Some(READ_TIMEOUT))?;
        socket.set_write_timeout(Some(Duration::from_millis(1)))?;
        let receiver = socket.try_clone()?;
        let trackers = Arc::new(Mutex::new(TrackerState::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let frames = DeviceFrames::new(start);
        let packet = Vec::with_capacity(MAX_DATAGRAM);
        let worker = {
            let trackers = Arc::clone(&trackers);
            let stop = Arc::clone(&stop);
            thread::Builder::new()
                .name("tc_mocap_udp".into())
                .spawn(move || receive(receiver, &trackers, &stop))?
        };
        Ok(Self {
            socket,
            app_address: SocketAddrV4::new(Ipv4Addr::LOCALHOST, app_port),
            trackers,
            frames,
            packet,
            stop,
            worker: Some(worker),
        })
    }

    #[cfg(all(windows, target_env = "msvc"))]
    pub(crate) fn snapshot(&self) -> [TrackerSample; TRACKERS.len()] {
        self.trackers
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .snapshot(Instant::now())
    }

    pub(crate) fn send(&mut self, raw: &RawFrame) {
        let ack_session = self
            .trackers
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .ack_session();
        if let Some(frame) = self.frames.build(Instant::now(), ack_session, raw)
            && encode(&Message::Device(frame), &mut self.packet).is_ok()
        {
            let _ = self.socket.send_to(&self.packet, self.app_address);
        }
    }
}

impl Drop for Runtime {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pose::RawPose;

    fn tracker_frame(session: u64, seq: u32) -> TrackerFrame {
        let hip = Entry {
            slot: TrackerSlot::Hip,
            quality: Quality::Degraded,
            pose: Some(Pose {
                position: [0.2, 1.0, -0.3],
                ..Pose::IDENTITY
            }),
        };
        TrackerFrame {
            session,
            seq,
            trackers: vec![hip],
        }
    }

    fn raw_frame() -> RawFrame {
        let sample = RawPose {
            matrix: [
                [1.0, 0.0, 0.0, 0.2],
                [0.0, 1.0, 0.0, 1.0],
                [0.0, 0.0, 1.0, -0.3],
            ],
            valid: 1,
        };
        RawFrame {
            devices: [sample, RawPose::default(), RawPose::default()],
            echoes: [sample, RawPose::default(), RawPose::default()],
        }
    }

    #[test]
    fn tracker_freshness_and_connection_are_bounded() {
        let at = Instant::now();
        let mut state = TrackerState::default();
        assert_eq!(state.snapshot(at)[0].connected, 0);
        state.accept(tracker_frame(7, 1), at);
        let [hip, left, right] = state.snapshot(at + FRESH_FOR);
        assert_eq!((hip.valid, hip.connected), (1, 1));
        assert_eq!(hip.position, [0.2, 1.0, -0.3]);
        assert_eq!((left.valid, right.valid), (0, 0));
        let hip = state.snapshot(at + FRESH_FOR + Duration::from_nanos(1))[0];
        assert_eq!((hip.valid, hip.connected), (0, 1));
        assert_eq!(hip.position, Pose::IDENTITY.position);
        assert_eq!(state.snapshot(at + CONNECTED_FOR)[0].connected, 1);
        assert_eq!(
            state.snapshot(at + CONNECTED_FOR + Duration::from_nanos(1))[0].connected,
            0
        );
    }

    #[test]
    fn latest_frame_clears_missing_and_lost_entries_and_restarts_sequence() {
        let at = Instant::now();
        let mut state = TrackerState::default();
        let mut frame = tracker_frame(7, u32::MAX);
        frame.trackers.push(Entry {
            slot: TrackerSlot::LeftFoot,
            quality: Quality::Good,
            pose: Some(Pose::IDENTITY),
        });
        state.accept(frame, at);
        assert_eq!(state.snapshot(at)[1].valid, 1);

        let mut frame = tracker_frame(7, 0);
        frame.trackers[0].quality = Quality::Lost;
        frame.trackers.push(Entry {
            slot: TrackerSlot::RightFoot,
            quality: Quality::Good,
            pose: None,
        });
        state.accept(frame, at);
        state.accept(tracker_frame(7, u32::MAX), at + FRESH_FOR);
        state.accept(tracker_frame(7, 0), at + FRESH_FOR);
        assert!(
            state
                .snapshot(at + FRESH_FOR)
                .iter()
                .all(|sample| sample.valid == 0)
        );
        assert_eq!(
            state.snapshot(at + CONNECTED_FOR + Duration::from_nanos(1))[0].connected,
            0
        );
        assert_eq!(state.ack_session(), 7);

        state.accept(tracker_frame(9, 0), at + CONNECTED_FOR);
        assert_eq!(state.ack_session(), 9);
        assert_eq!(state.snapshot(at + CONNECTED_FOR)[0].valid, 1);
    }

    #[test]
    fn device_frames_use_driver_clock_sequence_ack_and_rate_limit() {
        let at = Instant::now();
        let mut frames = DeviceFrames::new(at);
        let mut trackers = TrackerState::default();
        let raw = raw_frame();
        let first = frames.build(at, trackers.ack_session(), &raw).unwrap();
        assert_ne!(first.session, 0);
        assert_eq!(
            (
                first.seq,
                first.ack_session,
                first.driver_time_ns,
                first.driver_version
            ),
            (0, 0, 0, 1)
        );
        assert_eq!(first.devices[0].quality, Quality::Good);
        assert_eq!(first.devices[1].quality, Quality::Lost);
        assert_eq!(first.devices[1].pose, None);
        assert_eq!(first.echoes[0].slot, TrackerSlot::Hip);
        assert_eq!(first.echoes[0].pose, first.devices[0].pose);

        assert!(
            frames
                .build(at + MIN_SEND_INTERVAL - Duration::from_nanos(1), 0, &raw)
                .is_none()
        );
        trackers.accept(tracker_frame(12, 2), at + MIN_SEND_INTERVAL);
        let second = frames
            .build(at + MIN_SEND_INTERVAL, trackers.ack_session(), &raw)
            .unwrap();
        assert_eq!(second.session, first.session);
        assert_eq!(
            (second.seq, second.ack_session, second.driver_time_ns),
            (1, 12, 8_333_334)
        );
    }

    #[test]
    fn udp_round_trip_uses_loopback_and_accepts_only_tracker_messages() {
        let app = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let timeout = Duration::from_secs(2);
        app.set_read_timeout(Some(timeout)).unwrap();
        let mut driver = Runtime::start(0, app.local_addr().unwrap().port()).unwrap();
        let driver_address = driver.socket.local_addr().unwrap();
        assert_eq!(
            driver_address.ip(),
            std::net::IpAddr::V4(Ipv4Addr::LOCALHOST)
        );

        let raw = raw_frame();
        driver.send(&raw);
        let mut bytes = [0; MAX_DATAGRAM];
        let (len, source) = app.recv_from(&mut bytes).unwrap();
        assert_eq!(source, driver_address);
        let Message::Device(initial) = decode(&bytes[..len]).unwrap() else {
            panic!("expected DeviceFrame")
        };
        assert_eq!(initial.ack_session, 0);
        app.send_to(&bytes[..len], driver_address).unwrap();
        app.send_to(&[0; MAX_DATAGRAM + 1], driver_address).unwrap();

        let tracker = tracker_frame(25, 1);
        let mut tracker_bytes = Vec::new();
        encode(&Message::Tracker(tracker.clone()), &mut tracker_bytes).unwrap();
        app.send_to(&tracker_bytes, driver_address).unwrap();
        let deadline = Instant::now() + timeout;
        // Check the accepted state directly so a slow test runner cannot confuse
        // frame arrival with the independently tested freshness timeout.
        loop {
            let state = driver.trackers.lock().unwrap();
            if state.ack_session() == tracker.session {
                assert_eq!(state.poses[0], tracker.trackers[0].pose);
                break;
            }
            assert_eq!(state.ack_session(), 0);
            drop(state);
            assert!(Instant::now() < deadline, "tracker frame did not arrive");
            thread::sleep(Duration::from_millis(1));
        }
        thread::sleep(MIN_SEND_INTERVAL);
        driver.send(&raw);
        let (len, source) = app.recv_from(&mut bytes).unwrap();
        assert_eq!(source, driver_address);
        let Message::Device(reply) = decode(&bytes[..len]).unwrap() else {
            panic!("expected DeviceFrame")
        };
        assert_eq!(reply.ack_session, tracker.session);
        assert_eq!(reply.seq, initial.seq + 1);
        assert_eq!(reply.devices[0].pose, tracker.trackers[0].pose);
        assert_eq!(reply.echoes[0].pose, tracker.trackers[0].pose);

        drop(driver);
        assert!(UdpSocket::bind(driver_address).is_ok());
    }

    #[test]
    fn non_loopback_udp_sources_are_rejected() {
        assert!(is_loopback("127.0.0.1:39571".parse().unwrap()));
        assert!(is_loopback("127.0.0.2:39571".parse().unwrap()));
        assert!(!is_loopback("192.0.2.1:39571".parse().unwrap()));
        assert!(!is_loopback("0.0.0.0:39571".parse().unwrap()));
    }
}
