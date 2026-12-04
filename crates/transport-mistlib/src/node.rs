use std::collections::{HashSet, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use bytes::Bytes;
use serde_json::Value;
use tokio::sync::{Notify, mpsc, oneshot};

use crate::config::validate_id;
use crate::{Delivery, MistlibConfig, MistlibError, verify_effective_config};

const QUEUE_CAPACITY: usize = 32;
const EVENT_CAPACITY: usize = 128;
const SEND_TIMEOUT: Duration = Duration::from_secs(5);
static RUNNING: AtomicBool = AtomicBool::new(false);

/// Local transport lifecycle; upstream does not expose relay connection status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignalingState {
    /// The room exists locally; this does not attest to a live signaling relay.
    RoomJoined,
    AllConnectionsLost,
    /// No direct peer appeared within the local connection deadline.
    PeerConnectionTimeout,
    EventQueueOverflow,
    Stopped,
}

/// Unauthenticated transport events. Debug deliberately omits message bytes.
#[derive(Clone)]
pub enum RawEvent {
    /// Internal lifecycle barrier emitted only after the old room has been torn down.
    #[doc(hidden)]
    RoomReinitialized,
    PeerConnected {
        peer_id: String,
    },
    PeerDisconnected {
        peer_id: String,
    },
    /// Upstream omits inbound channel mode. `delivery` is None, never guessed.
    Message {
        peer_id: String,
        delivery: Option<Delivery>,
        bytes: Bytes,
    },
    Signaling {
        state: SignalingState,
    },
}

impl std::fmt::Debug for RawEvent {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::RoomReinitialized => f.write_str("RoomReinitialized"),
            Self::PeerConnected { .. } => f.write_str("PeerConnected"),
            Self::PeerDisconnected { .. } => f.write_str("PeerDisconnected"),
            Self::Message {
                delivery, bytes, ..
            } => f
                .debug_struct("Message")
                .field("delivery", delivery)
                .field("byte_count", &bytes.len())
                .finish(),
            Self::Signaling { state } => f.debug_struct("Signaling").field("state", state).finish(),
        }
    }
}

struct Lease;
impl Lease {
    fn acquire() -> Result<Self, MistlibError> {
        RUNNING
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .map_err(|_| MistlibError::AlreadyRunning)?;
        Ok(Self)
    }
}
impl Drop for Lease {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Release);
    }
}

struct SendRequest {
    peer: String,
    delivery: Delivery,
    bytes: Bytes,
    result: oneshot::Sender<Result<(), MistlibError>>,
}

#[derive(Default)]
struct SendQueue {
    reliable: VecDeque<SendRequest>,
    unreliable: VecDeque<SendRequest>,
}

impl SendQueue {
    fn push(&mut self, request: SendRequest) -> Result<(), MistlibError> {
        match request.delivery {
            Delivery::Reliable => {
                if self.reliable.len() >= QUEUE_CAPACITY {
                    return Err(MistlibError::QueueFull);
                }
                self.reliable.push_back(request);
            }
            Delivery::Unreliable => {
                if self.unreliable.len() >= QUEUE_CAPACITY
                    && let Some(old) = self.unreliable.pop_front()
                {
                    let _ = old.result.send(Err(MistlibError::Superseded));
                }
                self.unreliable.push_back(request);
            }
        }
        Ok(())
    }
    fn pop(&mut self, reliable_turn: bool) -> Option<SendRequest> {
        if reliable_turn {
            self.reliable
                .pop_front()
                .or_else(|| self.unreliable.pop_front())
        } else {
            self.unreliable
                .pop_front()
                .or_else(|| self.reliable.pop_front())
        }
    }
    fn stop(&mut self) {
        for request in self.reliable.drain(..).chain(self.unreliable.drain(..)) {
            let _ = request.result.send(Err(MistlibError::Stopped));
        }
    }
}

#[derive(Default)]
struct Shared {
    queue: Mutex<SendQueue>,
    wake: Notify,
    stopped: AtomicBool,
    overflow: AtomicBool,
}

struct Inbound {
    kind: u32,
    peer: String,
    bytes: Vec<u8>,
}
struct Ingress {
    room: String,
    tx: mpsc::Sender<Inbound>,
    shared: Arc<Shared>,
}
static INGRESS: Mutex<Option<Ingress>> = Mutex::new(None);

// The v2 callback supplies room scoping; the safe raw handler does not.
// SAFETY: mistlib owns all ptr/len pairs for the duration of this callback.
unsafe extern "C" fn callback(
    kind: u32,
    room_ptr: *const u8,
    room_len: usize,
    peer_ptr: *const u8,
    peer_len: usize,
    data_ptr: *const u8,
    data_len: usize,
) {
    if room_len > 128 || peer_len > 128 || data_len > 65536 {
        return;
    }
    if !matches!(
        kind,
        mistlib::EVENT_RAW
            | mistlib::EVENT_PEER_CONNECTED
            | mistlib::EVENT_PEER_DISCONNECTED
            | mistlib::EVENT_ALL_CONNECTIONS_LOST
    ) {
        return;
    }
    let Ok(guard) = INGRESS.lock() else { return };
    let Some(ingress) = guard.as_ref() else {
        return;
    };
    if ingress.shared.stopped.load(Ordering::Acquire) {
        return;
    }
    let room = unsafe { std::slice::from_raw_parts(room_ptr, room_len) };
    if room != ingress.room.as_bytes() {
        return;
    }
    let peer_bytes = unsafe { std::slice::from_raw_parts(peer_ptr, peer_len) };
    let Ok(peer) = std::str::from_utf8(peer_bytes) else {
        return;
    };
    let bytes = if data_len == 0 {
        Vec::new()
    } else {
        unsafe { std::slice::from_raw_parts(data_ptr, data_len) }.to_vec()
    };
    let inbound = Inbound {
        kind,
        peer: peer.to_owned(),
        bytes,
    };
    if ingress.tx.try_send(inbound).is_err() {
        ingress.shared.overflow.store(true, Ordering::Release);
        ingress.shared.wake.notify_one();
    }
}

/// One process-global mistlib instance, with bounded queues and explicit unicast.
/// Owns a dedicated thread so upstream sync APIs never nest a Tokio runtime.
pub struct MistlibNode {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
    local_peer_id: String,
    room_id: String,
}

impl MistlibNode {
    /// Starts Nostr signaling and creates one room. Relay connectivity is unverified.
    pub fn start(
        config: MistlibConfig,
        local_peer_id: String,
        room_id: String,
    ) -> Result<(Self, mpsc::Receiver<RawEvent>), MistlibError> {
        let json = config.config_json()?;
        Self::start_json(json, local_peer_id, room_id)
    }

    /// Offline diagnostic entry point; can only connect to a numeric loopback port.
    #[doc(hidden)]
    pub fn start_loopback_test(
        config: MistlibConfig,
        local_peer_id: String,
        room_id: String,
        port: u16,
    ) -> Result<(Self, mpsc::Receiver<RawEvent>), MistlibError> {
        Self::start_json(config.loopback_test_config(port)?, local_peer_id, room_id)
    }

    fn start_json(
        json: Value,
        local_peer_id: String,
        room_id: String,
    ) -> Result<(Self, mpsc::Receiver<RawEvent>), MistlibError> {
        validate_id(&local_peer_id)?;
        validate_id(&room_id)?;
        let lease = Lease::acquire()?;
        let shared = Arc::new(Shared::default());
        let (event_tx, event_rx) = mpsc::channel(EVENT_CAPACITY);
        let (ready_tx, ready_rx) = std::sync::mpsc::sync_channel(1);
        let thread_shared = shared.clone();
        let peer = local_peer_id.clone();
        let room = room_id.clone();
        let thread = std::thread::Builder::new()
            .name("mocap-mistlib".into())
            .spawn(move || {
                let _lease = lease;
                let result =
                    run_thread(json, peer, room, thread_shared.clone(), event_tx, ready_tx);
                thread_shared.stopped.store(true, Ordering::Release);
                thread_shared
                    .queue
                    .lock()
                    .expect("send queue poisoned")
                    .stop();
                if result.is_err() {
                    thread_shared.wake.notify_waiters();
                }
            })
            .map_err(|_| MistlibError::Runtime)?;
        match ready_rx.recv().map_err(|_| MistlibError::Runtime)? {
            Ok(()) => Ok((
                Self {
                    shared,
                    thread: Some(thread),
                    local_peer_id,
                    room_id,
                },
                event_rx,
            )),
            Err(error) => {
                let _ = thread.join();
                Err(error)
            }
        }
    }

    /// Returns a public, unauthenticated signaling identifier.
    pub fn local_peer_id(&self) -> &str {
        &self.local_peer_id
    }
    /// Returns the dedicated room identifier, not an authentication secret.
    pub fn room_id(&self) -> &str {
        &self.room_id
    }

    /// Queues a unicast and waits for the upstream enqueue result, not a peer ACK.
    /// Reliable queue overflow errors immediately; stale Unreliable sends report Superseded.
    pub async fn send(
        &self,
        peer_id: &str,
        delivery: Delivery,
        bytes: Bytes,
    ) -> Result<(), MistlibError> {
        validate_id(peer_id)?;
        if peer_id == self.local_peer_id {
            return Err(MistlibError::UnknownPeer);
        }
        if bytes.len() > 65536 {
            return Err(MistlibError::TooLarge);
        }
        let (result, rx) = oneshot::channel();
        {
            let mut queue = self
                .shared
                .queue
                .lock()
                .map_err(|_| MistlibError::Runtime)?;
            if self.shared.stopped.load(Ordering::Acquire) {
                return Err(MistlibError::Stopped);
            }
            queue.push(SendRequest {
                peer: peer_id.into(),
                delivery,
                bytes,
                result,
            })?;
        }
        self.shared.wake.notify_one();
        rx.await.map_err(|_| MistlibError::Stopped)?
    }

    /// Leaves the room, closes connections/signaling, and releases the singleton.
    /// Process-wide upstream runtime, empty storage engine and idle workers persist.
    pub fn shutdown(&mut self) -> Result<(), MistlibError> {
        self.shared.stopped.store(true, Ordering::Release);
        self.shared.wake.notify_one();
        if let Some(thread) = self.thread.take() {
            thread.join().map_err(|_| MistlibError::Runtime)?;
        }
        Ok(())
    }
}
impl Drop for MistlibNode {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}

fn run_thread(
    json: Value,
    peer: String,
    room: String,
    shared: Arc<Shared>,
    events: mpsc::Sender<RawEvent>,
    ready: std::sync::mpsc::SyncSender<Result<(), MistlibError>>,
) -> Result<(), MistlibError> {
    if !mistlib::get_room_connections().is_empty() {
        let _ = ready.send(Err(MistlibError::AlreadyRunning));
        return Err(MistlibError::AlreadyRunning);
    }
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(_) => {
            let _ = ready.send(Err(MistlibError::Runtime));
            return Err(MistlibError::Runtime);
        }
    };
    let initialized = mistlib::init_with_config(peer, json.to_string().as_bytes());
    if !initialized {
        let _ = ready.send(Err(MistlibError::Config));
        return Err(MistlibError::Config);
    }
    let effective = serde_json::from_str(&mistlib::get_config())
        .map_err(|_| MistlibError::EffectiveConfigMismatch)
        .and_then(|effective| verify_effective_config(&json, &effective));
    if let Err(error) = effective {
        let _ = ready.send(Err(error));
        mistlib::shutdown();
        return Err(error);
    }
    let (tx, rx) = mpsc::channel(EVENT_CAPACITY);
    *INGRESS.lock().expect("ingress poisoned") = Some(Ingress {
        room: room.clone(),
        tx,
        shared: shared.clone(),
    });
    mistlib::register_event_callback_v2(callback);
    mistlib::join_room(room.clone());
    let joined = runtime.block_on(async {
        tokio::time::timeout(Duration::from_secs(5), async {
            loop {
                if mistlib::get_room_connections_async()
                    .await
                    .iter()
                    .any(|(r, _)| r == &room)
                {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        })
        .await
    });
    if joined.is_err() {
        let _ = ready.send(Err(MistlibError::JoinTimeout));
    } else if ready.send(Ok(())).is_ok() {
        runtime.block_on(pump(&room, &shared, events, rx));
    }
    shared.stopped.store(true, Ordering::Release);
    *INGRESS.lock().expect("ingress poisoned") = None;
    // Called outside Tokio: upstream then blocks until teardown really completes.
    mistlib::leave_room_id(room);
    mistlib::shutdown();
    Ok(())
}

async fn direct_peers(room: &str) -> HashSet<String> {
    mistlib::get_room_connections_async()
        .await
        .into_iter()
        .find(|(r, _)| r == room)
        .map(|(_, peers)| {
            peers
                .into_iter()
                .filter(|(_, state)| state == "connected")
                .map(|(peer, _)| peer)
                .collect()
        })
        .unwrap_or_default()
}

fn map_event(event: Inbound, peers: &HashSet<String>) -> Option<RawEvent> {
    match event.kind {
        mistlib::EVENT_PEER_CONNECTED if peers.contains(&event.peer) => {
            Some(RawEvent::PeerConnected {
                peer_id: event.peer,
            })
        }
        mistlib::EVENT_PEER_DISCONNECTED => Some(RawEvent::PeerDisconnected {
            peer_id: event.peer,
        }),
        mistlib::EVENT_RAW if peers.contains(&event.peer) && event.bytes.len() <= 65536 => {
            Some(RawEvent::Message {
                peer_id: event.peer,
                delivery: None,
                bytes: Bytes::from(event.bytes),
            })
        }
        mistlib::EVENT_ALL_CONNECTIONS_LOST => Some(RawEvent::Signaling {
            state: SignalingState::AllConnectionsLost,
        }),
        _ => None,
    }
}

async fn pump(
    room: &str,
    shared: &Shared,
    events: mpsc::Sender<RawEvent>,
    mut rx: mpsc::Receiver<Inbound>,
) {
    let _ = events.try_send(RawEvent::Signaling {
        state: SignalingState::RoomJoined,
    });
    let mut reliable_turn = true;
    let mut last_connected = tokio::time::Instant::now();
    loop {
        if shared.stopped.load(Ordering::Acquire) || events.is_closed() {
            break;
        }
        if shared.overflow.load(Ordering::Acquire) {
            // Fail the whole session instead of hiding a lost Reliable record.
            let _ = tokio::time::timeout(
                SEND_TIMEOUT,
                events.send(RawEvent::Signaling {
                    state: SignalingState::EventQueueOverflow,
                }),
            )
            .await;
            break;
        }
        if direct_peers(room).await.is_empty() {
            if last_connected.elapsed() > Duration::from_secs(30) {
                let _ = events.try_send(RawEvent::Signaling {
                    state: SignalingState::PeerConnectionTimeout,
                });
                break;
            }
        } else {
            last_connected = tokio::time::Instant::now();
        }
        let request = shared
            .queue
            .lock()
            .expect("send queue poisoned")
            .pop(reliable_turn);
        if let Some(request) = request {
            reliable_turn = !reliable_turn;
            let result = if !direct_peers(room).await.contains(&request.peer) {
                Err(MistlibError::UnknownPeer)
            } else {
                let method = match request.delivery {
                    Delivery::Reliable => mistlib::DELIVERY_RELIABLE,
                    Delivery::Unreliable => mistlib::DELIVERY_UNRELIABLE,
                };
                match tokio::time::timeout(
                    SEND_TIMEOUT,
                    mistlib::send_message_direct(request.peer, request.bytes.to_vec(), method),
                )
                .await
                {
                    Ok(Ok(())) => Ok(()),
                    _ => Err(MistlibError::SendFailed),
                }
            };
            let _ = request.result.send(result);
        }
        tokio::select! {
            biased;
            event = rx.recv() => {
                let Some(event) = event else { break };
                if let Some(event) = map_event(event, &direct_peers(room).await)
                    && events.try_send(event).is_err()
                { shared.overflow.store(true, Ordering::Release); }
            }
            _ = shared.wake.notified() => {},
            _ = tokio::time::sleep(Duration::from_millis(10)) => {},
        }
    }
    let _ = events.try_send(RawEvent::Signaling {
        state: SignalingState::Stopped,
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(
        n: u8,
        delivery: Delivery,
    ) -> (SendRequest, oneshot::Receiver<Result<(), MistlibError>>) {
        let (result, rx) = oneshot::channel();
        (
            SendRequest {
                peer: "peer".into(),
                bytes: Bytes::from(vec![n]),
                delivery,
                result,
            },
            rx,
        )
    }

    #[test]
    fn queues_evict_oldest_unreliable_and_reject_reliable() {
        let mut queue = SendQueue::default();
        let mut receipts = Vec::new();
        for n in 0..QUEUE_CAPACITY as u8 {
            let (r, rx) = request(n, Delivery::Unreliable);
            queue.push(r).unwrap();
            receipts.push(rx);
            queue.push(request(n, Delivery::Reliable).0).unwrap();
        }
        queue.push(request(255, Delivery::Unreliable).0).unwrap();
        assert_eq!(
            receipts[0].try_recv().unwrap(),
            Err(MistlibError::Superseded)
        );
        assert_eq!(queue.unreliable.front().unwrap().bytes[0], 1);
        assert_eq!(
            queue.push(request(255, Delivery::Reliable).0),
            Err(MistlibError::QueueFull)
        );
        assert_eq!(queue.pop(true).unwrap().bytes[0], 0);
        assert_eq!(queue.pop(false).unwrap().bytes[0], 1);
        queue.stop();
        assert_eq!(receipts[2].try_recv().unwrap(), Err(MistlibError::Stopped));
    }

    #[test]
    fn events_require_direct_neighbours_and_do_not_expose_overlay_control() {
        let peers = HashSet::from(["peer".into()]);
        let event = |kind, peer: &str, bytes: Vec<u8>| Inbound {
            kind,
            peer: peer.into(),
            bytes,
        };
        assert!(matches!(
            map_event(event(mistlib::EVENT_PEER_CONNECTED, "peer", vec![]), &peers),
            Some(RawEvent::PeerConnected { .. })
        ));
        assert!(matches!(
            map_event(
                event(mistlib::EVENT_PEER_DISCONNECTED, "peer", vec![]),
                &HashSet::new()
            ),
            Some(RawEvent::PeerDisconnected { .. })
        ));
        assert!(map_event(event(mistlib::EVENT_RAW, "stranger", vec![1]), &peers).is_none());
        assert!(map_event(event(mistlib::EVENT_OVERLAY, "peer", vec![1]), &peers).is_none());
        assert!(map_event(event(mistlib::EVENT_RAW, "peer", vec![0; 65537]), &peers).is_none());
        let mapped = map_event(
            event(mistlib::EVENT_RAW, "peer", b"private-data".to_vec()),
            &peers,
        )
        .unwrap();
        assert!(matches!(mapped, RawEvent::Message { delivery: None, .. }));
        assert!(!format!("{mapped:?}").contains("private-data"));
    }

    #[test]
    fn process_lease_is_exclusive_and_reusable() {
        let first = Lease::acquire().unwrap();
        assert!(matches!(
            Lease::acquire(),
            Err(MistlibError::AlreadyRunning)
        ));
        drop(first);
        drop(Lease::acquire().unwrap());
    }
}
