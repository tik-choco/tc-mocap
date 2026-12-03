//! Offline interoperability harness. stdin/stdout use u32BE-length-prefixed JSON.
use mocap_core::ImageSize;
use mocap_link::{
    Action, Context, Delivery, Invite, PcAuthority, PcIdentity, PcLink, SignalingSecret,
};
use mocap_protocol::{decode_envelope, encode_envelope, pb, validate_envelope};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    io::{self, Read, Write},
    sync::Arc,
};
const NOW: u64 = 1_800_000_000;
const HOST_SEND_NS: i64 = 9_007_199_254_740_997;
type HarnessResult<T> = Result<T, Box<dyn std::error::Error>>;

// A synthetic application peer, not the desktop ingest implementation. Use the
// production protocol validators while tracking the fields needed for a round trip.
#[derive(Default)]
struct ProtocolPeer {
    device_id: Option<u64>,
    session_id: Option<u64>,
    camera: Option<pb::CameraDescriptor>,
    time_sync: Option<pb::TimeSync>,
    board_id: Option<String>,
}

impl ProtocolPeer {
    fn accepted(&mut self, actions: &[Action]) {
        for action in actions {
            if let Action::Accepted { device_id, .. } = action {
                self.device_id = Some(*device_id);
            }
        }
    }

    fn ingest(&mut self, bytes: &[u8]) -> HarnessResult<(pb::Envelope, &'static str)> {
        let envelope = decode_envelope(bytes)?;
        let size = self.camera.as_ref().map(|camera| ImageSize {
            width: camera.width,
            height: camera.height,
        });
        validate_envelope(&envelope, size)?;
        use pb::envelope::Body;
        let kind = match envelope.body.as_ref().ok_or("missing body")? {
            Body::Hello(hello) => {
                if Some(hello.device_id) != self.device_id || hello.session_id == 0 {
                    return Err("identity or session mismatch".into());
                }
                self.session_id = Some(hello.session_id);
                "hello"
            }
            _ if self.session_id.is_none() => return Err("hello required".into()),
            Body::Capabilities(_) => "capabilities",
            Body::TimeSync(reply) => {
                let request = self.time_sync.take().ok_or("time sync not requested")?;
                if reply.round_id != request.round_id
                    || reply.host_send_ns != request.host_send_ns
                    || reply.device_clock_id == 0
                {
                    return Err("time sync mismatch".into());
                }
                "timeSync"
            }
            Body::CameraDescriptor(camera) => {
                self.camera = Some(camera.clone());
                "cameraDescriptor"
            }
            Body::Pose2dFrame(frame) => {
                let camera = self.camera.as_ref().ok_or("camera required")?;
                if Some(frame.session_id) != self.session_id
                    || frame.camera_index != camera.camera_index
                    || frame.camera_epoch != camera.camera_epoch
                    || frame.image_width != camera.width
                    || frame.image_height != camera.height
                    || frame.intrinsics_revision != camera.intrinsics_revision
                {
                    return Err("frame session or camera mismatch".into());
                }
                "pose2dFrame"
            }
            Body::CalibrationObservation(observation) => {
                let camera = self.camera.as_ref().ok_or("camera required")?;
                if self.board_id.as_deref() != Some(&observation.board_id)
                    || observation.camera_index != camera.camera_index
                    || observation.camera_epoch != camera.camera_epoch
                {
                    return Err("calibration not enabled or camera mismatch".into());
                }
                "calibrationObservation"
            }
            Body::Health(_) => "health",
            Body::Goodbye(_) => {
                self.session_id = None;
                self.camera = None;
                self.board_id = None;
                "goodbye"
            }
            _ => return Err("unexpected device message".into()),
        };
        Ok((envelope, kind))
    }

    fn time_request(&mut self) -> HarnessResult<pb::Envelope> {
        if self.session_id.is_none() {
            return Err("hello required".into());
        }
        let request = pb::TimeSync {
            round_id: 7,
            host_send_ns: HOST_SEND_NS,
            ..Default::default()
        };
        self.time_sync = Some(request);
        Ok(envelope(pb::envelope::Body::TimeSync(request)))
    }

    fn calibration_control(&mut self, enabled: bool) -> HarnessResult<pb::Envelope> {
        let camera = self.camera.as_ref().ok_or("camera required")?;
        let board = pb::BoardSpec {
            board_id: "default".into(),
            squares_x: 7,
            squares_y: 5,
            square_m: 0.04,
            marker_m: 0.03,
            dictionary: "DICT_4X4_50".into(),
        };
        self.board_id = enabled.then(|| board.board_id.clone());
        Ok(envelope(pb::envelope::Body::CalibrationControl(
            pb::CalibrationControl {
                camera_index: camera.camera_index,
                camera_epoch: camera.camera_epoch,
                enabled,
                board: enabled.then_some(board),
                max_rate_hz: if enabled { 5.0 } else { 0.0 },
            },
        )))
    }
}

fn envelope(body: pb::envelope::Body) -> pb::Envelope {
    pb::Envelope {
        protocol_version: mocap_protocol::PROTOCOL_VERSION,
        body: Some(body),
    }
}

fn send_protocol(pc: &mut PcLink, message: &pb::Envelope) -> HarnessResult<Value> {
    validate_envelope(message, None)?;
    let plaintext = encode_envelope(message)?;
    Ok(
        json!({"type":"Send","delivery":"reliable","bytes":hex::encode(pc.seal(Delivery::Reliable, &plaintext, NOW)?)}),
    )
}

fn protocol_response(
    peer: &mut ProtocolPeer,
    pc: &mut PcLink,
    record: &[u8],
) -> HarnessResult<Response> {
    // The authenticated transport carries exact protobuf application bytes.
    let received = pc.handle(record, NOW);
    let mut response = Response { actions: vec![] };
    for action in received {
        match action {
            Action::Deliver(plaintext) => match peer.ingest(&plaintext) {
                Ok((message, kind)) => {
                    response.actions.push(json!({"type":"Validated","kind":kind,"canonical":hex::encode(encode_envelope(&message)?)}));
                    if let Some(pb::envelope::Body::CalibrationObservation(observation)) =
                        message.body
                    {
                        let feedback = envelope(pb::envelope::Body::CalibrationFeedback(
                            pb::CalibrationFeedback {
                                camera_index: observation.camera_index,
                                stage: "intrinsics".into(),
                                coverage: 0.5,
                                fit_views: 1,
                                validation_views: 0,
                                hint: "TiltMore".into(),
                                last_corners: observation.corners.len() as u32,
                            },
                        ));
                        response.actions.push(send_protocol(pc, &feedback)?);
                    }
                }
                Err(_) => response.actions.push(json!({"type":"ProtocolError"})),
            },
            other => response.actions.extend(actions(vec![other]).actions),
        }
    }
    Ok(response)
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Command {
    op: String,
    #[serde(default)]
    bytes: String,
    #[serde(default)]
    delivery: String,
}
#[derive(Serialize)]
struct Response {
    actions: Vec<Value>,
}
fn actions(input: Vec<Action>) -> Response {
    Response{actions:input.into_iter().map(|a|match a{
    Action::Send{delivery,bytes}=>json!({"type":"Send","delivery":if delivery==Delivery::Reliable{"reliable"}else{"unreliable"},"bytes":hex::encode(bytes)}),
    Action::Deliver(bytes)=>json!({"type":"Deliver","plaintext":hex::encode(bytes)}),
    Action::PairingPending{device_id,sas,label}=>json!({"type":"PairingPending","deviceId":device_id.to_string(),"sas":sas,"label":label}),
    Action::Accepted{device_id,..}=>json!({"type":"Accepted","deviceId":device_id.to_string()}),
    Action::SignalingSecretRotated{..}=>json!({"type":"SignalingSecretRotated"}),
    Action::Closed{reason}=>json!({"type":"Closed","reason":reason.to_string()}),
}).collect()}
}
fn write(out: &mut impl Write, value: &impl Serialize) -> Result<(), Box<dyn std::error::Error>> {
    let bytes = serde_json::to_vec(value)?;
    out.write_all(&(bytes.len() as u32).to_be_bytes())?;
    out.write_all(&bytes)?;
    out.flush()?;
    Ok(())
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let identity = Arc::new(PcIdentity::generate()?.0);
    let authority = PcAuthority::new();
    let mut signaling_secret = SignalingSecret::from_bytes([7; 32]);
    let invite = Invite::new(
        signaling_secret.clone(),
        "pc-example".into(),
        identity.public_key(),
        NOW,
    )?;
    authority.open(invite.clone())?;
    let mut context = Context {
        room: invite.room.clone(),
        pc_peer_id: invite.pc_peer_id.clone(),
        device_peer_id: "device-example".into(),
    };
    let mut pc = PcLink::new(identity.clone(), authority.clone(), context.clone(), NOW)?;
    let mut protocol = ProtocolPeer::default();
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    write(
        &mut output,
        &json!({"inviteUrl":invite.to_url("https://example.com/pwa")?,"now":NOW}),
    )?;
    loop {
        let mut prefix = [0; 4];
        match input.read_exact(&mut prefix) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e.into()),
        }
        let n = u32::from_be_bytes(prefix) as usize;
        if n > 140_000 {
            return Err("oversize harness command".into());
        }
        let mut body = vec![0; n];
        input.read_exact(&mut body)?;
        let command: Command = serde_json::from_slice(&body)?;
        let delivery = match command.delivery.as_str() {
            "" | "reliable" => Delivery::Reliable,
            "unreliable" => Delivery::Unreliable,
            _ => return Err("delivery".into()),
        };
        let response = match command.op.as_str() {
            "handle" => {
                let received = pc.handle_on(delivery, &hex::decode(command.bytes)?, NOW);
                protocol.accepted(&received);
                actions(received)
            }
            "approve" => {
                let approved = pc.approve(NOW);
                protocol.accepted(&approved);
                actions(approved)
            }
            "protocol" => protocol_response(&mut protocol, &mut pc, &hex::decode(command.bytes)?)?,
            "time_sync" => Response {
                actions: vec![send_protocol(&mut pc, &protocol.time_request()?)?],
            },
            "calibrate" | "stop_calibration" => Response {
                actions: vec![send_protocol(
                    &mut pc,
                    &protocol.calibration_control(command.op == "calibrate")?,
                )?],
            },
            "goodbye" => Response {
                actions: vec![send_protocol(
                    &mut pc,
                    &envelope(pb::envelope::Body::Goodbye(pb::Goodbye {
                        reason: "normal".into(),
                    })),
                )?],
            },
            "seal" => actions(vec![Action::Send {
                delivery,
                bytes: pc.seal(delivery, &hex::decode(command.bytes)?, NOW)?,
            }]),
            "resume" => {
                pc = PcLink::new(identity.clone(), authority.clone(), context.clone(), NOW)?;
                protocol = ProtocolPeer::default();
                actions(vec![])
            }
            "invite" => {
                let invite = Invite::new(
                    signaling_secret.clone(),
                    context.pc_peer_id.clone(),
                    identity.public_key(),
                    NOW,
                )?;
                authority.open(invite.clone())?;
                pc = PcLink::new(identity.clone(), authority.clone(), context.clone(), NOW)?;
                protocol = ProtocolPeer::default();
                Response {
                    actions: vec![
                        json!({"type":"Invite","url":invite.to_url("https://example.com/pwa")?}),
                    ],
                }
            }
            "revoke_rotate" => {
                let revoked: u64 = command.bytes.parse()?;
                authority.revoke(revoked)?;
                let secret = SignalingSecret::generate()?;
                let frame = pc.rotate(&secret, NOW)?;
                context.room = secret.room_id()?;
                signaling_secret = secret;
                actions(vec![Action::Send {
                    delivery: Delivery::Reliable,
                    bytes: frame,
                }])
            }
            "rotate" => {
                let secret = if command.bytes.is_empty() {
                    SignalingSecret::generate()?
                } else {
                    SignalingSecret::from_bytes(
                        hex::decode(command.bytes)?
                            .try_into()
                            .map_err(|_| "rotation secret length")?,
                    )
                };
                let frame = pc.rotate(&secret, NOW)?;
                context.room = secret.room_id()?;
                signaling_secret = secret;
                actions(vec![Action::Send {
                    delivery: Delivery::Reliable,
                    bytes: frame,
                }])
            }
            "revoke" => {
                for id in authority.approved()?.keys() {
                    authority.revoke(*id)?;
                }
                actions(pc.tick(NOW))
            }
            "close" => actions(pc.close(NOW)),
            _ => return Err("operation".into()),
        };
        write(&mut output, &response)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const SESSION: u64 = 18_446_744_073_709_551_613;

    fn ingest(peer: &mut ProtocolPeer, body: pb::envelope::Body) -> HarnessResult<()> {
        peer.ingest(&encode_envelope(&envelope(body))?)?;
        Ok(())
    }

    fn camera_peer() -> HarnessResult<ProtocolPeer> {
        let mut peer = ProtocolPeer {
            device_id: Some(123),
            ..Default::default()
        };
        ingest(
            &mut peer,
            pb::envelope::Body::Hello(pb::Hello {
                min_protocol_version: 1,
                max_protocol_version: 1,
                device_id: 123,
                session_id: SESSION,
                mode: pb::ProcessingMode::KeypointsOnly as i32,
                ..Default::default()
            }),
        )?;
        ingest(
            &mut peer,
            pb::envelope::Body::CameraDescriptor(pb::CameraDescriptor {
                width: 1280,
                height: 720,
                fps: 30.0,
                orientation: 1,
                camera_epoch: 3,
                ..Default::default()
            }),
        )?;
        Ok(peer)
    }

    #[test]
    fn frame_uses_hello_session_instead_of_device_id() -> HarnessResult<()> {
        let mut peer = camera_peer()?;
        let mut frame = pb::Pose2DFrame {
            session_id: SESSION,
            camera_epoch: 3,
            model_id: "synthetic-model".into(),
            joint_schema_id: "mocap-core-25".into(),
            model_revision: "1".into(),
            image_width: 1280,
            image_height: 720,
            orientation: 1,
            crop_to_image: Some(pb::Affine2D {
                a: 1.0,
                d: 1.0,
                ..Default::default()
            }),
            ..Default::default()
        };
        ingest(&mut peer, pb::envelope::Body::Pose2dFrame(frame.clone()))?;
        frame.session_id = 123;
        assert!(ingest(&mut peer, pb::envelope::Body::Pose2dFrame(frame)).is_err());
        Ok(())
    }

    #[test]
    fn calibration_requires_enabled_board_and_distinct_corners() -> HarnessResult<()> {
        let mut peer = camera_peer()?;
        let mut observation = pb::CalibrationObservation {
            camera_epoch: 3,
            board_id: "default".into(),
            corners: vec![pb::BoardCorner {
                id: 0,
                u: 100.5,
                v: 200.5,
            }],
            ..Default::default()
        };
        assert!(
            ingest(
                &mut peer,
                pb::envelope::Body::CalibrationObservation(observation.clone())
            )
            .is_err()
        );
        peer.calibration_control(true)?;
        ingest(
            &mut peer,
            pb::envelope::Body::CalibrationObservation(observation.clone()),
        )?;
        observation.corners.push(observation.corners[0]);
        assert!(
            ingest(
                &mut peer,
                pb::envelope::Body::CalibrationObservation(observation)
            )
            .is_err()
        );
        peer.calibration_control(false)?;
        assert!(peer.board_id.is_none());
        Ok(())
    }

    #[test]
    fn time_sync_keeps_full_width_host_timestamp() -> HarnessResult<()> {
        let mut peer = camera_peer()?;
        let request = peer.time_request()?;
        let Some(pb::envelope::Body::TimeSync(mut reply)) = request.body else {
            return Err("wrong request type".into());
        };
        assert_eq!(reply.host_send_ns, HOST_SEND_NS);
        reply.device_clock_id = u64::MAX;
        reply.device_receive_ns = HOST_SEND_NS + 1;
        reply.device_send_ns = HOST_SEND_NS + 2;
        ingest(&mut peer, pb::envelope::Body::TimeSync(reply))?;
        assert!(ingest(&mut peer, pb::envelope::Body::TimeSync(reply)).is_err());
        Ok(())
    }
}
