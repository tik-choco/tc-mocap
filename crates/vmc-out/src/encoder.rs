use crate::{Bone, BoneSource, HumanoidFrame, VmcError, solver::valid_pose};
use mocap_core::Pose3;
use rosc::{OscBundle, OscMessage, OscPacket, OscTime, OscType};
use std::collections::BTreeSet;

/// Conservative UDP payload ceiling, including the OSC bundle header.
pub const MAX_DATAGRAM_BYTES: usize = 1200;

fn message(address: &str, args: Vec<OscType>) -> OscPacket {
    OscPacket::Message(OscMessage {
        addr: address.into(),
        args,
    })
}

fn transform(address: &str, name: &str, pose: Pose3) -> Result<OscPacket, VmcError> {
    if !valid_pose(&pose) {
        return Err(VmcError::InvalidPose);
    }
    let q = pose.rotation.quaternion();
    let mut args = vec![OscType::String(name.into())];
    for value in [
        pose.position.x,
        pose.position.y,
        pose.position.z,
        q.i,
        q.j,
        q.k,
        q.w,
    ] {
        let value = value as f32;
        if !value.is_finite() {
            return Err(VmcError::InvalidPose);
        }
        args.push(OscType::Float(value));
    }
    Ok(message(address, args))
}

fn messages(frame: &HumanoidFrame, time: f32) -> Result<Vec<OscPacket>, VmcError> {
    if !time.is_finite() || time < 0. {
        return Err(VmcError::InvalidPose);
    }
    let mut messages = vec![
        message(
            "/VMC/Ext/OK",
            vec![
                OscType::Int(i32::from(frame.status.loaded)),
                OscType::Int(frame.status.calibration as i32),
                OscType::Int(0), // Normal calibration mode, no MR synthesis.
                OscType::Int(i32::from(frame.status.tracking)),
            ],
        ),
        message("/VMC/Ext/T", vec![OscType::Float(time)]),
    ];
    if let Some(root) = frame
        .root
        .filter(|_| frame.root_source != Some(BoneSource::Lost))
    {
        messages.push(transform("/VMC/Ext/Root/Pos", "root", root)?);
    }
    let mut seen = BTreeSet::new();
    if frame.bones.len() > Bone::ALL.len() {
        return Err(VmcError::InvalidPose);
    }
    for bone in Bone::ALL {
        for pose in frame.bones.iter().filter(|p| p.bone == bone) {
            if !seen.insert(bone) {
                return Err(VmcError::InvalidPose);
            }
            if pose.source == BoneSource::Lost {
                continue;
            }
            messages.push(transform(
                "/VMC/Ext/Bone/Pos",
                bone.name(),
                Pose3 {
                    position: pose.position,
                    rotation: pose.rotation,
                },
            )?);
        }
    }
    Ok(messages)
}

fn bundle(content: Vec<OscPacket>) -> Result<Vec<u8>, VmcError> {
    rosc::encoder::encode(&OscPacket::Bundle(OscBundle {
        timetag: OscTime {
            seconds: 0,
            fractional: 1,
        },
        content,
    }))
    .map_err(|_| VmcError::Encoding)
}

/// Encode one safe immediate bundle; use `encode_frame_bundles` on NeedsSplit.
/// `time` is nonnegative sender-relative seconds, not an OSC/NTP timetag.
pub fn encode_frame(frame: &HumanoidFrame, time: f32) -> Result<Vec<u8>, VmcError> {
    let bytes = bundle(messages(frame, time)?)?;
    if bytes.len() > MAX_DATAGRAM_BYTES {
        return Err(VmcError::NeedsSplit);
    }
    Ok(bytes)
}

/// Encode a frame into safe UDP bundles, keeping each complete OSC message intact.
/// Status and time appear in the first bundle only; no atomic delivery is promised.
pub fn encode_frame_bundles(frame: &HumanoidFrame, time: f32) -> Result<Vec<Vec<u8>>, VmcError> {
    let mut output = Vec::new();
    let mut pending = Vec::new();
    let mut size = 16; // #bundle + immediate timetag.
    for message in messages(frame, time)? {
        let length = rosc::encoder::encode(&message)
            .map_err(|_| VmcError::Encoding)?
            .len()
            + 4;
        if 16 + length > MAX_DATAGRAM_BYTES {
            return Err(VmcError::Encoding);
        }
        if size + length > MAX_DATAGRAM_BYTES {
            output.push(bundle(std::mem::take(&mut pending))?);
            size = 16;
        }
        size += length;
        pending.push(message);
    }
    if !pending.is_empty() {
        output.push(bundle(pending)?);
    }
    Ok(output)
}
