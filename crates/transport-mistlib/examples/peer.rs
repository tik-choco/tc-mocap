//! Manual echo peer. Prints lifecycle only; no record bytes or signaling identifiers.
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD};
use mocap_link::SignalingSecret;
use mocap_transport_mistlib::{Delivery, MistlibConfig, MistlibNode, RawEvent};

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() != 4 {
        return Err("usage: peer <nostr|loopback-port> <room-id> <peer-id>".into());
    }
    let (mut node, mut events) = if args[1] == "nostr" {
        let bytes: [u8; 32] = URL_SAFE_NO_PAD
            .decode(std::env::var("MOCAP_NOSTR_TEST_SECRET")?)?
            .try_into()
            .map_err(|_| "invalid secret")?;
        let secret = SignalingSecret::from_bytes(bytes);
        if secret.room_id()? != args[2] {
            return Err("room differs from private secret".into());
        }
        MistlibNode::start(
            MistlibConfig::default().with_signaling_secret(&secret)?,
            args[3].clone(),
            args[2].clone(),
        )?
    } else {
        MistlibNode::start_loopback_test(
            MistlibConfig::default(),
            args[3].clone(),
            args[2].clone(),
            args[1].parse()?,
        )?
    };
    eprintln!("echo peer started");
    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => break,
            event = events.recv() => match event {
                Some(RawEvent::Message { peer_id, bytes, .. }) => { node.send(&peer_id, Delivery::Reliable, bytes).await?; }
                Some(_) => {},
                None => return Err("transport stopped".into()),
            }
        }
    }
    node.shutdown()?;
    Ok(())
}
