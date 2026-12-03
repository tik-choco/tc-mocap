//! Offline relay: blocking tungstenite sockets on dedicated threads; Tokio drives the peers.
//! Only signaling JSON is forwarded, never application records.
use serde_json::Value;
use std::collections::HashMap;
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::JoinHandle;
use std::time::Duration;
use tokio_tungstenite::tungstenite::{self, Message};

type Clients = Arc<Mutex<HashMap<(String, String), (Value, mpsc::SyncSender<String>)>>>;

pub struct Relay {
    pub port: u16,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}
impl Relay {
    pub fn start() -> Self {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        listener.set_nonblocking(true).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let thread = std::thread::spawn(move || {
            let clients: Clients = Arc::default();
            let mut workers = Vec::new();
            while !flag.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((socket, _)) => {
                        let clients = clients.clone();
                        let stop = flag.clone();
                        workers.push(std::thread::spawn(move || serve(socket, clients, stop)));
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        std::thread::sleep(Duration::from_millis(5))
                    }
                    Err(_) => break,
                }
            }
            for worker in workers {
                let _ = worker.join();
            }
        });
        Self {
            port,
            stop,
            thread: Some(thread),
        }
    }
}
impl Drop for Relay {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
fn serve(socket: TcpStream, clients: Clients, stop: Arc<AtomicBool>) {
    // Accepted sockets can inherit the listener's nonblocking mode on Windows.
    // Blocking tungstenite must not abandon a not-yet-arrived upgrade.
    socket.set_nonblocking(false).unwrap();
    socket
        // The client can be descheduled between TCP connect and its upgrade.
        // Use the short polling timeout only after the handshake is complete.
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    socket
        .set_write_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    let Ok(mut ws) = tungstenite::accept(socket) else {
        return;
    };
    ws.get_mut()
        .set_read_timeout(Some(Duration::from_millis(25)))
        .unwrap();
    let (tx, rx) = mpsc::sync_channel::<String>(128);
    let mut registered = None;
    while !stop.load(Ordering::Acquire) {
        while let Ok(text) = rx.try_recv() {
            if ws.send(Message::Text(text.into())).is_err() {
                return;
            }
        }
        match ws.read() {
            Ok(Message::Text(text)) => {
                let Ok(value) = serde_json::from_str::<Value>(&text) else {
                    continue;
                };
                let (Some(room), Some(sender), Some(receiver)) = (
                    value["RoomId"].as_str(),
                    value["SenderId"].as_str(),
                    value["ReceiverId"].as_str(),
                ) else {
                    continue;
                };
                let key = (room.to_owned(), sender.to_owned());
                let mut clients = clients.lock().unwrap();
                if value["Type"] == "Request" && receiver.is_empty() {
                    for ((r, p), (announcement, channel)) in clients.iter() {
                        if r == room && p != sender {
                            let _ = channel.try_send(text.to_string());
                            let _ = tx.try_send(announcement.to_string());
                        }
                    }
                    clients.insert(key.clone(), (value.clone(), tx.clone()));
                    registered = Some(key);
                } else if let Some((_, target)) =
                    clients.get(&(room.to_owned(), receiver.to_owned()))
                {
                    let _ = target.try_send(text.to_string());
                }
            }
            Ok(Message::Close(_)) => break,
            Ok(_) => {}
            Err(tungstenite::Error::Io(e))
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => break,
        }
    }
    if let Some(key) = registered {
        clients.lock().unwrap().remove(&key);
    }
    let _ = ws.close(None);
}
