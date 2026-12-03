//! Guarded loopback administration listener and private local storage.

pub mod guards;
pub mod server;
mod store;

pub use server::{AdminEvent, LocalServer, ServerConfig, ServerHandle};
pub use store::{read_private, write_private};

#[cfg(test)]
mod test_support;

/// Local server errors without request or secret contents.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("local storage I/O failed")]
    Io(#[from] std::io::Error),
    #[error("invalid server configuration")]
    Configuration,
}

pub(crate) fn random_name() -> String {
    hex::encode(rand::random::<[u8; 16]>())
}
