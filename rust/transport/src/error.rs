use cdr;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum Error {
    #[error("I/O Error: {0}")]
    Io(#[from] std::io::Error),

    #[error("CDR serialization/deserialization error: {0}")]
    Codec(#[from] cdr::Error),

    #[error("Backend error: {0}")]
    Backend(#[from] Box<dyn std::error::Error + Send + Sync>),

    #[error("Request failed: {0}")]
    RequestFailed(#[source] Box<dyn std::error::Error + Send + Sync>),

    #[error("Invalid request: {0}")]
    InvalidRequest(String),
}

impl Error {
    /// helper for mapping generic errors into RequestFailed errors
    pub fn request_failed(e: impl Into<Box<dyn std::error::Error + Send + Sync>>) -> Self {
        Self::RequestFailed(e.into())
    }

    /// helper for mapping generic errors into Backend errors
    pub fn backend(e: impl Into<Box<dyn std::error::Error + Send + Sync>>) -> Self {
        Self::Backend(e.into())
    }

    /// helper for mapping generic errors into InvalidRequest errors
    pub fn invalid_request(msg: impl Into<String>) -> Self {
        Self::InvalidRequest(msg.into())
    }
}

pub type Result<T> = std::result::Result<T, Error>;
