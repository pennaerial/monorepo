use crate::ros::{NodeError, NodeHandle};
use crate::upload::upload_chunks;
use bytes::Bytes;
use ros_interfaces::deployment_interfaces::srv::{BeginArchiveUpload, BeginArchiveUpload_Request};
use std::{ops::Range, time::Duration};

/// Starts an upload, then reads and sends one chunk at a time.
/// Returns success after the Pi confirms it installed the complete archive.
pub async fn upload_archive(
    node: &NodeHandle,
    filename: &str,
    archive_size_bytes: u64,
    read_chunk: impl AsyncFnMut(Range<u64>) -> Result<Bytes, String>,
    report_progress: impl FnMut(u64),
) -> Result<(), String> {
    if !filename.ends_with(".tar.gz") || filename.len() > 128 {
        return Err("Choose a .tar.gz bundle with a filename of at most 128 bytes.".into());
    }
    if archive_size_bytes == 0 || archive_size_bytes > BeginArchiveUpload_Request::MAX_ARCHIVE_SIZE
    {
        return Err("Choose a bundle between 1 byte and 256 MiB.".into());
    }

    let request = BeginArchiveUpload_Request {
        filename: filename.into(),
        archive_size_bytes,
    };
    // The service list can arrive just after the WebSocket connects.
    // TODO: Add a wait_for_service() method to NodeHandle so callers can
    // wait for service advertisements with a configurable timeout instead
    // of implementing their own polling and retry logic.
    let mut retries = 50;
    let upload_response = loop {
        match node
            .call_service_by_type::<BeginArchiveUpload>(&request, Duration::from_secs(30))
            .await
        {
            Ok(response) => break response,
            Err(NodeError::ServiceNotAdvertised(_)) if retries > 0 => {
                retries -= 1;
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            Err(error) => return Err(error.to_string()),
        }
    };
    if !upload_response.success {
        return Err(upload_response.message);
    }
    // The Pi installs the archive before answering the final request.
    upload_chunks(
        node,
        archive_size_bytes,
        upload_response.upload_token,
        upload_response.max_chunk_bytes,
        Duration::from_secs(15 * 60),
        read_chunk,
        report_progress,
    )
    .await
}
