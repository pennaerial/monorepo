use crate::ros::NodeHandle;
use bytes::Bytes;
use ros_interfaces::pennair_upload_interfaces::srv::{UploadChunk, UploadChunk_Request};
use std::{ops::Range, time::Duration};

/// Sends file bytes after the caller has started an upload on this connection.
/// The final reply includes the result of the receiver's completion action.
pub async fn upload_chunks(
    node: &NodeHandle,
    size_bytes: u64,
    max_chunk_bytes: u32,
    completion_timeout: Duration,
    mut read_chunk: impl AsyncFnMut(Range<u64>) -> Result<Bytes, String>,
    mut report_progress: impl FnMut(u64),
) -> Result<(), String> {
    if max_chunk_bytes == 0 {
        return Err("The Pi reported an invalid chunk size.".into());
    }
    if size_bytes == 0 {
        return Err("Choose a nonempty file.".into());
    }
    let chunk_size = u64::from(max_chunk_bytes.min(UploadChunk_Request::MAX_CHUNK_SIZE));
    let mut chunk_offset = 0;
    while chunk_offset < size_bytes {
        let chunk_end = chunk_offset + chunk_size.min(size_bytes - chunk_offset);
        let chunk_bytes = read_chunk(chunk_offset..chunk_end).await?;
        if chunk_bytes.len() as u64 != chunk_end - chunk_offset {
            return Err("The file changed while it was being read. Select it again.".into());
        }
        let request = UploadChunk_Request {
            chunk_offset,
            chunk_bytes: chunk_bytes.into(),
        };
        let timeout = if chunk_end == size_bytes {
            report_progress(size_bytes);
            completion_timeout
        } else {
            Duration::from_secs(30)
        };
        let response = node
            .call_service_by_type::<UploadChunk>(&request, timeout)
            .await
            .map_err(|error| error.to_string())?;
        if response.bytes_received != chunk_end {
            return Err("The Pi acknowledged an unexpected number of bytes.".into());
        }
        chunk_offset = chunk_end;
        if chunk_offset < size_bytes {
            report_progress(chunk_offset);
        }
    }
    Ok(())
}
