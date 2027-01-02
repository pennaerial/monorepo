use crate::ros::NodeHandle;
use bytes::Bytes;
use ros_interfaces::upload_interfaces::srv::{UploadChunk, UploadChunk_Request};
use std::{ops::Range, time::Duration};

/// Sends file bytes after the caller has started an upload on this connection.
/// The final reply includes the result of the receiver's completion action.
///
/// # Arguments
///
/// * `node` - NodeHandle reference for sending chunk upload service call
/// * `size_bytes` - total size of file being uploaded
/// * `upload_token` - valid upload token assigned by the agent server
/// * `max_chunk_bytes` - Max bytes the Agent receives per chunk upload
/// * `completion_timeout` - Max time to wait for final chunk's acknowledgement
/// * `read_chunk` - callback that retrieves bytes from a given byte source, and begin/end ranges
/// * `report_progress` - Callback invoked after each successful chunk
///   upload with the cumulative number of bytes received by the agent.
pub async fn upload_chunks(
    node: &NodeHandle,
    size_bytes: u64,
    upload_token: [u8; 32],
    max_chunk_bytes: u32,
    completion_timeout: Duration,
    mut read_chunk: impl AsyncFnMut(Range<u64>) -> Result<Bytes, String>,
    mut report_progress: impl FnMut(u64),
) -> Result<(), String> {
    // input edge case validation
    if max_chunk_bytes == 0 {
        return Err("The Pi reported an invalid chunk size.".into());
    }
    if size_bytes == 0 {
        return Err("Choose a nonempty file.".into());
    }
    // cap chunk size by configured MAX_CHUNK_SIZE or from chunk size negotiated by pi
    let chunk_size = u64::from(max_chunk_bytes.min(UploadChunk_Request::MAX_CHUNK_SIZE));

    let mut chunk_offset = 0;
    while chunk_offset < size_bytes {
        // calculate the end of the next chunk, based off of current offset
        let chunk_end = chunk_offset + chunk_size.min(size_bytes - chunk_offset);

        // read_chunk closure abstracts away the source of bytes; in testing, bytes come from memory for simplicity
        let chunk_bytes = read_chunk(chunk_offset..chunk_end).await?;
        if chunk_bytes.len() as u64 != chunk_end - chunk_offset {
            return Err("The file changed while it was being read. Select it again.".into());
        }

        // construct service request
        let request = UploadChunk_Request {
            upload_token,
            chunk_offset,
            chunk_bytes: chunk_bytes.into(),
        };

        let timeout = if chunk_end == size_bytes {
            // acknowledgement timeout for the final chunk + Agent's postprocessing of entire file
            completion_timeout
        } else {
            // default timeout for any other intermediary chunk
            // TODO: A 2 MiB chunk can take longer than 30 seconds over slow
            // network connections. Consider making the timeout configurable
            // or adjusting the chunk size based on available bandwidth.
            Duration::from_secs(30)
        };

        // send the upload chunk request and handle any errors
        let response = node
            .call_service_by_type::<UploadChunk>(&request, timeout)
            .await
            .map_err(|error| error.to_string())?;
        if !response.success {
            return Err(response.message);
        }
        if response.bytes_received != chunk_end {
            return Err("The Pi acknowledged an unexpected number of bytes.".into());
        }

        // If upload successful, update current read chunk position and report progress
        chunk_offset = chunk_end;
        report_progress(chunk_offset);
    }
    Ok(())
}
