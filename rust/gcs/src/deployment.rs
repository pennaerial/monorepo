use crate::archive_auth::archive_chunk_mac;
use crate::ros::{NodeError, NodeHandle};
use bytes::Bytes;
use hmac::Mac;
use ros_interfaces::pennair_deployment_interfaces::srv::{
    GetUploadId, GetUploadId_Request, UploadArchive, UploadArchive_Request,
};
use std::{ops::Range, time::Duration};

/// Requests an upload ID, then reads and sends one chunk at a time.
/// Returns success after the Pi confirms it installed the complete archive.
pub async fn upload_archive(
    node: &NodeHandle,
    token: &str,
    filename: &str,
    archive_size_bytes: u64,
    mut read_chunk: impl AsyncFnMut(Range<u64>) -> Result<Bytes, String>,
    mut report_progress: impl FnMut(u64),
) -> Result<(), String> {
    if !filename.ends_with(".tar.gz") || filename.len() > 128 {
        return Err("Choose a .tar.gz bundle with a filename of at most 128 bytes.".into());
    }
    if archive_size_bytes == 0 || archive_size_bytes > UploadArchive_Request::MAX_ARCHIVE_SIZE {
        return Err("Choose a bundle between 1 byte and 256 MiB.".into());
    }
    if token.len() < UploadArchive_Request::MIN_TOKEN_SIZE as usize {
        return Err("Enter the Pi's deployment token.".into());
    }

    // The Pi announces its services just after the WebSocket connection opens.
    let mut service_discovery_retries = 50;
    let upload_id = loop {
        let result = node
            .call_service::<GetUploadId>(
                GetUploadId_Request::SERVICE_NAME,
                &GetUploadId_Request {
                    structure_needs_at_least_one_member: 0,
                },
                Duration::from_secs(5),
            )
            .await;
        match result {
            Ok(response) => break response.upload_id,
            Err(NodeError::ServiceNotAdvertised(_)) if service_discovery_retries > 0 => {
                service_discovery_retries -= 1;
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            Err(error) => return Err(error.to_string()),
        }
    };

    let mut chunk_offset = 0;
    while chunk_offset < archive_size_bytes {
        let chunk_end = (chunk_offset + u64::from(UploadArchive_Request::MAX_CHUNK_SIZE))
            .min(archive_size_bytes);
        let chunk_bytes = read_chunk(chunk_offset..chunk_end).await?;
        if chunk_bytes.len() as u64 != chunk_end - chunk_offset {
            return Err("The bundle changed while it was being read. Select it again.".into());
        }
        let mut request = UploadArchive_Request {
            filename: filename.into(),
            archive_size_bytes,
            chunk_offset,
            chunk_bytes: chunk_bytes.to_vec(),
            authentication_tag: [0; 32],
        };
        request.authentication_tag = archive_chunk_mac(token, &upload_id, &request)
            .finalize()
            .into_bytes()
            .into();
        if chunk_end == archive_size_bytes {
            report_progress(archive_size_bytes);
        }
        // The Pi installs the archive before answering the final request.
        let response = node
            .call_service::<UploadArchive>(
                UploadArchive_Request::SERVICE_NAME,
                &request,
                if chunk_end == archive_size_bytes {
                    Duration::from_secs(15 * 60)
                } else {
                    Duration::from_secs(30)
                },
            )
            .await
            .map_err(|error| error.to_string())?;
        if response.bytes_received != chunk_end {
            return Err("The Pi acknowledged an unexpected number of bytes.".into());
        }
        chunk_offset = chunk_end;
        if chunk_offset < archive_size_bytes {
            report_progress(chunk_offset);
        }
    }
    Ok(())
}
