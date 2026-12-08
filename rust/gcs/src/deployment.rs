use crate::archive_auth::archive_chunk_mac;
use crate::ros::{NodeError, NodeHandle};
use bytes::Bytes;
use hmac::Mac;
use ros_interfaces::pennair_deployment_interfaces::srv::{
    ArchiveChallenge, ArchiveChallenge_Request, UploadArchive, UploadArchive_Request,
};
use std::{ops::Range, time::Duration};

pub async fn upload_archive(
    node: &NodeHandle,
    token: &str,
    filename: &str,
    size: u64,
    mut read_chunk: impl AsyncFnMut(Range<u64>) -> Result<Bytes, String>,
    mut progress: impl FnMut(u64),
) -> Result<(), String> {
    if !filename.ends_with(".tar.gz") || filename.len() > 128 {
        return Err("Choose a .tar.gz bundle with a filename of at most 128 bytes.".into());
    }
    if size == 0 || size > UploadArchive_Request::MAX_ARCHIVE_SIZE {
        return Err("Choose a bundle between 1 byte and 256 MiB.".into());
    }
    if token.len() < UploadArchive_Request::MIN_TOKEN_SIZE as usize {
        return Err("Enter the Pi's deployment token.".into());
    }

    let mut discovery_retries = 50;
    let nonce = loop {
        let result = node
            .call_service::<ArchiveChallenge>(
                ArchiveChallenge_Request::SERVICE_NAME,
                &ArchiveChallenge_Request {
                    structure_needs_at_least_one_member: 0,
                },
                Duration::from_secs(5),
            )
            .await;
        match result {
            Ok(response) => break response.nonce,
            Err(NodeError::ServiceNotAdvertised(_)) if discovery_retries > 0 => {
                discovery_retries -= 1;
                #[cfg(not(target_arch = "wasm32"))]
                tokio::time::sleep(Duration::from_millis(100)).await;
                #[cfg(target_arch = "wasm32")]
                gloo_timers::future::TimeoutFuture::new(100).await;
            }
            Err(error) => return Err(error.to_string()),
        }
    };

    let mut offset = 0;
    while offset < size {
        let end = (offset + u64::from(UploadArchive_Request::MAX_CHUNK_SIZE)).min(size);
        let data = read_chunk(offset..end).await?;
        if data.len() as u64 != end - offset {
            return Err("The bundle changed while it was being read. Select it again.".into());
        }
        let mut request = UploadArchive_Request {
            filename: filename.into(),
            size,
            offset,
            data: data.to_vec(),
            proof: [0; 32],
        };
        request.proof = archive_chunk_mac(token, &nonce, &request)
            .finalize()
            .into_bytes()
            .into();
        if end == size {
            progress(size);
        }
        let response = node
            .call_service::<UploadArchive>(
                UploadArchive_Request::SERVICE_NAME,
                &request,
                if end == size {
                    Duration::from_secs(15 * 60)
                } else {
                    Duration::from_secs(30)
                },
            )
            .await
            .map_err(|error| error.to_string())?;
        if response.received != end {
            return Err("The Pi acknowledged an unexpected archive offset.".into());
        }
        offset = end;
        if offset < size {
            progress(offset);
        }
    }
    Ok(())
}
