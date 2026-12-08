use hmac::{Hmac, Mac};
use ros_interfaces::pennair_deployment_interfaces::srv::UploadArchive_Request;
use sha2::Sha256;

/// Defines the exact field order the GCS and Pi use to compute a chunk's HMAC.
/// The GCS sends the resulting tag with the chunk and keeps the deployment token local.
pub(crate) fn archive_chunk_mac(
    token: &str,
    upload_id: &[u8; 32],
    request: &UploadArchive_Request,
) -> Hmac<Sha256> {
    let mut mac =
        Hmac::<Sha256>::new_from_slice(token.as_bytes()).expect("HMAC accepts any key length");
    mac.update(UploadArchive_Request::HMAC_CONTEXT.as_bytes());
    mac.update(upload_id);
    mac.update(&request.archive_size_bytes.to_le_bytes());
    mac.update(&request.chunk_offset.to_le_bytes());
    mac.update(request.filename.as_bytes());
    // A zero byte marks the end of the filename before the file bytes start.
    mac.update(&[0]);
    mac.update(&request.chunk_bytes);
    mac
}
