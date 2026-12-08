use hmac::{Hmac, Mac};
use ros_interfaces::pennair_deployment_interfaces::srv::UploadArchive_Request;
use sha2::Sha256;

/// Builds the same HMAC input for the uploader and the Pi's verifier.
pub(crate) fn archive_chunk_mac(
    token: &str,
    nonce: &[u8; 32],
    request: &UploadArchive_Request,
) -> Hmac<Sha256> {
    let mut mac =
        Hmac::<Sha256>::new_from_slice(token.as_bytes()).expect("HMAC accepts any key length");
    mac.update(UploadArchive_Request::PROOF_CONTEXT.as_bytes());
    mac.update(nonce);
    mac.update(&request.size.to_le_bytes());
    mac.update(&request.offset.to_le_bytes());
    mac.update(request.filename.as_bytes());
    mac.update(&[0]);
    mac.update(&request.data);
    mac
}
