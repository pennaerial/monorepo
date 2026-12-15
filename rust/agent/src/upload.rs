use crate::server::ros_service;
use foxglove::websocket::service::Service;
use ros_interfaces::upload_interfaces::srv::{
    UploadChunk, UploadChunk_Request, UploadChunk_Response,
};
use std::{
    fs::{self, File},
    io::Write,
    panic::{AssertUnwindSafe, catch_unwind},
    path::{Path, PathBuf},
    sync::{Arc, Mutex, TryLockError},
    time::{Duration, Instant},
};
use tempfile::TempDir;

const UPLOAD_IDLE_LIMIT: Duration = Duration::from_secs(120);

#[derive(Clone, Default)]
pub(crate) struct UploadManager {
    state: Arc<Mutex<UploadState>>,
}

/// The agent can receive or process only one file at a time.
#[derive(Default)]
enum UploadState {
    #[default]
    Idle,
    /// The connection that started this upload can send more chunks.
    Receiving(IncomingFile),
    /// The agent is processing the completed file with the mutex unlocked.
    Finishing,
}

impl UploadState {
    /// If there is a current IncomingFile and it has been idle past the limit, drop it
    fn discard_idle_upload(&mut self) {
        let Self::Receiving(upload) = self else {
            return;
        };
        if upload.last_chunk_at.elapsed() >= UPLOAD_IDLE_LIMIT {
            tracing::warn!(
                connection_id = upload.connection_id,
                bytes_received = upload.bytes_received,
                size_bytes = upload.size_bytes,
                idle_seconds = upload.last_chunk_at.elapsed().as_secs(),
                "Discarding idle upload"
            );
            *self = Self::Idle;
        }
    }
}

/// Closure that invokes upon a completed file transfer
type OnUploadComplete = Box<dyn FnOnce(&Path) -> Result<(), String> + Send>;

/// Represents state for a single ongoing file transfer
struct IncomingFile {
    /// Id's the foxglove connection that initiated the upload
    connection_id: u32,
    /// expected total file size
    size_bytes: u64,
    /// Number of bytes successfully written so far
    bytes_received: u64,
    /// Timestamp for when the last chunk was uploaded
    last_chunk_at: Instant,
    /// open file handler used to write in incoming bytes
    file: File,
    /// Owned fs path which locates the completed file after finishing up with the file handle
    path: PathBuf,
    /// Owns the Temporary directory and also handles RAII cleanup of temp files
    staging_directory: TempDir,
    /// Closure to execute after the entire file has been received
    on_complete: OnUploadComplete,
}

impl UploadManager {
    /// Opens a staging file and records what to do with it after the last chunk.
    /// The file is only available to the completion action and is removed when it returns.
    pub(crate) fn begin(
        &self,
        connection_id: u32,
        staging_root: &Path,
        filename: &str,
        size_bytes: u64,
        on_complete: impl FnOnce(&Path) -> Result<(), String> + Send + 'static,
    ) -> Result<u32, String> {
        // check for bad inputs
        if filename.is_empty()
            || matches!(filename, "." | "..")
            || filename
                .chars()
                .any(|c| matches!(c, '/' | '\\') || c.is_control())
        {
            tracing::warn!(connection_id, "Invalid upload filename");
            return Err("Choose a valid filename.".into());
        }
        if size_bytes == 0 {
            tracing::warn!(connection_id, "Empty file rejected");
            return Err("Choose a nonempty file.".into());
        }

        let mut state = self.state.lock().unwrap();
        // remove any previous idle upload if applicable
        state.discard_idle_upload();

        match &*state {
            UploadState::Finishing => {
                tracing::warn!(connection_id, "Upload rejected during postprocessing");
                return Err("The Pi is processing another upload. Try again shortly.".into());
            }
            UploadState::Receiving(upload) if upload.connection_id != connection_id => {
                // TODO: Foxglove's disconnect callback omits the client ID, so an abandoned
                // upload can block other clients until the idle timeout expires. Consider
                // reporting the time left until expiry and, if needed, adding an explicit
                // request to force-cancel the current upload.
                tracing::warn!(
                    connection_id,
                    active_connection_id = upload.connection_id,
                    "Upload rejected"
                );
                return Err("Another file is uploading. Try again shortly.".into());
            }
            // The same connection may restart its upload
            UploadState::Idle | UploadState::Receiving(_) => {}
        }

        // setup staging_root dir, and derive path and file handler
        let storage_error = |error| {
            tracing::error!(connection_id, filename, %error, "Failed to stage upload");
            format!("Store upload: {error}")
        };
        fs::create_dir_all(staging_root).map_err(storage_error)?;
        let staging_directory = TempDir::new_in(staging_root).map_err(storage_error)?;
        let path = staging_directory.path().join(filename);
        let file = File::create(&path).map_err(storage_error)?;
        if matches!(*state, UploadState::Receiving(_)) {
            tracing::info!(connection_id, filename, size_bytes, "Upload restarted");
        } else {
            tracing::info!(connection_id, filename, size_bytes, "Upload started");
        }
        // update state to Receiving file state
        *state = UploadState::Receiving(IncomingFile {
            connection_id,
            size_bytes,
            bytes_received: 0,
            last_chunk_at: Instant::now(),
            file,
            path,
            staging_directory,
            on_complete: Box::new(on_complete),
        });
        // return the maximum number of bytes able to accept per chunk
        Ok(UploadChunk_Request::MAX_CHUNK_SIZE)
    }

    /// Create the chunk receiver service
    pub(crate) fn chunk_service(&self, name: &str) -> Service {
        let uploads = self.clone();
        ros_service::<UploadChunk>(name, move |client_id, request| {
            uploads.receive_chunk(client_id.into(), request)
        })
    }

    /// Called by the agent timer to remove abandoned temporary files.
    pub(crate) fn discard_idle_upload(&self) {
        // Skip this tick if an upload operation is holding the lock.
        // Cleanup can wait until the next tick without delaying telemetry.
        match self.state.try_lock() {
            Ok(mut state) => state.discard_idle_upload(),
            Err(TryLockError::WouldBlock) => {}
            Err(TryLockError::Poisoned(_)) => {
                tracing::error!("Upload state mutex poisoned, skipping cleanup");
            }
        }
    }

    fn receive_chunk(
        &self,
        connection_id: u32,
        request: UploadChunk_Request,
    ) -> Result<UploadChunk_Response, String> {
        let mut state = self.state.lock().unwrap();
        state.discard_idle_upload();
        let upload = match &mut *state {
            // only accept chunk if we are in a receiving state with the same connection_id
            UploadState::Receiving(upload) if upload.connection_id == connection_id => upload,
            _ => {
                tracing::warn!(connection_id, "Chunk rejected without an active upload");
                return Err("No active upload for this connection. Begin the upload again.".into());
            }
        };
        if request.chunk_offset != upload.bytes_received {
            tracing::warn!(
                connection_id,
                expected_offset = upload.bytes_received,
                received_offset = request.chunk_offset,
                "Out-of-order chunk"
            );
            return Err("The chunk arrived out of order.".into());
        }
        let chunk_size = request.chunk_bytes.len() as u64;
        let max_chunk_size = u64::from(UploadChunk_Request::MAX_CHUNK_SIZE);
        let remaining_bytes = upload.size_bytes - upload.bytes_received;

        if chunk_size == 0 {
            tracing::warn!(connection_id, "Empty chunk rejected");
            return Err("Received an empty chunk (0 bytes).".into());
        }
        if chunk_size > max_chunk_size {
            tracing::warn!(
                connection_id,
                chunk_size,
                max_chunk_size,
                "Chunk exceeds maximum size"
            );
            return Err(format!(
                "Chunk size {chunk_size} bytes exceeds maximum of {max_chunk_size} bytes."
            ));
        }
        if chunk_size > remaining_bytes {
            tracing::warn!(
                connection_id,
                chunk_size,
                remaining_bytes,
                "Chunk exceeds remaining file size"
            );
            return Err(format!(
                "Chunk size {chunk_size} bytes exceeds remaining file size of {remaining_bytes} bytes."
            ));
        }

        // If writing chunk fails, aborts entire file upload sequence
        // TOOD: Think about making partial writes persist, or negotiating sender to resend chunk
        // on failed write
        if let Err(error) = upload.file.write_all(&request.chunk_bytes) {
            tracing::error!(
                connection_id,
                bytes_received = upload.bytes_received,
                %error,
                "Failed to write upload chunk"
            );
            *state = UploadState::Idle; // drops previous Receiving(IncomingFile) and deletes tempdir
            return Err(format!("Write upload: {error}"));
        }
        upload.bytes_received += chunk_size;
        upload.last_chunk_at = Instant::now();
        let bytes_received = upload.bytes_received;
        tracing::trace!(connection_id, chunk_size, bytes_received, "Chunk received");

        // file not complete, so return successful upload
        if bytes_received < upload.size_bytes {
            return Ok(UploadChunk_Response { bytes_received });
        }

        // POST PROCESSING AFTER COMPLETED FILE UPLOAD
        //
        // (yliu) TODO: Maybe add an existing check on top after completion, such as verifying full
        // file sha-256 hash?

        // Move the file out and reserve the agent before releasing the lock.
        let UploadState::Receiving(upload) = std::mem::replace(&mut *state, UploadState::Finishing)
        else {
            unreachable!("only a receiving upload can accept the final chunk");
        };
        drop(state);

        drop(upload.file);
        tracing::info!(connection_id, bytes_received, "File received");
        // Catch callback panics so cleanup and state reset still occur.
        let result = catch_unwind(AssertUnwindSafe(|| (upload.on_complete)(&upload.path)))
            .unwrap_or_else(|_| Err("Upload completion callback panicked.".into()));
        drop(upload.staging_directory);
        *self.state.lock().unwrap() = UploadState::Idle;
        match &result {
            Ok(()) => tracing::info!(connection_id, "Upload postprocessing completed"),
            Err(error) => tracing::error!(connection_id, ?error, "Upload postprocessing failed"),
        }
        result?;
        Ok(UploadChunk_Response { bytes_received })
    }
}

#[cfg(test)]
fn chunk(offset: u64, bytes: impl Into<Vec<u8>>) -> UploadChunk_Request {
    UploadChunk_Request {
        chunk_offset: offset,
        chunk_bytes: bytes.into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn receives_a_plain_file_in_order_on_its_own_connection() {
        let staging_root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        let (completed, result) = std::sync::mpsc::channel();
        uploads
            .begin(1, staging_root.path(), "example.txt", 4, move |path| {
                completed.send(fs::read(path).unwrap()).unwrap();
                Ok(())
            })
            .unwrap();

        assert!(uploads.receive_chunk(2, chunk(0, b"ab")).is_err());
        assert!(uploads.receive_chunk(1, chunk(2, b"cd")).is_err());
        assert_eq!(
            uploads
                .receive_chunk(1, chunk(0, b"ab"))
                .unwrap()
                .bytes_received,
            2
        );
        assert!(result.try_recv().is_err());
        assert_eq!(
            uploads
                .receive_chunk(1, chunk(2, b"cd"))
                .unwrap()
                .bytes_received,
            4
        );
        assert_eq!(result.recv().unwrap(), b"abcd");
        assert!(staging_root.path().read_dir().unwrap().next().is_none());
    }
}

// input validation tests. Invalid filenames and file sizes must leave staging
// untouched, and rejected chunks must allow a retry at the same offset.
#[cfg(test)]
mod validation_tests {
    use super::*;

    #[test]
    fn rejects_invalid_filenames_before_staging() {
        let root = tempfile::tempdir().unwrap();
        let staging_root = root.path().join("staging");
        let uploads = UploadManager::default();

        for name in ["", ".", "..", "a/b", "a\\b", "a\nb", "a\0b"] {
            let result = uploads.begin(1, &staging_root, name, 1, |_| Ok(()));
            assert!(result.is_err(), "accepted filename {name:?}");
        }
        assert!(!staging_root.exists());
    }

    #[test]
    fn rejects_zero_byte_file_before_staging() {
        let root = tempfile::tempdir().unwrap();
        let staging_root = root.path().join("staging");
        let uploads = UploadManager::default();

        assert!(
            uploads
                .begin(1, &staging_root, "file", 0, |_| Ok(()))
                .is_err()
        );
        assert!(!staging_root.exists());
        // Another connection can still begin immediately.
        assert!(
            uploads
                .begin(2, &staging_root, "file", 1, |_| Ok(()))
                .is_ok()
        );
    }

    #[test]
    fn rejects_empty_chunk_without_advancing_offset() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        uploads
            .begin(1, root.path(), "file", 1, |path| {
                assert_eq!(fs::read(path).unwrap(), b"a");
                Ok(())
            })
            .unwrap();

        assert!(uploads.receive_chunk(1, chunk(0, b"")).is_err());
        let ack = uploads.receive_chunk(1, chunk(0, b"a")).unwrap();
        assert_eq!(ack.bytes_received, 1);
    }

    #[test]
    fn rejects_chunk_larger_than_remaining_bytes_without_losing_prefix() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        uploads
            .begin(1, root.path(), "file", 3, |path| {
                assert_eq!(fs::read(path).unwrap(), b"abc");
                Ok(())
            })
            .unwrap();

        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();
        assert!(uploads.receive_chunk(1, chunk(2, b"xy")).is_err());
        let ack = uploads.receive_chunk(1, chunk(2, b"c")).unwrap();
        assert_eq!(ack.bytes_received, 3);
    }

    #[test]
    fn rejects_one_byte_over_chunk_limit_but_accepts_exact_limit() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        let limit = UploadChunk_Request::MAX_CHUNK_SIZE as usize;
        // Both requests fit in the file. Only the per-chunk limit rejects the first.
        let size = limit as u64 + 1;
        uploads
            .begin(1, root.path(), "file", size, move |path| {
                let bytes = fs::read(path).unwrap();
                assert_eq!(bytes.len(), limit + 1);
                assert!(bytes[..limit].iter().all(|&b| b == 1));
                assert_eq!(bytes[limit], 2);
                Ok(())
            })
            .unwrap();

        assert!(
            uploads
                .receive_chunk(1, chunk(0, vec![0; limit + 1]))
                .is_err()
        );
        let ack = uploads.receive_chunk(1, chunk(0, vec![1; limit])).unwrap();
        assert_eq!(ack.bytes_received, limit as u64);
        let last = uploads
            .receive_chunk(1, chunk(ack.bytes_received, vec![2]))
            .unwrap();
        assert_eq!(last.bytes_received, size);
    }
}

// state transition tests. Check how upload requests affect the manager's
// state and whether the original connection can continue after a rejected request.
#[cfg(test)]
mod state_transition_tests {
    use super::*;

    #[track_caller]
    fn assert_idle(uploads: &UploadManager) {
        let state = uploads.state.lock().unwrap();
        assert!(matches!(*state, UploadState::Idle));
    }

    #[track_caller]
    fn assert_receiving(
        uploads: &UploadManager,
        connection_id: u32,
        bytes_received: u64,
        size_bytes: u64,
    ) {
        let state = uploads.state.lock().unwrap();
        let UploadState::Receiving(upload) = &*state else {
            panic!("Expected Receiving state");
        };

        assert_eq!(upload.connection_id, connection_id);
        assert_eq!(upload.bytes_received, bytes_received);
        assert_eq!(upload.size_bytes, size_bytes);
    }

    // The agent restarts mid-transfer and the sender continues without calling begin() again.
    #[test]
    fn rejects_chunk_without_active_upload() {
        let uploads = UploadManager::default();
        assert_idle(&uploads);

        // Valid chunk, but no upload has been initiated.
        let request = UploadChunk_Request {
            chunk_offset: 0,
            chunk_bytes: b"hello".to_vec(),
        };

        assert!(uploads.receive_chunk(1, request).is_err());
        assert_idle(&uploads);
    }

    // A second client tries to upload a file while the first client is still sending data.
    #[test]
    fn rejects_new_upload_from_another_connection() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        // Connection 1 begins uploading a four-byte file.
        uploads
            .begin(1, root.path(), "first.txt", 4, |path| {
                assert_eq!(fs::read(path).unwrap(), b"abcd");
                Ok(())
            })
            .unwrap();
        assert_receiving(&uploads, 1, 0, 4);

        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();
        assert_receiving(&uploads, 1, 2, 4);

        // Connection 2 attempts to start a separate upload.
        let result = uploads.begin(2, root.path(), "second.txt", 4, |_| Ok(()));
        assert!(result.is_err());
        assert_receiving(&uploads, 1, 2, 4);

        // Connection 1 should still be able to finish its original upload.
        let ack = uploads.receive_chunk(1, chunk(2, b"cd")).unwrap();
        assert_eq!(ack.bytes_received, 4);
        assert_idle(&uploads);
    }

    // The sender switches files mid-transfer without reconnecting.
    #[test]
    fn allows_same_connection_to_restart_upload() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        let (completed, result) = std::sync::mpsc::channel();

        // Partially upload the first file.
        uploads
            .begin(1, root.path(), "first.txt", 4, |_| {
                panic!("The abandoned upload should never complete");
            })
            .unwrap();
        assert_receiving(&uploads, 1, 0, 4);

        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();
        assert_receiving(&uploads, 1, 2, 4);

        // Restart with a different file on the same connection.
        uploads
            .begin(1, root.path(), "second.txt", 3, move |path| {
                completed.send(fs::read(path).unwrap()).unwrap();
                Ok(())
            })
            .unwrap();
        assert_receiving(&uploads, 1, 0, 3);

        // The new upload should start at offset zero.
        let ack = uploads.receive_chunk(1, chunk(0, b"xyz")).unwrap();
        assert_eq!(ack.bytes_received, 3);
        assert_idle(&uploads);
        assert_eq!(result.try_recv().unwrap(), b"xyz");

        // Both temporary directories should have been cleaned up.
        assert!(root.path().read_dir().unwrap().next().is_none());
    }

    // The sender misses the final acknowledgement and resends the last chunk.
    #[test]
    fn rejects_chunk_after_upload_completion() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        // Successfully complete a single-chunk upload.
        uploads
            .begin(1, root.path(), "file.txt", 3, |_| Ok(()))
            .unwrap();
        assert_receiving(&uploads, 1, 0, 3);

        uploads.receive_chunk(1, chunk(0, b"abc")).unwrap();
        assert_idle(&uploads);

        // Simulate retransmission of the final chunk.
        assert!(uploads.receive_chunk(1, chunk(0, b"abc")).is_err());
        assert_idle(&uploads);
    }

    // The file transfers successfully, but the installer rejects the archive.
    #[test]
    fn returns_to_idle_after_completion_error() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        uploads
            .begin(1, root.path(), "file.tar.gz", 3, |_| {
                Err("Invalid archive".into())
            })
            .unwrap();
        assert_receiving(&uploads, 1, 0, 3);

        // The final chunk should propagate the callback's error.
        let error = uploads.receive_chunk(1, chunk(0, b"abc")).unwrap_err();
        assert_eq!(error, "Invalid archive");

        // Cleanup should still occur despite the failure.
        assert_idle(&uploads);
        assert!(root.path().read_dir().unwrap().next().is_none());
    }

    // A second client uploads a file immediately after the first client finishes.
    #[test]
    fn accepts_new_upload_after_successful_completion() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        assert_idle(&uploads);

        // Begin the first upload.
        uploads
            .begin(1, root.path(), "first.txt", 4, |_| Ok(()))
            .unwrap();
        assert_receiving(&uploads, 1, 0, 4);

        // Partially receive the file.
        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();
        assert_receiving(&uploads, 1, 2, 4);

        // Complete the first upload.
        uploads.receive_chunk(1, chunk(2, b"cd")).unwrap();
        assert_idle(&uploads);

        // Begin another upload from a different connection.
        uploads
            .begin(2, root.path(), "second.txt", 2, |_| Ok(()))
            .unwrap();
        assert_receiving(&uploads, 2, 0, 2);

        uploads.receive_chunk(2, chunk(0, b"xy")).unwrap();
        assert_idle(&uploads);
    }

    // The sender disconnects mid-transfer and never resumes uploading.
    #[test]
    fn discards_upload_after_idle_timeout() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        uploads
            .begin(1, root.path(), "file.txt", 4, |_| {
                panic!("An expired upload should never complete");
            })
            .unwrap();

        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();

        // A recently active upload should survive cleanup.
        uploads.discard_idle_upload();
        assert_receiving(&uploads, 1, 2, 4);

        // Simulate inactivity without actually waiting 120 seconds.
        {
            let mut state = uploads.state.lock().unwrap();
            let UploadState::Receiving(upload) = &mut *state else {
                panic!("Expected Receiving state");
            };

            upload.last_chunk_at -= UPLOAD_IDLE_LIMIT;
        }

        // The expired upload and its temporary files should be removed.
        uploads.discard_idle_upload();
        assert_idle(&uploads);
        assert!(root.path().read_dir().unwrap().next().is_none());
    }

    // A second client attempts an upload while the first file is being installed.
    #[test]
    fn rejects_new_upload_while_finishing() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        let manager = uploads.clone();
        let staging_root = root.path().to_owned();

        uploads
            .begin(1, root.path(), "first.txt", 3, move |_| {
                // Postprocessing should run without holding the mutex.
                let state = manager.state.try_lock().unwrap();
                assert!(matches!(*state, UploadState::Finishing));
                drop(state);

                // The manager should still reject new uploads.
                let result = manager.begin(2, &staging_root, "second.txt", 3, |_| Ok(()));
                assert!(result.is_err());

                Ok(())
            })
            .unwrap();

        assert_receiving(&uploads, 1, 0, 3);

        uploads.receive_chunk(1, chunk(0, b"abc")).unwrap();
        assert_idle(&uploads);
    }

    // The first chunk succeeds, but the agent cannot write the next chunk to disk.
    #[test]
    fn aborts_upload_after_mid_transfer_write_failure() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        uploads
            .begin(1, root.path(), "first.txt", 6, |_| {
                panic!("A failed upload should never complete");
            })
            .unwrap();
        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();
        assert_receiving(&uploads, 1, 2, 6);

        // Reopen the staged file read-only to force the next write to fail.
        {
            let mut state = uploads.state.lock().unwrap();
            let UploadState::Receiving(upload) = &mut *state else {
                panic!("Expected Receiving state");
            };
            upload.file = File::open(&upload.path).unwrap();
        }

        assert!(uploads.receive_chunk(1, chunk(2, b"cd")).is_err());
        assert_idle(&uploads);
        assert!(root.path().read_dir().unwrap().next().is_none());

        // Another client can immediately start and complete a fresh upload.
        uploads
            .begin(2, root.path(), "second.txt", 2, |_| Ok(()))
            .unwrap();
        let ack = uploads.receive_chunk(2, chunk(0, b"xy")).unwrap();
        assert_eq!(ack.bytes_received, 2);
        assert_idle(&uploads);
    }

    // An unexpected panic during postprocessing should not disable future uploads.
    #[test]
    fn recovers_from_panicking_completion_callback() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();

        uploads
            .begin(1, root.path(), "first.txt", 3, |_| {
                panic!("Simulated postprocessing panic");
            })
            .unwrap();
        assert_receiving(&uploads, 1, 0, 3);

        // The panic should be converted into a service error.
        let error = uploads.receive_chunk(1, chunk(0, b"abc")).unwrap_err();
        assert!(error.contains("panicked"));

        // Normal cleanup should still occur.
        assert_idle(&uploads);
        assert!(root.path().read_dir().unwrap().next().is_none());

        // A subsequent upload should succeed.
        uploads
            .begin(2, root.path(), "second.txt", 2, |_| Ok(()))
            .unwrap();
        uploads.receive_chunk(2, chunk(0, b"xy")).unwrap();
        assert_idle(&uploads);
    }

    // A regular file occupies the path where the staging directory should be.
    #[test]
    fn rejects_upload_when_staging_fails() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        let staging_root = root.path().join("staging");

        // Prevent the staging directory from being created.
        fs::write(&staging_root, b"existing file").unwrap();

        let result = uploads.begin(1, &staging_root, "file.txt", 3, |_| Ok(()));
        assert!(result.is_err());
        assert_idle(&uploads);

        // The existing file should remain untouched.
        assert_eq!(fs::read(&staging_root).unwrap(), b"existing file");

        // Resolve the filesystem issue and retry.
        fs::remove_file(&staging_root).unwrap();
        uploads
            .begin(2, &staging_root, "file.txt", 3, |_| Ok(()))
            .unwrap();
        assert_receiving(&uploads, 2, 0, 3);
    }

    // Two concurrent requests attempt to complete the same upload.
    #[test]
    fn processes_simultaneous_final_chunks_only_once() {
        let root = tempfile::tempdir().unwrap();
        let uploads = UploadManager::default();
        let (completed, result) = std::sync::mpsc::channel();

        uploads
            .begin(1, root.path(), "file.txt", 4, move |path| {
                completed.send(fs::read(path).unwrap()).unwrap();
                Ok(())
            })
            .unwrap();

        uploads.receive_chunk(1, chunk(0, b"ab")).unwrap();
        assert_receiving(&uploads, 1, 2, 4);

        // Synchronize both threads before submitting the final chunk.
        let barrier = std::sync::Barrier::new(2);

        std::thread::scope(|scope| {
            let send_final_chunk = || {
                barrier.wait();
                uploads.receive_chunk(1, chunk(2, b"cd"))
            };

            let first = scope.spawn(send_final_chunk);
            let second = scope.spawn(send_final_chunk);

            let first_result = first.join().unwrap();
            let second_result = second.join().unwrap();

            // Exactly one request should succeed.
            assert_ne!(first_result.is_ok(), second_result.is_ok());
        });

        // The completion callback should execute exactly once.
        assert_eq!(result.try_recv().unwrap(), b"abcd");
        assert!(result.try_recv().is_err());
        assert_idle(&uploads);
    }
}
