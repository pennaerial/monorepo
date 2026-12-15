use crate::server::ros_service;
use foxglove::websocket::service::Service;
use ros_interfaces::upload_interfaces::srv::{
    UploadChunk, UploadChunk_Request, UploadChunk_Response,
};
use std::{
    fs::{self, File},
    io::Write,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use tempfile::TempDir;

const UPLOAD_IDLE_LIMIT: Duration = Duration::from_secs(120);

#[derive(Clone, Default)]
pub(crate) struct FileUploads {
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

impl FileUploads {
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
            return Err("Choose a valid filename.".into());
        }
        if size_bytes == 0 {
            return Err("Choose a nonempty file.".into());
        }

        let mut state = self.state.lock().unwrap();
        state.discard_idle_upload();
        match &*state {
            UploadState::Finishing => {
                return Err("The Pi is processing another upload. Try again shortly.".into());
            }
            UploadState::Receiving(upload) if upload.connection_id != connection_id => {
                return Err("Another file is uploading. Try again shortly.".into());
            }
            // The same connection may restart its upload.
            UploadState::Idle | UploadState::Receiving(_) => {}
        }

        let storage_error = |error| format!("Store upload: {error}");
        fs::create_dir_all(staging_root).map_err(storage_error)?;
        let staging_directory = TempDir::new_in(staging_root).map_err(storage_error)?;
        let path = staging_directory.path().join(filename);
        let file = File::create(&path).map_err(storage_error)?;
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
        Ok(UploadChunk_Request::MAX_CHUNK_SIZE)
    }

    pub(crate) fn chunk_service(&self, name: &str) -> Service {
        let uploads = self.clone();
        ros_service::<UploadChunk>(name, move |client_id, request| {
            uploads.receive_chunk(client_id.into(), request)
        })
    }

    /// Called by the agent timer to remove abandoned temporary files.
    pub(crate) fn discard_idle_upload(&self) {
        self.state.lock().unwrap().discard_idle_upload();
    }

    fn receive_chunk(
        &self,
        connection_id: u32,
        request: UploadChunk_Request,
    ) -> Result<UploadChunk_Response, String> {
        let mut state = self.state.lock().unwrap();
        state.discard_idle_upload();
        let upload = match &mut *state {
            UploadState::Receiving(upload) if upload.connection_id == connection_id => upload,
            _ => {
                return Err("No active upload for this connection. Begin the upload again.".into());
            }
        };
        if request.chunk_offset != upload.bytes_received {
            return Err("The chunk arrived out of order.".into());
        }
        let chunk_size = request.chunk_bytes.len() as u64;
        if chunk_size == 0
            || chunk_size > u64::from(UploadChunk_Request::MAX_CHUNK_SIZE)
            || chunk_size > upload.size_bytes - upload.bytes_received
        {
            return Err("Chunk exceeds the upload limits or is empty.".into());
        }
        if let Err(error) = upload.file.write_all(&request.chunk_bytes) {
            *state = UploadState::Idle;
            return Err(format!("Write upload: {error}"));
        }
        upload.bytes_received += chunk_size;
        upload.last_chunk_at = Instant::now();
        let bytes_received = upload.bytes_received;
        if bytes_received < upload.size_bytes {
            return Ok(UploadChunk_Response { bytes_received });
        }

        // Move the file out and reserve the agent before releasing the lock.
        let UploadState::Receiving(upload) = std::mem::replace(&mut *state, UploadState::Finishing)
        else {
            unreachable!("only a receiving upload can accept the final chunk");
        };
        drop(state);

        drop(upload.file);
        let result = (upload.on_complete)(&upload.path);
        drop(upload.staging_directory);
        *self.state.lock().unwrap() = UploadState::Idle;
        result?;
        Ok(UploadChunk_Response { bytes_received })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn receives_a_plain_file_in_order_on_its_own_connection() {
        let staging_root = tempfile::tempdir().unwrap();
        let uploads = FileUploads::default();
        let (completed, result) = std::sync::mpsc::channel();
        uploads
            .begin(1, staging_root.path(), "example.txt", 4, move |path| {
                completed.send(fs::read(path).unwrap()).unwrap();
                Ok(())
            })
            .unwrap();
        let chunk = |offset, bytes: &[u8]| UploadChunk_Request {
            chunk_offset: offset,
            chunk_bytes: bytes.to_vec(),
        };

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
