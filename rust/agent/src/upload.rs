use crate::server::ros_service;
use foxglove::websocket::service::Service;
use ros_interfaces::pennair_upload_interfaces::srv::{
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
pub(crate) struct FileUploads(Arc<Mutex<UploadState>>);

/// One transfer or completion action can run at a time.
#[derive(Default)]
struct UploadState {
    active: Option<IncomingFile>,
    finishing: bool,
}

impl UploadState {
    fn discard_idle_upload(&mut self) {
        if self
            .active
            .as_ref()
            .is_some_and(|upload| upload.last_chunk_at.elapsed() >= UPLOAD_IDLE_LIMIT)
        {
            self.active = None;
        }
    }
}

type OnUploadComplete = Box<dyn FnOnce(&Path) -> Result<(), String> + Send>;

struct IncomingFile {
    connection_id: u32,
    size_bytes: u64,
    bytes_received: u64,
    last_chunk_at: Instant,
    file: File,
    path: PathBuf,
    staging_directory: TempDir,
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

        let mut state = self.0.lock().unwrap();
        state.discard_idle_upload();
        if state.finishing {
            return Err("The Pi is processing another upload. Try again shortly.".into());
        }
        if state
            .active
            .as_ref()
            .is_some_and(|upload| upload.connection_id != connection_id)
        {
            return Err("Another file is uploading. Try again shortly.".into());
        }

        let storage_error = |error| format!("Store upload: {error}");
        fs::create_dir_all(staging_root).map_err(storage_error)?;
        let staging_directory = TempDir::new_in(staging_root).map_err(storage_error)?;
        let path = staging_directory.path().join(filename);
        let file = File::create(&path).map_err(storage_error)?;
        state.active = Some(IncomingFile {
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
        self.0.lock().unwrap().discard_idle_upload();
    }

    fn receive_chunk(
        &self,
        connection_id: u32,
        request: UploadChunk_Request,
    ) -> Result<UploadChunk_Response, String> {
        let mut state = self.0.lock().unwrap();
        state.discard_idle_upload();
        let upload = state
            .active
            .as_mut()
            .filter(|upload| upload.connection_id == connection_id)
            .ok_or("No active upload for this connection. Begin the upload again.")?;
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
            state.active = None;
            return Err(format!("Write upload: {error}"));
        }
        upload.bytes_received += chunk_size;
        upload.last_chunk_at = Instant::now();
        let bytes_received = upload.bytes_received;
        if bytes_received < upload.size_bytes {
            return Ok(UploadChunk_Response { bytes_received });
        }

        let IncomingFile {
            file,
            path,
            staging_directory,
            on_complete,
            ..
        } = state.active.take().unwrap();
        state.finishing = true;
        drop(state);

        // Close the file and release the lock before running the caller's action.
        drop(file);
        let result = on_complete(&path);
        drop(staging_directory);
        self.0.lock().unwrap().finishing = false;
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
