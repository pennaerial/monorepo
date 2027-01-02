use std::io;

pub fn assert_unexpected_eof(error: &transport::Error) {
    let transport::Error::Codec(cdr::Error::Io(source)) = error else {
        panic!("expected a CDR I/O error, got {error:?}");
    };
    assert_eq!(source.kind(), io::ErrorKind::UnexpectedEof);
}
