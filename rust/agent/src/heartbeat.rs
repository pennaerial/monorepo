
pub type NamespaceId = u8;

#[derive(Copy, Clone, Debug)]
pub struct AgentHeartbeat {
    pub namespace_id: NamespaceId,
    pub port: u16,
}

// TODO: add transport field after adding in zenoh transport functionality
impl AgentHeartbeat {
    pub fn to_bytes(&self) -> [u8; 5] {
        let port = self.port.to_be_bytes();
        [b'P', b'A', self.namespace_id, port[0], port[1]]
    }


    #[allow(dead_code)] // used in gcs for discovery
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != 5 || &bytes[..2] != b"PA" {
            return None;
        }

        Some(Self {
            namespace_id: bytes[2],
            port: u16::from_be_bytes([bytes[3], bytes[4]]),
        })
    }
}
