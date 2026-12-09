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

#[cfg(test)]
mod tests {
    use super::AgentHeartbeat;

    #[test]
    fn encodes_expected_bytes() {
        let heartbeat = AgentHeartbeat {
            namespace_id: 12,
            port: 8766,
        };

        assert_eq!(heartbeat.to_bytes(), [b'P', b'A', 12, 0x22, 0x3e]);
    }

    #[test]
    fn decodes_known_bytes() {
        let heartbeat = AgentHeartbeat::from_bytes(&[b'P', b'A', 12, 0x22, 0x3e])
            .expect("valid heartbeat");

        assert_eq!(heartbeat.namespace_id, 12);
        assert_eq!(heartbeat.port, 8766);
    }

    #[test]
    fn rejects_malformed_packets() {
        let cases: [(&str, &[u8]); 4] = [
            ("empty packet", &[]),
            ("short packet", &[b'P', b'A', 12, 0x22]),
            ("trailing byte", &[b'P', b'A', 12, 0x22, 0x3e, 0]),
            ("wrong header", &[b'P', b'X', 12, 0x22, 0x3e]),
        ];

        for (name, bytes) in cases {
            assert!(
                AgentHeartbeat::from_bytes(bytes).is_none(),
                "decoder accepted {name}"
            );
        }
    }
}
