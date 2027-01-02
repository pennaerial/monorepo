use crate::agent_transport::{FoxgloveConfig, TransportConfig};
use std::env;
use std::error::Error;
use std::num::ParseIntError;

pub struct AgentConfig {
    pub namespace_id: u8,
    pub transport: TransportConfig,
}

impl AgentConfig {
    pub fn from_env() -> Result<Self, Box<dyn Error>> {
        let namespace_id = env::var("AGENT_NS_ID")
            .unwrap_or_else(|_| "0".to_owned())
            .parse()?;
        let backend = env::var("AGENT_TRANSPORT").unwrap_or_else(|_| "foxglove".into());
        let transport = match backend.as_str() {
            "foxglove" => TransportConfig::Foxglove(FoxgloveConfig::from_env()?),
            "zenoh" => {
                let config = zenoh::Config::from_json5("{ mode: 'peer' }")
                    .map_err(transport::Error::backend)?;
                TransportConfig::Zenoh(config)
            }
            _ => return Err("AGENT_TRANSPORT must be 'foxglove' or 'zenoh'".into()),
        };

        Ok(Self {
            namespace_id,
            transport,
        })
    }
}

impl FoxgloveConfig {
    fn from_env() -> Result<Self, ParseIntError> {
        Ok(Self {
            host: env::var("AGENT_HOST").unwrap_or_else(|_| "0.0.0.0".into()),
            port: env::var("AGENT_PORT")
                .unwrap_or_else(|_| "8766".into())
                .parse()?,
        })
    }
}
