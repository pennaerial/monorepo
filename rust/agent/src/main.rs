use agent_transport::{
    AgentTransport, FoxgloveAgentTransport, TransportConfig, ZenohAgentTransport,
};
use config::AgentConfig;
use server::AgentServer;
use std::error::Error;

mod agent_transport;
mod config;
mod heartbeat;
mod logging;
mod server;
mod timer;

// zenoh needs multi_thread runtime
#[tokio::main(flavor = "multi_thread", worker_threads = 1)]
async fn main() -> Result<(), Box<dyn Error>> {
    logging::init();

    let agent_config = AgentConfig::from_env()?;

    match agent_config.transport {
        TransportConfig::Foxglove(settings) => {
            tracing::debug!(
                host = %settings.host,
                port = settings.port,
                "Foxglove config"
            );
            let transport =
                FoxgloveAgentTransport::connect(settings, agent_config.namespace_id).await?;
            run(agent_config.namespace_id, transport).await
        }
        TransportConfig::Zenoh(settings) => {
            tracing::debug!(
                mode = %settings.get_json("mode").unwrap_or_else(|_| "unknown".into()),
                "Zenoh config"
            );
            let transport = ZenohAgentTransport::connect(settings).await?;
            run(agent_config.namespace_id, transport).await
        }
    }
}

async fn run<A: AgentTransport>(namespace_id: u8, transport: A) -> Result<(), Box<dyn Error>> {
    let mut agent = AgentServer::start(namespace_id, transport).await?;
    let shutdown = tokio::select! {
        _ = agent.spin() => Ok(()),
        result = tokio::signal::ctrl_c() => result,
    };
    agent.stop().await?;
    shutdown?;
    tracing::info!("Pi agent stopped");
    Ok(())
}
