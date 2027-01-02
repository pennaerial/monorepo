use agent::agent_transport;
use agent::config::AgentConfig;
use agent::server::{AgentServer, ArchiveDeploymentConfig};
use agent_transport::{
    AgentTransport, FoxgloveAgentTransport, TransportConfig, ZenohAgentTransport,
};
use std::error::Error;

mod logging;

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
            run(transport).await
        }
        TransportConfig::Zenoh(settings) => {
            tracing::debug!(
                mode = %settings.get_json("mode").unwrap_or_else(|_| "unknown".into()),
                "Zenoh config"
            );
            let transport =
                ZenohAgentTransport::connect(settings, agent_config.namespace_id).await?;
            run(transport).await
        }
    }
}

async fn run<A: AgentTransport>(transport: A) -> Result<(), Box<dyn Error>> {
    let archive_config = ArchiveDeploymentConfig::from_env()?;
    let mut agent = AgentServer::start(transport, archive_config).await?;
    let shutdown = tokio::select! {
        _ = agent.spin() => Ok(()),
        result = tokio::signal::ctrl_c() => result,
    };
    agent.stop().await?;
    shutdown?;
    tracing::info!("Pi agent stopped");
    Ok(())
}
