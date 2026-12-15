use agent::server::AgentServer;
use std::env;
use std::{
    error::Error,
    fmt,
    time::{SystemTime, UNIX_EPOCH},
};
use tracing::{Event, Subscriber};
use tracing_subscriber::{
    EnvFilter,
    filter::LevelFilter,
    fmt::{FmtContext, FormatEvent, FormatFields, format::Writer},
    registry::LookupSpan,
};

struct AgentLogFormat;

impl<S, N> FormatEvent<S, N> for AgentLogFormat
where
    S: Subscriber + for<'a> LookupSpan<'a>,
    N: for<'a> FormatFields<'a> + 'static,
{
    fn format_event(
        &self,
        ctx: &FmtContext<'_, S, N>,
        mut writer: Writer<'_>,
        event: &Event<'_>,
    ) -> fmt::Result {
        let elapsed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|_| fmt::Error)?;
        let hours = elapsed.as_secs() / 3600 % 24;
        let minutes = elapsed.as_secs() / 60 % 60;
        let seconds = elapsed.as_secs() % 60;
        write!(
            writer,
            "[{hours:02}:{minutes:02}:{seconds:02}] [{}] ",
            event.metadata().level()
        )?;
        ctx.field_format().format_fields(writer.by_ref(), event)?;
        writeln!(writer)
    }
}

// uses single thread
#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<(), Box<dyn Error>> {
    tracing_subscriber::fmt()
        .event_format(AgentLogFormat)
        .with_env_filter(
            EnvFilter::builder()
                .with_default_directive(LevelFilter::INFO.into())
                .parse_lossy(
                    std::env::var("RUST_LOG").unwrap_or_else(|_| "info,foxglove=warn".into()),
                ),
        )
        .init();

    let namespace_id: u8 = env::var("AGENT_NS_ID")
        .unwrap_or_else(|_| "0".to_owned())
        .parse()?;

    let port: u16 = env::var("AGENT_PORT")
        .unwrap_or_else(|_| "8766".to_owned())
        .parse()?;

    let mut agent = AgentServer::start(namespace_id, "0.0.0.0", port).await?;
    if let Some(config) = agent::server::ArchiveDeploymentConfig::from_env()? {
        agent.enable_archive_deployment(config)?;
    }
    let shutdown = tokio::select! {
        _ = agent.spin() => Ok(()),
        result = tokio::signal::ctrl_c() => result,
    };
    agent.stop().await;
    shutdown?;
    tracing::info!("Pi agent stopped");
    Ok(())
}
