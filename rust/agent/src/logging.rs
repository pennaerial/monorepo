use std::{
    fmt,
    io::{self, IsTerminal},
    time::{SystemTime, UNIX_EPOCH},
};
use tracing::{Event, Level, Subscriber};
use tracing_subscriber::{
    EnvFilter,
    filter::LevelFilter,
    fmt::{FmtContext, FormatEvent, FormatFields, format::Writer},
    registry::LookupSpan,
};

pub(super) fn init() {
    tracing_subscriber::fmt()
        .event_format(AgentLogFormat {
            color: io::stdout().is_terminal() && std::env::var_os("NO_COLOR").is_none(),
        })
        .with_env_filter(
            EnvFilter::builder()
                .with_default_directive(LevelFilter::INFO.into())
                .parse_lossy(
                    std::env::var("RUST_LOG")
                        .unwrap_or_else(|_| "info,agent=debug,foxglove=warn".into()),
                ),
        )
        .init();
}

struct AgentLogFormat {
    color: bool,
}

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
        let level = *event.metadata().level();
        write!(writer, "[{hours:02}:{minutes:02}:{seconds:02}] ")?;
        if self.color {
            let code = match level {
                Level::ERROR => 31,
                Level::WARN => 33,
                Level::INFO => 32,
                Level::DEBUG => 34,
                Level::TRACE => 35,
            };
            write!(writer, "\x1b[{code}m[{level}]\x1b[0m ")?;
        } else {
            write!(writer, "[{level}] ")?;
        }
        ctx.field_format().format_fields(writer.by_ref(), event)?;
        writeln!(writer)
    }
}
