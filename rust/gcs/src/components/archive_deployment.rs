use super::Button;
use dioxus::{html::FileData, prelude::*};
use gcs::{deployment::upload_archive, ros::RosNode};
use tokio::io::AsyncReadExt;

/// Mission Control form for choosing a Pi and uploading a prebuilt archive.
#[component]
pub fn ArchiveDeployment() -> Element {
    let mut agent_url = use_signal(String::new);
    let mut deployment_token = use_signal(String::new);
    let mut selected_archive = use_signal(|| None::<FileData>);
    let mut deployment_status = use_signal(String::new);
    let mut deployment_in_progress = use_signal(|| false);

    rsx! {
        section { class: "rounded-lg border border-slate-200 bg-whitebg p-4",
            h2 { class: "mb-3 font-semibold", "Deploy a tarball to the Pi" }
            div { class: "flex flex-wrap items-center gap-3",
                input {
                    r#type: "url",
                    aria_label: "Pi agent WebSocket URL",
                    placeholder: "ws://air-04.local:8766",
                    disabled: deployment_in_progress(),
                    value: "{agent_url}",
                    oninput: move |event| agent_url.set(event.value()),
                }
                input {
                    r#type: "password",
                    aria_label: "Pi deployment token",
                    placeholder: "Deployment token",
                    disabled: deployment_in_progress(),
                    value: "{deployment_token}",
                    oninput: move |event| deployment_token.set(event.value()),
                }
                input {
                    r#type: "file",
                    aria_label: "Deployment tarball",
                    accept: ".tar.gz",
                    disabled: deployment_in_progress(),
                    onchange: move |event| selected_archive.set(event.files().into_iter().next()),
                }
                Button {
                    label: "Upload and install",
                    disabled: deployment_in_progress() || selected_archive.read().is_none() || agent_url.read().trim().is_empty(),
                    onclick: move |_| {
                        let Some(archive_file) = selected_archive.read().clone() else { return };
                        if deployment_in_progress() { return; }
                        let target_url = agent_url.read().trim().to_owned();
                        let token = deployment_token.read().clone();
                        deployment_in_progress.set(true);
                        deployment_status.set("Connecting to the Pi agent".into());
                        spawn(async move {
                            let upload_result = upload_selected_archive(&target_url, &token, archive_file, |message| deployment_status.set(message)).await;
                            deployment_status.set(match upload_result {
                                Ok(()) => "Bundle installed. The default autonomy service still uses the local ROS workspace.".into(),
                                Err(error) => format!("Deployment failed: {error}"),
                            });
                            deployment_in_progress.set(false);
                        });
                    },
                }
            }
            p { role: "status", class: "mt-3 break-words text-sm text-slate-600", "{deployment_status}" }
        }
    }
}

/// Reads the selected file in chunks and opens a connection for this upload.
/// Reports progress and closes the upload connection when the request finishes.
async fn upload_selected_archive(
    agent_url: &str,
    deployment_token: &str,
    selected_archive: FileData,
    mut report_status: impl FnMut(String),
) -> Result<(), String> {
    let filename = selected_archive.name();
    let archive_size_bytes = selected_archive.size();
    // The desktop file picker gives us a path, so read from the open file in order.
    let mut file = tokio::fs::File::open(selected_archive.path())
        .await
        .map_err(|error| format!("Read bundle: {error}"))?;
    let read_chunk = async move |range: std::ops::Range<u64>| {
        let mut bytes = vec![0; (range.end - range.start) as usize];
        file.read_exact(&mut bytes)
            .await
            .map_err(|error| format!("Read bundle: {error}"))?;
        Ok(bytes.into())
    };

    // Keep the mission bridge connection intact while talking to the Pi agent.
    let (agent_node, mut agent_connection) = RosNode::new(16);
    let connection_task = spawn(async move {
        let _ = agent_connection.spin().await;
    });
    let upload_result = async {
        agent_node
            .connect(agent_url)
            .await
            .map_err(|error| error.to_string())?;
        upload_archive(
            &agent_node,
            deployment_token,
            &filename,
            archive_size_bytes,
            read_chunk,
            |bytes_uploaded| {
                if bytes_uploaded == archive_size_bytes {
                    report_status("Waiting for the Pi to validate and install the bundle".into());
                } else {
                    report_status(format!(
                        "Uploading bundle ({}%)",
                        bytes_uploaded * 100 / archive_size_bytes
                    ));
                }
            },
        )
        .await
    }
    .await;
    connection_task.cancel();
    upload_result
}
