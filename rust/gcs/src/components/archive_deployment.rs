use super::Button;
use dioxus::{html::FileData, prelude::*};
use gcs::{deployment::upload_archive, ros::RosNode};

#[component]
pub fn ArchiveDeployment() -> Element {
    let mut url = use_signal(String::new);
    let mut token = use_signal(String::new);
    let mut archive = use_signal(|| None::<FileData>);
    let mut status = use_signal(String::new);
    let mut busy = use_signal(|| false);

    rsx! {
        section { class: "rounded-lg border border-slate-200 bg-whitebg p-4",
            h2 { class: "mb-3 font-semibold", "Deploy a tarball to the Pi" }
            div { class: "flex flex-wrap items-center gap-3",
                input {
                    r#type: "url",
                    aria_label: "Pi agent WebSocket URL",
                    placeholder: "ws://air-04.local:8766",
                    disabled: busy(),
                    value: "{url}",
                    oninput: move |event| url.set(event.value()),
                }
                input {
                    r#type: "password",
                    aria_label: "Pi deployment token",
                    placeholder: "Deployment token",
                    disabled: busy(),
                    value: "{token}",
                    oninput: move |event| token.set(event.value()),
                }
                input {
                    r#type: "file",
                    aria_label: "Deployment tarball",
                    accept: ".tar.gz",
                    disabled: busy(),
                    onchange: move |event| archive.set(event.files().into_iter().next()),
                }
                Button {
                    label: "Upload and install",
                    disabled: busy() || archive.read().is_none() || url.read().trim().is_empty(),
                    onclick: move |_| {
                        let Some(file) = archive.read().clone() else { return };
                        if busy() { return; }
                        let target = url.read().trim().to_owned();
                        let secret = token.read().clone();
                        busy.set(true);
                        status.set("Connecting to the Pi agent".into());
                        spawn(async move {
                            let result = send_file(&target, &secret, file, |message| status.set(message)).await;
                            status.set(match result {
                                Ok(()) => "Bundle installed. It will load on the next autonomy restart.".into(),
                                Err(error) => format!("Deployment failed: {error}"),
                            });
                            busy.set(false);
                        });
                    },
                }
            }
            p { role: "status", class: "mt-3 break-words text-sm text-slate-600", "{status}" }
        }
    }
}

async fn send_file(
    target: &str,
    secret: &str,
    file: FileData,
    mut status: impl FnMut(String),
) -> Result<(), String> {
    let name = file.name();
    let size = file.size();
    #[cfg(not(target_arch = "wasm32"))]
    let read = {
        use tokio::io::AsyncReadExt;
        let mut file = tokio::fs::File::open(file.path())
            .await
            .map_err(|error| format!("Read bundle: {error}"))?;
        async move |range: std::ops::Range<u64>| {
            let mut bytes = vec![0; (range.end - range.start) as usize];
            file.read_exact(&mut bytes)
                .await
                .map_err(|error| format!("Read bundle: {error}"))?;
            Ok(bytes.into())
        }
    };
    #[cfg(target_arch = "wasm32")]
    let read = {
        use wasm_bindgen::JsCast;
        use wasm_bindgen_futures::JsFuture;
        let blob = file
            .inner()
            .downcast_ref::<web_sys::File>()
            .ok_or("Select a local .tar.gz file.")?
            .unchecked_ref::<web_sys::Blob>()
            .clone();
        async move |range: std::ops::Range<u64>| {
            let chunk = blob
                .slice_with_f64_and_f64(range.start as f64, range.end as f64)
                .map_err(|_| "Cannot open part of the selected bundle.")?;
            let array = JsFuture::from(chunk.array_buffer())
                .await
                .map_err(|_| "Cannot read the selected bundle.")?;
            Ok(js_sys::Uint8Array::new(&array).to_vec().into())
        }
    };

    // Keep the mission bridge connection intact while talking to the Pi agent.
    let (node, mut driver) = RosNode::new(16);
    let driver_task = spawn(async move {
        let _ = driver.spin().await;
    });
    let result = async {
        node.connect(target)
            .await
            .map_err(|error| error.to_string())?;
        upload_archive(&node, secret, &name, size, read, |sent| {
            if sent == size {
                status("Waiting for the Pi to validate and install the bundle".into());
            } else {
                status(format!("Uploading bundle ({}%)", sent * 100 / size));
            }
        })
        .await
    }
    .await;
    driver_task.cancel();
    result
}
