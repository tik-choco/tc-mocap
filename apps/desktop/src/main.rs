use mocap_desktop::{
    Desktop, admin_startup_message,
    config::{Cli, HELP, parse_cli},
};

#[tokio::main]
async fn main() {
    tracing_subscriber::fmt()
        .with_env_filter("mocap_desktop=info,mocap_local_server=info")
        .with_target(false)
        .init();
    if let Err(error) = run().await {
        eprintln!("{error}");
        std::process::exit(1);
    }
}
async fn run() -> mocap_desktop::Result<()> {
    match parse_cli(std::env::args().skip(1))? {
        Cli::Help => print!("{HELP}"),
        Cli::Run {
            config,
            print_config,
            open,
        } => {
            if print_config {
                let mut value = serde_json::to_value(&config)?;
                value["demo"] = serde_json::json!(config.demo);
                if config.demo {
                    value["data_dir"] = serde_json::json!(config.data_dir.join("demo"));
                    value["auto_download_models"] = serde_json::json!(false);
                }
                println!("{}", serde_json::to_string_pretty(&value)?);
                return Ok(());
            }
            let first_run = !config.data_dir.join("config.json").exists();
            config.save()?;
            let app = Desktop::start(*config).await?;
            let admin_url = format!("http://{}/", app.admin_addr);
            let open = open.unwrap_or(first_run);
            println!("{}", admin_startup_message(&admin_url, open));
            if open {
                open_browser(&admin_url);
            }
            tracing::info!("local tracking service started");
            tokio::signal::ctrl_c().await?;
            app.stop().await;
        }
    }
    Ok(())
}

fn open_browser(url: &str) {
    #[cfg(windows)]
    let result = std::process::Command::new("explorer.exe").arg(url).spawn();
    #[cfg(not(windows))]
    let result = std::process::Command::new("xdg-open").arg(url).spawn();
    if result.is_err() {
        eprintln!(
            "Could not open the browser automatically. Open {url} in your browser to continue setup."
        );
    }
}
