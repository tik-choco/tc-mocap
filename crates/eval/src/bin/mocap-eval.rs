//! Local-only replay CLI. JSON goes to stdout; the summary table goes to stderr.
use mocap_eval::{
    EvalOptions, SCENARIOS, SuiteReport, evaluate, evaluate_hand_sweep, evaluate_head_hand_suite,
    evaluate_suite,
};
use std::io::{self, Write};

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "help" | "--help" | "-h") {
        println!(
            "mocap-eval <suite|head-hand|hand-sweep|{}> [--no-protocol]\nJSON: stdout; summary: stderr. No network I/O.",
            SCENARIOS.join("|")
        );
        return Ok(());
    }
    if args[0] == "head-hand" {
        if args.len() != 1 {
            return Err("head-hand takes no options (direct fusion fixture)".into());
        }
        let report = evaluate_head_hand_suite()?;
        serde_json::to_writer_pretty(io::stdout().lock(), &report)?;
        writeln!(io::stdout().lock())?;
        return Ok(());
    }
    if args[0] == "hand-sweep" {
        if args.len() != 1 {
            return Err("hand-sweep takes no options (direct fusion fixture)".into());
        }
        serde_json::to_writer_pretty(io::stdout().lock(), &evaluate_hand_sweep()?)?;
        writeln!(io::stdout().lock())?;
        return Ok(());
    }
    if args.len() > 2 || args.get(1).is_some_and(|arg| arg != "--no-protocol") {
        return Err("unknown CLI option".into());
    }
    let options = EvalOptions {
        protocol_roundtrip: args.len() == 1,
        ..EvalOptions::default()
    };
    let suite = if args[0] == "suite" {
        evaluate_suite(&options)?
    } else {
        SuiteReport {
            disclaimer: mocap_eval::DISCLAIMER.into(),
            reports: vec![evaluate(&args[0], &options)?],
        }
    };
    serde_json::to_writer_pretty(io::stdout().lock(), &suite)?;
    writeln!(io::stdout().lock())?;
    eprintln!("{}", suite.summary_table());
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("mocap-eval: {error}");
        std::process::exit(1);
    }
}
