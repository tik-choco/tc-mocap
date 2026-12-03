set windows-shell := ["powershell.exe", "-NoLogo", "-Command"]

# List recipes
default:
    just --list

# Build the desktop app and the SteamVR driver DLL (debug)
build:
    cargo build -p mocap-desktop -p mocap-steamvr-driver --locked

# Build the optimized desktop app and the SteamVR driver DLL (placed next to the exe)
release:
    cargo build -p mocap-desktop -p mocap-steamvr-driver --release --locked

# Build and run the desktop app (debug); extra arguments go to the app
run *args: build
    cargo run -p mocap-desktop --locked -- {{ args }}

# Build and run the optimized desktop app; extra arguments go to the app
run-release *args: release
    cargo run -p mocap-desktop --release --locked -- {{ args }}

# Format Rust and check formatting
format:
    cargo fmt --all

# Lint (clippy, warnings are errors) and PWA typecheck
lint:
    cargo clippy --workspace --all-targets -- -D warnings
    npm --prefix apps/mobile-web run typecheck

# Unit tests (Rust + PWA)
unit:
    cargo test --workspace
    npm --prefix apps/mobile-web test
    node --test apps/desktop/ui/test

# Protocol golden tests (Rust encoder and TypeScript decoder)
protocol-golden:
    cargo test -p mocap-protocol golden
    npm --prefix apps/mobile-web test -- golden

# Replay synthetic scenarios through the processing chain (synthetic data only)
synthetic-replay:
    cargo test -p mocap-eval
    cargo test -p mocap-desktop
    cargo run -p mocap-eval --release -- suite > target/eval-suite.json

# Static privacy checks (no external URLs, no audio capture, no public STUN)
privacy-audit:
    npm --prefix apps/mobile-web run build
    node scripts/privacy-audit.mjs

# Fusion micro-benchmark (release, synthetic). GPU/ORT benchmark: see specs/hardware-test-procedures.md
benchmark:
    cargo test -p mocap-body-fusion --release -- --ignored --nocapture

# Build the PWA and the desktop app for offline distribution
package-offline:
    npm --prefix apps/mobile-web run build
    just release
