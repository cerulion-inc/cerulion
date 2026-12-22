#!/bin/bash
# Recorded run of install_rust.sh and install.sh from main and from 5c086f39,
# each in its own fresh HOME, with Homebrew rustup and no rustc or cargo on PATH.
set -u
. "$PROOF/session-lib.sh"

fresh_env() {
  H="$RUNNER_TEMP/home-$1"
  rm -rf "$H"
  mkdir -p "$H"
  export HOME="$H" CARGO_HOME="$H/.cargo" RUSTUP_HOME="$H/.rustup"
}

show_links() {
  echo "--- $CARGO_HOME/bin ---"
  ls -la "$CARGO_HOME/bin" 2>&1 || true
}

echo "=== starting state ==="
run sw_vers
run uname -m
echo "PATH=$PATH"
run command -v rustc
run command -v cargo
run command -v rustup
run env RUSTUP_AUTO_INSTALL=0 rustup --version
ls -la /opt/homebrew/bin/rustc /opt/homebrew/bin/cargo 2>&1 || true
cat /opt/homebrew/bin/rustup

echo; echo "=== 1. main: install_rust.sh (cerulion-install-rust) ==="
fresh_env main-r1
run_with_input 300 none sh "$RUNNER_TEMP/scripts/main/install_rust.sh"
show_links

echo; echo "=== 2. main: install.sh with the archive built from main ==="
fresh_env main-r2
mkdir -p "$RUNNER_TEMP/dest-main"
run_with_input 300 none sh "$RUNNER_TEMP/scripts/main/install.sh" --version v2.2.0 --dir "$RUNNER_TEMP/dest-main" --base-url "file://$RUNNER_TEMP/fixtures/main" --no-modify-path
echo "--- install dir ---"; ls -la "$RUNNER_TEMP/dest-main"
show_links

echo; echo "=== 3. 5c086f39: install_rust.sh (cerulion-install-rust) ==="
fresh_env fixed-r1
run_with_input 300 none sh "$RUNNER_TEMP/scripts/fixed/install_rust.sh"
show_links
run env RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/rustc" --version
run env RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/cargo" --version

echo; echo "=== 4. 5c086f39: install.sh with the archive built from 5c086f39 ==="
fresh_env fixed-r2
mkdir -p "$RUNNER_TEMP/dest-fixed"
run_with_input 300 none sh "$RUNNER_TEMP/scripts/fixed/install.sh" --version v2.2.0 --dir "$RUNNER_TEMP/dest-fixed" --base-url "file://$RUNNER_TEMP/fixtures/fixed" --no-modify-path
echo "--- install dir ---"; ls -la "$RUNNER_TEMP/dest-fixed"
show_links
export PATH="$CARGO_HOME/bin:$PATH"
run rustc --version
echo; echo "[$(stamp)] === session end ==="
