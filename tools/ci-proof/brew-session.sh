#!/bin/bash
# Recorded Homebrew route: temporary local tap, caveats step, then the three commands.
set -u
. "$PROOF/session-lib.sh"
export HOMEBREW_NO_AUTO_UPDATE=1 HOMEBREW_NO_INSTALL_CLEANUP=1 HOMEBREW_NO_ENV_HINTS=1

echo "=== starting state ==="
run sw_vers
run uname -m
run brew --version
echo "PATH=$PATH"
echo "HOME=$HOME CARGO_HOME=$CARGO_HOME RUSTUP_HOME=$RUSTUP_HOME"
run command -v rustc; rc_rustc=$?
run command -v cargo; rc_cargo=$?
run command -v rustup
run env RUSTUP_AUTO_INSTALL=0 rustup --version
if [ "$rc_rustc" -eq 0 ] || [ "$rc_cargo" -eq 0 ]; then
  echo "STARTING STATE WRONG: rustc or cargo is on PATH"; exit 90
fi
echo "starting state OK: no rustc, no cargo on PATH"
ls -la /opt/homebrew/bin/rustup; cat /opt/homebrew/bin/rustup

echo; echo "=== brew install from the temporary local tap (archive built from 5c086f39) ==="
TAPDIR="$(brew --repository)/Library/Taps/local/homebrew-cerulion-check"
mkdir -p "$TAPDIR/Formula"
cp "$RUNNER_TEMP/taps/fixed/cerulion.rb" "$TAPDIR/Formula/cerulion.rb"
echo "Homebrew asks to trust a formula from a tap it does not ship; the answer y is fed explicitly."
run_with_input 300 yes brew install local/cerulion-check/cerulion
run brew list --versions cerulion
run brew info local/cerulion-check/cerulion
ls -la "$(brew --prefix)/bin" | grep cerulion || true

echo; echo "=== the step the formula caveats give users ==="
run_with_input 300 none cerulion-install-rust
ls -la "$CARGO_HOME/bin" || true

echo; echo "=== put Cargo's programs on PATH, as the caveats say ==="
export PATH="$CARGO_HOME/bin:$PATH"
echo "PATH=$PATH"
run rustc --version
run cargo --version

echo; echo "=== cerulion --version ==="
run cerulion --version

echo; echo "=== cerulion doctor ==="
run cerulion doctor

echo; echo "=== one real node build ==="
cd "$HOME" || exit 91
run cerulion workspace create demo --starter obstacle_avoidance
cd demo || exit 91
run_with_input 900 none cerulion node build laser_scanner --release
find . -path '*release*' -name '*laser_scanner*' | head
echo; echo "[$(stamp)] === session end ==="
