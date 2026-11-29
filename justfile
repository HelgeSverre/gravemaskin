core := "src/Gravemaskin.Core/Gravemaskin.Core.fsproj"
client := "src/Gravemaskin/Gravemaskin.fsproj"
tests := "tests/Gravemaskin.Tests/Gravemaskin.Tests.fsproj"
solution := "Gravemaskin.slnx"
dotnet := "PATH=\"$PWD/.dotnet:$PATH\" dotnet"

[private]
default:
    @just --list

# Ensure a compatible SDK is available (install into .dotnet/ if needed).
[private]
[unix]
_sdk:
    #!/usr/bin/env bash
    set -euo pipefail
    if PATH="$PWD/.dotnet:$PATH" dotnet --version >/dev/null 2>&1; then exit 0; fi
    echo "No SDK satisfying global.json found — installing into .dotnet/"
    installer="${TMPDIR:-/tmp}/gravemaskin-dotnet-install.sh"
    curl -fsSL https://dot.net/v1/dotnet-install.sh -o "$installer"
    bash "$installer" --jsonfile global.json --install-dir "$PWD/.dotnet"

[private]
[windows]
_sdk:
    @dotnet --version >nul 2>&1 || echo "No SDK satisfying global.json. Install it with dotnet-install.ps1."

# Run the game.
[group('run')]
run: _sdk
    {{ dotnet }} run --project {{ client }}

# Run N frames headless-ish and write a screenshot (smoke/visual check).
[group('run')]
shot path="screenshot.bmp" frames="180": _sdk
    {{ dotnet }} run --project {{ client }} -- --frames {{ frames }} --screenshot {{ path }}

# Restore dependencies.
[group('build')]
restore: _sdk
    {{ dotnet }} restore {{ solution }}

# Build solution.
[group('build')]
build: _sdk
    {{ dotnet }} build {{ solution }}

# Build solution (Release).
[group('build')]
release-build: _sdk
    {{ dotnet }} build {{ solution }} -c Release

# Clean build output.
[group('build')]
clean: _sdk
    {{ dotnet }} clean {{ solution }}

# Format code.
[group('format')]
format: _sdk
    {{ dotnet }} format {{ solution }} --no-restore

# Check formatting.
[group('format')]
lint: _sdk
    {{ dotnet }} format {{ solution }} --verify-no-changes --no-restore

# Run fast tests.
[group('test')]
test: _sdk
    {{ dotnet }} test {{ tests }} --nologo --filter "Category!=Integration"

# Run slow integration scenarios (long headless sims).
[group('test')]
smoke: _sdk
    {{ dotnet }} test {{ tests }} --nologo --filter "Category=Integration"

# Pre-commit gate.
[group('test')]
check: lint build test smoke

# Release-build perf gate: the strict tick-budget numbers.
[group('test')]
perf: _sdk
    {{ dotnet }} test {{ tests }} -c Release --nologo --filter "FullyQualifiedName~budget|FullyQualifiedName~allocates|FullyQualifiedName~steady-state"

# Build+install .app (macOS, dev, current arch only).
[group('build')]
[macos]
install: _sdk
    #!/usr/bin/env bash
    set -euo pipefail
    rid=$([ "$(sysctl -n hw.optional.arm64 2>/dev/null)" = "1" ] && echo osx-arm64 || echo osx-x64)
    out="$PWD/.build/install"
    rm -rf "$out"
    PATH="$PWD/.dotnet:$PATH" dotnet publish {{ client }} -c Release -r "$rid" --self-contained -o "$out"
    app="/Applications/Gravemaskin.app"
    rm -rf "$app"
    mkdir -p "$app/Contents/MacOS"
    sed "s/@VERSION@/0.0.0-dev/g" packaging/Info.plist > "$app/Contents/Info.plist"
    cp -R "$out/." "$app/Contents/MacOS/"
    codesign --force --deep -s - "$app"
    echo "Installed $app ($rid)"

# Remove installed .app.
[group('build')]
[macos]
uninstall:
    rm -rf /Applications/Gravemaskin.app
    @echo "Removed /Applications/Gravemaskin.app"

# Render machine-model previews from fixed angles (model fidelity loop).
[group('tools')]
preview machine="tb216" dir=".build/preview": _sdk
    {{ dotnet }} run --project {{ client }} -- --preview {{ dir }} --machine {{ machine }}

# Run the headless physics experiments (docs/physics-fidelity.md Phases 0-1).
# Writes CSV, SVG figures, summaries and a manifest under experiments/out.
[group('tools')]
experiments *args: _sdk
    {{ dotnet }} run --project tools/Gravemaskin.Experiments -c Release -- --out experiments/out {{args}}

# Re-run every scenario and publish the curated baseline into docs/.
[group('tools')]
[unix]
baseline: _sdk
    #!/usr/bin/env bash
    set -euo pipefail
    export GIT_COMMIT=$(git rev-parse --short HEAD 2>/dev/null || echo unversioned)
    # Clean first: stale figures from a previous run would otherwise survive
    # the rsync (the plot file names derive from their titles).
    rm -rf experiments/out
    PATH="$PWD/.dotnet:$PATH" dotnet run --project tools/Gravemaskin.Experiments -c Release -- --out experiments/out
    out=docs/physics-baseline
    rm -rf "$out"
    mkdir -p "$out"
    # Figures + summaries for every scenario, and the full analytic sweeps.
    # Per-tick samples.csv stay in experiments/out: large, and reproducible.
    rsync -a --exclude='determinism-*' --include='*/' --include='*.svg' \
        --include='summary.json' --include='manifest.json' --exclude='*' experiments/out/ "$out"/
    rsync -a --include='*/' --include='*.csv' --include='*.svg' --exclude='*' experiments/out/analytic/ "$out"/analytic/
    cp docs/physics-baseline-README.md "$out/README.md"
    printf '\nGenerated from commit `%s` on %s by `just baseline`.\n' "$GIT_COMMIT" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$out/README.md"
    echo "Baseline published to $out"
