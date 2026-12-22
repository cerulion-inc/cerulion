# The release workflow writes this file.
class Cerulion < Formula
  desc "Zero-copy, deterministic communication for real-time robotics"
  homepage "https://github.com/cerulion-inc/cerulion"
  license "AGPL-3.0-only"
  version "2.2.0"

  on_macos do
    if Hardware::CPU.arm?
      url "https://github.com/cerulion-inc/cerulion/releases/download/v2.2.0/cerulion-2.2.0-aarch64-apple-darwin.tar.gz"
      sha256 "9621d8a5ca3ef74626e899db6cc28e167ddc3b66148ba38fe58b8e77c6cc1cbb"
    else
      url "https://github.com/cerulion-inc/cerulion/releases/download/v2.2.0/cerulion-2.2.0-x86_64-apple-darwin.tar.gz"
      sha256 "ea5438e9023fafafdae9ae0cc3301374c0e2773b2f798e053c81e4a6fa2817b2"
    end
  end

  on_linux do
    if Hardware::CPU.arm?
      url "https://github.com/cerulion-inc/cerulion/releases/download/v2.2.0/cerulion-2.2.0-aarch64-unknown-linux-gnu.tar.gz"
      sha256 "6c353fdf094c1d57d04036ad2158c011567452d6f307faf8f9a58aeb67649187"
    else
      url "https://github.com/cerulion-inc/cerulion/releases/download/v2.2.0/cerulion-2.2.0-x86_64-unknown-linux-gnu.tar.gz"
      sha256 "864bb2acaacf622f97302ea6b83283f83a7991de84d9f643557a5aa0602f7f30"
    end
  end

  def install
    ["cerulion", "cerulion-netd", "cerulion-connectd", "cerulion-remoted", "cerulion-rcpd"].each do |binary|
      path = Dir["{,*/}#{binary}"].find { |candidate| File.file?(candidate) }
      odie "release archive is missing #{binary}" unless path
      bin.install path
    end

    # The ROS 2 Jazzy rmw and the heap hook ship in the Linux archives only
    # and sit beside the CLI, where `cerulion ros2 run` looks for both.
    # macOS archives carry neither: ROS 2 Jazzy has no macOS binaries.
    on_linux do
      ["librmw_cerulion.so", "libcerulion_heaphook.so"].each do |library|
        path = Dir["{,*/}#{library}"].find { |candidate| File.file?(candidate) }
        odie "release archive is missing #{library}" unless path
        bin.install path
      end
    end

    # The agent harness tree ships in every archive and sits beside the CLI,
    # where the CLI looks for it. Homebrew links no directory under bin onto
    # the PATH, so it stays in the keg beside the binaries.
    harness = Dir["{,*/}harness"].find { |candidate| File.directory?(candidate) && !File.symlink?(candidate) }
    odie "release archive is missing harness" unless harness
    bin.install harness

    # The license notices the archive carries. Installing these binaries
    # redistributes the dependency graph they statically link, and most of
    # those licenses require the license text and the copyright notice to
    # accompany a binary distribution. They land in the formula's doc
    # directory, the Homebrew counterpart of the Debian package's
    # /usr/share/doc/cerulion. Missing ones stop the install rather than
    # producing an installation with nothing to point a reader at.
    ["LICENSE", "NOTICE", "LICENSE-BSD-3-CLAUSE",
     "THIRD-PARTY-LICENSES.md"].each do |notice|
      path = Dir["{,*/}#{notice}"].find { |candidate| File.file?(candidate) }
      odie "release archive is missing #{notice}" unless path
      doc.install path
    end

    # The install-provenance marker the CLI reports as its install method in
    # usage telemetry: share/cerulion/install.json one level above its bin.
    (share/"cerulion").mkpath
    (share/"cerulion/install.json").write "{\"method\":\"brew\",\"version\":\"#{version}\"}\n"

    # Homebrew runs the install with HOME pointing at a directory it deletes
    # afterwards, so a formula cannot put a Rust toolchain in the home folder
    # of the person installing it. Carry the archive's own setup helper, which
    # installs current stable Rust (1.95 or newer), and hand over one command
    # instead.
    helper = Dir["{,*/}install_rust.sh"].find { |candidate| File.file?(candidate) }
    if helper
      libexec.install helper
      (bin/"cerulion-install-rust").write <<~WRAPPER
        #!/bin/sh
        if [ "$#" -ne 0 ]; then
            echo "usage: cerulion-install-rust" >&2
            exit 2
        fi
        # The helper speaks for the archive installer, whose failure arms say
        # the Cerulion binaries were left alone. Here they are already
        # installed and nothing was staged to replace, so say what happened.
        /bin/sh "#{opt_libexec}/install_rust.sh"
        status=$?
        if [ "$status" -ne 0 ]; then
            echo "The Cerulion programs are installed; only the compiler setup failed." >&2
        fi
        exit "$status"
      WRAPPER
      chmod 0755, bin/"cerulion-install-rust"
    end

    generate_completions_from_executable(bin/"cerulion", "completions")
  end

  # Printed unconditionally, so `brew info cerulion` carries the one extra
  # command before anyone installs anything.
  def caveats
    <<~TEXT
      Running Cerulion needs nothing further. Building your own nodes needs
      Rust 1.95 or newer. Install current stable Rust with:

        cerulion-install-rust

      Then put Cargo's programs on your PATH, in your shell startup file:

        export PATH="${CARGO_HOME:-$HOME/.cargo}/bin:$PATH"

      That is a separate step because Homebrew itself never writes into your
      home folder, and a Rust toolchain lives there.
    TEXT
  end

  test do
    assert_match version.to_s, shell_output("#{bin}/cerulion --version")
    assert_match version.to_s, shell_output("#{bin}/cerulion-rcpd --version")
    assert_predicate bin/"harness", :directory?
    assert_predicate bin/"harness/rcp.sh", :file?
    assert_predicate bin/"harness/install.sh", :file?
  end
end
