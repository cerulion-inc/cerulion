#!/usr/bin/env ruby
# SPDX-License-Identifier: AGPL-3.0-only
# Keep the stable CI compiler in tools/ci/rust_stable.txt. MSRV/release
# compatibility and nightly are intentionally independent.
require 'yaml'

ROOT = File.expand_path('../..', __dir__)
MSRV = '1.95.0'
STABLE_LITERAL = /\A(?:stable(?:-[\w-]+)?|\d+\.\d+(?:\.\d+)?(?:-[\w-]+)?)\z/i
TOOLCHAIN_KEY = /(?:^|[_-])toolchain\z/i
SHELL_LITERAL = /
  (?:--default-toolchain[=\s]+|\brustup\s+(?:default|override\s+set|toolchain\s+install)\s+|
     \b(?:cargo|rustc)\s+\+|\b[A-Z0-9_]*TOOLCHAIN=)
  ['"]?([\w.-]+)(?![\w.-])
/x

def stable_literal?(value)
  value = value.to_s
  value != MSRV && STABLE_LITERAL.match?(value)
end

def scan(node, context, failures)
  case node
  when Hash
    node.each do |key, value|
      location = "#{context}.#{key}"
      case key.to_s
      when TOOLCHAIN_KEY, 'PINNED_NIGHTLY'
        failures << location if stable_literal?(value)
      when 'uses'
        action, ref = value.to_s.downcase.split('@', 2)
        failures << location if action == 'dtolnay/rust-toolchain' && stable_literal?(ref)
      when 'run'
        value.to_s.each_line do |line|
          next if line.lstrip.start_with?('#')
          failures << location if line.scan(SHELL_LITERAL).flatten.any? { |pin| stable_literal?(pin) }
        end
      end
      scan(value, location, failures)
    end
  when Array
    node.each_with_index { |value, i| scan(value, "#{context}[#{i}]", failures) }
  end
end

abort 'Invalid stable Rust pin' unless system('bash', "#{ROOT}/tools/ci/read_rust_stable.sh", out: File::NULL)
paths = ARGV.empty? ? Dir.glob("#{ROOT}/.github/workflows/*.{yml,yaml}") : ARGV
failures = []
paths.sort.each do |file|
  scan(YAML.safe_load(File.read(file), aliases: true), File.basename(file), failures)
end
unless failures.empty?
  failures.uniq.each do |location|
    warn "#{location}: read stable Rust from tools/ci/rust_stable.txt via ./.github/actions/setup-rust"
  end
  exit 1
end
puts "Stable Rust policy: checked #{paths.size} workflow(s)"
