#!/usr/bin/env ruby
# SPDX-License-Identifier: AGPL-3.0-only
# Keep the stable CI compiler in tools/ci/rust_stable.txt. MSRV/release
# compatibility and nightly are intentionally independent.
require 'yaml'

ROOT = File.expand_path('../..', __dir__)
MSRV = '1.95.0'
SETUP_ACTION = './.github/actions/setup-rust'
SETUP_INPUTS = %w[
  tools/ci/rust_stable.txt
  tools/ci/read_rust_stable.sh
  .github/actions/setup-rust/action.yml
].freeze
STABLE_LITERAL = /\A(?:stable(?:-[\w-]+)?|\d+\.\d+(?:\.\d+)?(?:-[\w-]+)?)\z/i
TOOLCHAIN_KEY = /(?:^|[_-])toolchain\z/i
# Check shell blocks as text so selectors in compound commands are visible.
# Illustrative commands should be in comments, which the scanner skips.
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
        # Preserve line boundaries for comments, then remove shell line continuations.
        shell_source = value.to_s.gsub(/^[ \t]*#[^\n]*/, '')
        shell_source.gsub(/\\\r?\n/, '').each_line do |line|
          failures << location if line.scan(SHELL_LITERAL).flatten.any? { |pin| stable_literal?(pin) }
        end
      end
      scan(value, location, failures)
    end
  when Array
    node.each_with_index { |value, i| scan(value, "#{context}[#{i}]", failures) }
  end
end

def check_path_filters(workflow, file, failures)
  jobs = workflow.fetch('jobs', {})
  return unless jobs.values.any? do |job|
    Array(job['steps']).any? { |step| step['uses'].to_s.delete_suffix('/') == SETUP_ACTION }
  end

  # Psych uses YAML 1.1, so an unquoted "on" key is parsed as true.
  triggers = workflow.fetch('on', workflow[true])
  return unless triggers.is_a?(Hash)

  triggers.each do |event, filters|
    next unless filters.is_a?(Hash)
    if filters.key?('paths-ignore')
      failures << "#{file}.on.#{event}: use paths to include the shared Rust setup inputs"
    end
    next unless filters.key?('paths')

    includes = Array(filters['paths'])
    # A later negated glob can override an earlier include. Keep explicit
    # shared inputs after all exclusions rather than guessing the glob match.
    last_exclusion = includes.rindex { |path| path.to_s.start_with?('!') } || -1
    missing = SETUP_INPUTS - includes.drop(last_exclusion + 1)
    next if missing.empty?

    failures << "#{file}.on.#{event}.paths: include #{missing.join(', ')}"
  end
end

abort 'Invalid stable Rust pin' unless system('bash', "#{ROOT}/tools/ci/read_rust_stable.sh", out: File::NULL)
paths = ARGV
if paths.empty?
  paths = Dir.glob("#{ROOT}/.github/workflows/*.{yml,yaml}") +
          Dir.glob("#{ROOT}/.github/actions/**/action.{yml,yaml}")
end
failures = []
paths.sort.each do |file|
  workflow = YAML.safe_load(File.read(file), aliases: true)
  name = File.basename(file)
  literals = []
  scan(workflow, name, literals)
  literals.uniq.each do |location|
    failures << "#{location}: read stable Rust from tools/ci/rust_stable.txt via #{SETUP_ACTION}"
  end
  check_path_filters(workflow, name, failures)
end
unless failures.empty?
  failures.each { |message| warn message }
  exit 1
end
puts "Stable Rust policy: checked #{paths.size} workflow and action file(s)"
