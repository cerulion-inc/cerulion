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
# Illustrative commands belong on a comment line of their own, which the scan
# skips. A trailing comment is scanned: finding where one starts needs a shell
# parser, and a wrong guess would hide a real selector.
SHELL_LITERAL = /
  (?:--default-toolchain[=\s]+|\brustup\s+(?:default|override\s+set|toolchain\s+install)\s+|
     \b(?:cargo|rustc)\s+\+|\b[A-Z0-9_]*TOOLCHAIN=)
  ['"]?([\w.-]+)(?![\w.-])
/x

def stable_literal?(value)
  value = value.to_s
  value != MSRV && STABLE_LITERAL.match?(value)
end

# Group each physical line with the lines that a trailing backslash continues
# it onto. A comment line stands alone: a backslash does not continue a comment.
def shell_commands(source)
  commands = []
  continued = false
  source.each_line(chomp: true) do |line|
    next if !continued && line.lstrip.start_with?('#')

    commands << [] unless continued
    continued = line[/\\*\z/].length.odd?
    commands.last << (continued ? line.chop : line)
  end
  commands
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
        shell_commands(value.to_s).each do |parts|
          # Join as the shell does, and start at each line in turn, so a
          # trailing comment that ends in a backslash cannot hide the next line.
          found = parts.each_index.flat_map { |i| parts.drop(i).join.scan(SHELL_LITERAL).flatten }
          failures << location if found.any? { |pin| stable_literal?(pin) }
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

def check_shell_scan
  pin = 'rustup toolchain install'
  {
    'plain pin' => ["#{pin} 1.100.1", true],
    'continued argument' => ["#{pin} \\\n  1.100.1", true],
    'continued argument with CRLF' => ["#{pin} \\\r\n  1.100.1", true],
    'continued token' => ["cargo +1.\\\n100.1 check", true],
    'hash that continues a word' => ["echo foo\\\n#note; cargo +1.100.1 check", true],
    'hash after a substitution' => ["echo $(printf setup)#note; cargo +1.100.1 check", true],
    'trailing comment that ends in a backslash' => ["echo setup # note\\\n#{pin} \\\n 1.100.1", true],
    'continued token after such a comment' => ["echo # n\\\ncargo +1.\\\n100.1 check", true],
    'comment line that ends in a backslash' => ["# note\\\n#{pin} 1.100.1", true],
    'quoted hash' => ["echo 'note # text'; #{pin} 1.100.1", true],
    'escaped backslash at the end' => ["echo note\\\\\n1.100.1", false],
    'continued nightly' => ["#{pin} \\\n  nightly-2026-07-16", false],
    'comment line' => ["  # #{pin} 1.100.1\necho setup", false]
  }.each do |label, (source, expected)|
    findings = []
    scan({ 'run' => source }, 'self-test', findings)
    abort "Stable Rust shell scan self-test failed: #{label}" unless findings.any? == expected
  end
end

check_shell_scan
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
