// SPDX-License-Identifier: AGPL-3.0-only
//! Terminal setup and teardown for crossterm backend.

use crossterm::event::{DisableMouseCapture, EnableMouseCapture};
use crossterm::execute;
use crossterm::terminal::{
    disable_raw_mode, enable_raw_mode, EnterAlternateScreen, LeaveAlternateScreen,
};
use ratatui::backend::CrosstermBackend;
use ratatui::Terminal;
use std::io::{self, Stdout};

pub type Tui = Terminal<CrosstermBackend<Stdout>>;

/// Initialize the terminal: raw mode, alternate screen, mouse capture.
///
/// If alternate screen or terminal creation fails after raw mode is enabled,
/// raw mode is disabled before returning the error.
pub fn init() -> io::Result<Tui> {
    enable_raw_mode()?;
    init_after_raw_mode()
}

pub(crate) fn init_after_raw_mode() -> io::Result<Tui> {
    let mut stdout = io::stdout();
    if let Err(e) = execute!(stdout, EnterAlternateScreen, EnableMouseCapture) {
        let _ = disable_raw_mode();
        return Err(e);
    }
    let backend = CrosstermBackend::new(stdout);
    match Terminal::new(backend) {
        Ok(t) => Ok(t),
        Err(e) => {
            let _ = disable_raw_mode();
            Err(e)
        }
    }
}

/// Restore the terminal to normal mode.
pub fn restore(terminal: &mut Tui) -> io::Result<()> {
    disable_raw_mode()?;
    execute!(
        terminal.backend_mut(),
        LeaveAlternateScreen,
        DisableMouseCapture
    )?;
    terminal.show_cursor()
}
