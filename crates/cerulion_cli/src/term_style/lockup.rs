// SPDX-License-Identifier: AGPL-3.0-only
//! Truecolor #16 + #19 welcome card lockup and plain/ASCII fallbacks.
//!
//! The lion mark combines a Braille face with a classic `@ # % * / \` ASCII mane,
//! paired with the integrated CERULION wordmark on a 78x18 grid.

use super::detect::{ColorCapability, StyleConfig};
use super::tokens::Theme;

/// Width of the canonical welcome card grid in terminal columns.
pub const LOCKUP_WIDTH: usize = 78;

/// Height of the canonical welcome card grid in terminal rows.
pub const LOCKUP_HEIGHT: usize = 18;

/// Canonical dark-theme lockup specification (18 lines, 78 visible columns each).
pub const DARK_LOCKUP_SPEC: &str = concat!(
    "        |05A6FF:/|04A9FF:*|03ADFF:#|02B0FF:%|01B3FF:#|00B7FF:%|03B9FF:+|05BCFF:/|07BEFF:\\|09C1FF:+|0BC3FF:%|0DC6FF:#|0FC8FF:%|11CBFF:#|13CDFF:*|15D0FF:\\|                                                      \n",
    "       |06A1FF:+|05A5FF:*|04A8FF:#|03ACFF:#|02AFFF:@|01B2FF:#|00B6FF:#|02B8FF:@|04BBFF:#|06BDFF:#|08C0FF:@|0AC2FF:#|0CC5FF:#|0EC7FF:@|10CAFF:#|13CCFF:#|15CFFF:*|17D2FF:+|                                                     \n",
    "    |0996FF:#|0899FF:#|079DFF:#|06A0FF:@|05A4FF:#|04A7FF:#|03AAFF:@|02AEFF:#|01B1FF:#|00B5FF:@|01B7FF:#|03BAFF:#|05BDFF:#|07BFFF:#|0AC2FF:@|0CC4FF:#|0EC7FF:#|10C9FF:@|12CCFF:#|14CEFF:#|16D1FF:@|18D3FF:#|1AD6FF:#|1CD8FF:#|                                                  \n",
    "  |0C8EFF:*|0B92FF:@|0A95FF:#|0998FF:#|089CFF:@|079FFF:#|06A3FF:#|05A6FF:@|04A9FF:#|03ADFF:#|02B0FF:%|01B4FF:#|01B7FF:%|03B9FF:#|05BCFF:#|07BEFF:%|09C1FF:#|0BC3FF:%|0DC6FF:#|0FC8FF:#|11CBFF:@|13CDFF:#|15D0FF:#|17D2FF:@|1AD5FF:#|1CD7FF:#|1EDAFF:@|20DDFF:*|                                                \n",
    " |0D8AFF:%|0C8DFF:@|0B90FF:#|0A94FF:#|0997FF:@|089BFF:#|079EFF:#|06A1FF:@|05A5FF:#|04A8FF:/|          |0EC8FF:\\|11CAFF:#|13CDFF:@|15CFFF:#|17D2FF:#|19D4FF:@|1BD7FF:#|1DD9FF:#|1FDCFF:@|21DEFF:%|                                               \n",
    "0E85FF:/|0D89FF:@|0C8CFF:#|0B8FFF:#|0A93FF:@|0996FF:#|089AFF:#|079DFF:@|06A0FF:%|              |12CCFF:%|14CEFF:@|16D1FF:#|18D3FF:#|1AD6FF:@|1CD8FF:#|1EDBFF:#|21DDFF:@|23E0FF:\\|                                              \n",
    "0F84FF:@|0E87FF:#|0D8BFF:#|0C8EFF:@|0B92FF:#|0A95FF:#|0998FF:@|089CFF:%| |E1FAFF:⠰⣶⣶⣶⡄|    |E1FAFF:⢠⣶⣶⣶⠆| |13CDFF:%|15D0FF:@|18D3FF:#|1AD5FF:#|1CD8FF:@|1EDAFF:#|20DDFF:#|22DFFF:@|                                              \n",
    "0F83FF:#|0E86FF:#|0D8AFF:@|0C8DFF:#|0B91FF:#|0A94FF:@|0997FF:#|089BFF:+|   |E1FAFF:⠈⠉⠛|    |E1FAFF:⠛⠉⠁|   |13CDFF:+|15CFFF:#|17D2FF:@|19D4FF:#|1BD7FF:#|1DD9FF:@|1FDCFF:#|21DEFF:#|   |F57B25:▄|F07C2B:▀|EC7D30:▀|E77E36:▀| |DD7F41:█|D88047:▀|D3814C:▀|CE8152:▀| |C5835D:█|C08463:▀|BB8468:▀|B6856E:▄| |AC8679:█|  |9E898A:█| |948A95:█|    |7C8EB1:▀|778EB6:█|728FBC:▀| |6991C7:▄|6491CD:▀|5F92D2:▀|5A93D8:▄| |5094E3:█|4B95E9:▄|  |3D97F9:█|    \n",
    "0F82FF:#|0E85FF:@|0D89FF:#|0C8CFF:#|0B8FFF:@|0A93FF:#|0996FF:#|089AFF:@|079DFF:/|              |10C9FF:\\|12CCFF:@|14CEFF:#|16D1FF:#|18D3FF:@|1AD6FF:#|1CD8FF:#|1FDBFF:@|21DEFF:#|   |F57B25:█|    |DD7F41:█|D88047:▀|D3814C:▀|  |C5835D:█|C08463:▄|BB8468:▄|B6856E:▀| |AC8679:█|  |9E898A:█| |948A95:█|     |778EB6:█|  |6991C7:█|  |5A93D8:█| |5094E3:█| |4796EE:▀|4297F4:▄|3D97F9:█|    \n",
    "0F81FF:@|0E84FF:#|0D88FF:#|0C8BFF:+|0C8EFF:%|0B92FF:#|0A95FF:@|0999FF:#|089CFF:#|079FFF:#|   |8CECFF:⣰|    |8CECFF:⣆|   |0DC6FF:#|0FC9FF:#|11CBFF:#|13CEFF:@|16D0FF:#|18D3FF:%|1AD5FF:+|1CD8FF:#|1EDAFF:#|20DDFF:@|   |F57B25:▀|F07C2B:▄|EC7D30:▄|E77E36:▄| |DD7F41:█|D88047:▄|D3814C:▄|CE8152:▄| |C5835D:█|  |B6856E:█| |AC8679:▀|A8877F:▄|A38884:▄|9E898A:▀| |948A95:█|8F8B9A:▄|8B8CA0:▄|868CA6:▄| |7C8EB1:▄|778EB6:█|728FBC:▄| |6991C7:▀|6491CD:▄|5F92D2:▄|5A93D8:▀| |5094E3:█|  |4297F4:▀|3D97F9:█|    \n",
    "1080FF:+|0F83FF:#|0E86FF:#|0D8AFF:/|0C8DFF:#|0B91FF:@|0A94FF:#|0997FF:#|089BFF:@|079EFF:#|06A2FF:+|  |8CECFF:⠙⢿⣿⣿⡿⠋|  |0AC3FF:+|0DC5FF:#|0FC8FF:@|11CAFF:#|13CDFF:#|15CFFF:@|17D2FF:#|19D4FF:\\|1BD7FF:#|1DD9FF:#|1FDCFF:+|   |F47E24:─|EF812A:─|E9832F:─|E48534:─|DF8739:─|D9893E:─|D48B43:─|CE8E49:─|C9904E:─|C49253:─|BE9458:─|B9965D:─|B49862:─|AE9B68:─|A99D6D:─|A39F72:─|9EA177:─|99A37C:─|93A581:─|8EA887:─|88AA8C:─|83AC91:─|7EAE96:─|78B09B:─|73B2A0:─|6DB5A6:─|68B7AB:─|63B9B0:─|5DBBB5:─|58BDBA:─|53BFBF:─|4DC2C5:─|48C4CA:─|42C6CF:─|3DC8D4:─|38CAD9:─|32CCDE:─|2DCFE4:─|27D1E9:─|    \n",
    " |0F82FF:@| |0D89FF:/|0C8CFF:@|0B90FF:#|0A93FF:#|0996FF:@|089AFF:#|079DFF:#|06A1FF:/|   |8CECFF:⢀⣿⣿⡀|   |0AC2FF:\\|0CC4FF:#|0EC7FF:#|10C9FF:@|12CCFF:#|14CEFF:#|16D1FF:@|18D4FF:\\| |1DD9FF:@|                                               \n",
    "    |0C8BFF:#|0B8EFF:#|0A92FF:@|0A95FF:#|0999FF:#|089CFF:@|079FFF:#|06A3FF:#|05A6FF:#|04AAFF:#|03ADFF:#|02B0FF:*|01B4FF:*|01B7FF:#|03B9FF:#|05BCFF:#|07BFFF:#|09C1FF:#|0BC4FF:@|0DC6FF:#|0FC9FF:#|11CBFF:@|14CEFF:#|16D0FF:#|       |E6EAF1:v2.2.0| |7C879A:·| |7C879A:robot| |7C879A:runtime| |7C879A:·| |7C879A:record| |7C879A:·| |7C879A:replay|   \n",
    "    |0D8AFF:*|0C8DFF:@|0B91FF:#|0A94FF:#|0998FF:%|089BFF:#|079EFF:#|06A2FF:@|05A5FF:#|04A9FF:+|    |02B9FF:+|04BBFF:#|06BEFF:@|08C0FF:#|0BC3FF:#|0DC5FF:%|0FC8FF:#|11CAFF:#|13CDFF:@|15CFFF:*|                                                  \n",
    "     |0C8CFF:/|0B90FF:#|0A93FF:@|0996FF:#|089AFF:/|079DFF:@|06A1FF:#|05A4FF:#|04A7FF:@|03ABFF:#|02AEFF:#|01B2FF:#|00B5FF:#|02B8FF:@|04BAFF:#|06BDFF:#|08BFFF:@|0AC2FF:\\|0CC4FF:#|0EC7FF:@|10C9FF:#|12CCFF:\\|                                                   \n",
    "        |0995FF:*|0899FF:+| |07A0FF:#|06A3FF:@|05A6FF:#|04AAFF:#|03ADFF:@|02B1FF:@|01B4FF:#|01B7FF:#|03BAFF:@|05BCFF:#| |09C1FF:+|0BC4FF:*|                                                      \n",
    "            |06A2FF:/|05A5FF:%|04A9FF:@|03ACFF:#|02AFFF:#|01B3FF:@|00B6FF:%|02B9FF:\\|                                                          \n",
    "               |03ABFF:+|02AEFF:+|                                                             "
);

/// Canonical light-theme lockup specification (18 lines, 78 visible columns each).
pub const LIGHT_LOCKUP_SPEC: &str = concat!(
    "        |037ED7:/|0280D7:*|0283D7:#|0185D7:%|0187D7:#|0089D7:%|028AD7:+|038CD7:/|048DD7:\\|068FD7:+|0790D7:%|0892D7:#|0994D7:%|0B95D7:#|0C97D7:*|0D99D7:\\|                                                      \n",
    "       |047BD7:+|037ED7:*|0280D7:#|0282D7:#|0184D7:@|0186D7:#|0088D7:#|018AD7:@|028CD7:#|048DD7:#|058FD7:@|0690D7:#|0792D7:#|0993D7:@|0A95D7:#|0C96D7:#|0D98D7:*|0E9AD7:+|                                                     \n",
    "    |0675D7:#|0576D7:#|0479D7:#|047BD7:@|037DD7:#|027FD7:#|0281D7:@|0183D7:#|0185D7:#|0088D7:@|0189D7:#|028BD7:#|038DD7:#|048ED7:#|0690D7:@|0791D7:#|0993D7:#|0A94D7:@|0B96D7:#|0C97D7:#|0E99D7:@|0F9AD7:#|109CD7:#|119DD7:#|                                                  \n",
    "  |0770D7:*|0772D7:@|0674D7:#|0676D7:#|0578D7:@|047AD7:#|047DD7:#|037ED7:@|0280D7:#|0283D7:#|0185D7:%|0187D7:#|0189D7:%|028AD7:#|038CD7:#|048DD7:%|068FD7:#|0790D7:%|0892D7:#|0994D7:#|0B95D7:@|0C97D7:#|0D99D7:#|0E9AD7:@|109CD7:#|119DD7:#|139FD7:@|14A1D7:*|                                                \n",
    " |086DD7:%|076FD7:@|0771D7:#|0673D7:#|0675D7:@|0578D7:#|047AD7:#|047BD7:@|037ED7:#|0280D7:/|          |0994D7:\\|0B95D7:#|0C97D7:@|0D98D7:#|0E9AD7:#|109BD7:@|119DD7:#|129ED7:#|13A0D7:@|14A1D7:%|                                               \n",
    "096AD7:/|086CD7:@|076ED7:#|0770D7:#|0673D7:@|0675D7:#|0577D7:#|0479D7:@|047BD7:%|              |0B96D7:%|0C97D7:@|0E99D7:#|0F9AD7:#|109CD7:@|119DD7:#|139FD7:#|14A1D7:@|16A2D7:\\|                                              \n",
    "0969D7:@|096BD7:#|086ED7:#|0770D7:@|0772D7:#|0674D7:#|0676D7:@|0578D7:%| |0A2A6E:⠰⣶⣶⣶⡄|    |0A2A6E:⢠⣶⣶⣶⠆| |0C97D7:%|0D99D7:@|0F9AD7:#|109CD7:#|119DD7:@|139FD7:#|14A1D7:#|15A2D7:@|                                              \n",
    "0969D7:#|096BD7:#|086DD7:@|076FD7:#|0771D7:#|0673D7:@|0675D7:#|0578D7:+|   |0A2A6E:⠈⠉⠛|    |0A2A6E:⠛⠉⠁|   |0C97D7:+|0D98D7:#|0E9AD7:@|109BD7:#|119DD7:#|129ED7:@|13A0D7:#|14A1D7:#|   |DA691D:▄|D66A22:▀|D26A25:▀|CF6B2A:▀| |C76C33:█|C36D37:▀|BF6D3B:▀|BB6D40:▀| |B46F49:█|B0704D:▀|AC7051:▀|A87156:▄| |A1715E:█|  |96746C:█| |687392:█|    |5775A6:▀|5375A9:█|5076AE:▀| |4A78B5:▄|4678BA:▀|4278BD:▀|3F79C1:▄| |387AC9:█|347ACD:▄|  |2B7CD8:█|    \n",
    "0968D7:#|096AD7:@|086CD7:#|076ED7:#|0770D7:@|0673D7:#|0675D7:#|0577D7:@|0479D7:/|              |0A94D7:\\|0B96D7:@|0C97D7:#|0E99D7:#|0F9AD7:@|109CD7:#|119DD7:#|139FD7:@|14A1D7:#|   |DA691D:█|    |C76C33:█|C36D37:▀|BF6D3B:▀|  |B46F49:█|B0704D:▄|AC7051:▄|A87156:▀| |A1715E:█|  |96746C:█| |687392:█|     |5375A9:█|  |4A78B5:█|  |3F79C1:█| |387AC9:█| |327BD1:▀|2E7CD5:▄|2B7CD8:█|    \n",
    "0968D7:@|0969D7:#|086CD7:#|076ED7:+|0770D7:%|0772D7:#|0674D7:@|0676D7:#|0578D7:#|047AD7:#|   |0A2A6E:⣰|    |0A2A6E:⣆|   |0892D7:#|0994D7:#|0B95D7:#|0C97D7:@|0E99D7:#|0F9AD7:%|109CD7:+|119DD7:#|139FD7:#|14A1D7:@|   |DA691D:▀|D66A22:▄|D26A25:▄|CF6B2A:▄| |C76C33:█|C36D37:▄|BF6D3B:▄|BB6D40:▄| |B46F49:█|  |A87156:█| |A1715E:▀|9D7263:▄|9A7367:▄|96746C:▀| |687392:█|647396:▄|61749A:▄|5E749E:▄| |5775A6:▄|5375A9:█|5076AE:▄| |4A78B5:▀|4678BA:▄|4278BD:▄|3F79C1:▀| |387AC9:█|  |2E7CD5:▀|2B7CD8:█|    \n",
    "0A67D7:+|0969D7:#|096BD7:#|086DD7:/|076FD7:#|0771D7:@|0673D7:#|0675D7:#|0578D7:@|047AD7:#|047CD7:+|  |0A2A6E:⠙⢿⣿⣿⡿⠋|  |0690D7:+|0892D7:#|0994D7:@|0B95D7:#|0C97D7:#|0D98D7:@|0E9AD7:#|109BD7:\\|119DD7:#|129ED7:#|13A0D7:+|   |C8671E:─|C46A22:─|BF6B27:─|BB6D2B:─|B76F2F:─|B27033:─|AE7237:─|A9743C:─|A57640:─|A17844:─|9C7948:─|987B4C:─|947D50:─|8F7F55:─|8B8159:─|86825D:─|828462:─|7D8666:─|79876A:─|748A6F:─|708B73:─|6B8D77:─|678F7B:─|62907F:─|5E9283:─|599488:─|55968C:─|519890:─|4C9994:─|489B99:─|449D9D:─|3F9FA2:─|3BA1A6:─|36A2AA:─|32A4AE:─|2EA6B2:─|29A7B6:─|25AABB:─|20ABBF:─|    \n",
    " |0968D7:@| |086CD7:/|076ED7:@|0771D7:#|0673D7:#|0675D7:@|0577D7:#|0479D7:#|047BD7:/|   |0A2A6E:⢀⣿⣿⡀|   |0690D7:\\|0791D7:#|0993D7:#|0A94D7:@|0B96D7:#|0C97D7:#|0E99D7:@|0F9BD7:\\| |129ED7:@|                                               \n",
    "    |076ED7:#|0770D7:#|0672D7:@|0674D7:#|0676D7:#|0578D7:@|047AD7:#|047DD7:#|037ED7:#|0281D7:#|0283D7:#|0185D7:*|0187D7:*|0189D7:#|028AD7:#|038CD7:#|048ED7:#|068FD7:#|0791D7:@|0892D7:#|0994D7:#|0B95D7:@|0C97D7:#|0E99D7:#|       |1B2433:v2.2.0| |5B6675:·| |5B6675:robot| |5B6675:runtime| |5B6675:·| |5B6675:record| |5B6675:·| |5B6675:replay|   \n",
    "    |086DD7:*|076FD7:@|0771D7:#|0673D7:#|0676D7:%|0578D7:#|047AD7:#|047CD7:@|037ED7:#|0280D7:+|    |018AD7:+|028CD7:#|048DD7:@|058FD7:#|0790D7:#|0892D7:%|0994D7:#|0B95D7:#|0C97D7:@|0D98D7:*|                                                  \n",
    "     |076ED7:/|0771D7:#|0673D7:@|0675D7:#|0577D7:/|0479D7:@|047BD7:#|037DD7:#|027FD7:@|0282D7:#|0183D7:#|0186D7:#|0088D7:#|018AD7:@|028BD7:#|048DD7:#|058ED7:@|0690D7:\\|0791D7:#|0993D7:@|0A94D7:#|0B96D7:\\|                                                   \n",
    "        |0674D7:*|0576D7:+| |047BD7:#|047DD7:@|037ED7:#|0281D7:#|0283D7:@|0185D7:@|0187D7:#|0189D7:#|028BD7:@|038CD7:#| |068FD7:+|0791D7:*|                                                      \n",
    "            |047CD7:/|037ED7:%|0280D7:@|0282D7:#|0184D7:#|0187D7:@|0088D7:%|018AD7:\\|                                                          \n",
    "               |0282D7:+|0183D7:+|                                                             "
);

/// Render the welcome card lockup for the given [`StyleConfig`], using the
/// crate's `CARGO_PKG_VERSION`.
///
/// When `config.allows_color()` is `true`, emits the exact canonical 24-bit
/// truecolor ANSI stream for the active theme. When `config.allows_color()` is
/// `false`, emits zero ANSI escape bytes (plain Unicode grid or pure ASCII
/// fallback when `!config.unicode`).
#[must_use]
pub fn render_lockup(config: &StyleConfig) -> String {
    render_lockup_with_version(config, env!("CARGO_PKG_VERSION"))
}

/// Render the welcome card lockup with an explicit version string (without a
/// leading `v`).
#[must_use]
pub fn render_lockup_with_version(config: &StyleConfig, version: &str) -> String {
    let spec = match config.theme {
        Theme::Dark => DARK_LOCKUP_SPEC,
        Theme::Light => LIGHT_LOCKUP_SPEC,
    };
    decode_lockup_spec(spec, config.color, config.unicode, version)
}

/// Decode a run-encoded lockup specification into a terminal string.
///
/// Each input line consists of `|`-separated runs. A run of the form
/// `RRGGBB:text` carries a 24-bit foreground color; any other run is uncolored
/// text. When `color == ColorCapability::Truecolor`, colored runs emit
/// `ESC[38;2;R;G;Bm` and reset with `ESC[0m` upon transitioning to an uncolored
/// run or end of line. When `color == ColorCapability::None`, zero escape
/// sequences are emitted. When `unicode == false`, Braille, block, and
/// box-drawing glyphs are mapped to 7-bit ASCII equivalents.
#[must_use]
pub fn decode_lockup_spec(
    spec: &str,
    color: ColorCapability,
    unicode: bool,
    version: &str,
) -> String {
    use std::fmt::Write as _;

    let emit_color = matches!(color, ColorCapability::Truecolor);
    let version_tag = format!("v{version}");
    let mut out = String::with_capacity(spec.len() * 2);

    for line in spec.split('\n') {
        let mut in_color = false;
        for run in line.split('|') {
            if let Some((r, g, b, raw_text)) = parse_colored_run(run) {
                let text = if raw_text == "v2.2.0" {
                    version_tag.as_str()
                } else {
                    raw_text
                };
                if emit_color {
                    let _ = write!(out, "\x1b[38;2;{r};{g};{b}m");
                    in_color = true;
                }
                push_glyphs(&mut out, text, unicode);
            } else {
                if in_color {
                    out.push_str("\x1b[0m");
                    in_color = false;
                }
                push_glyphs(&mut out, run, unicode);
            }
        }
        if in_color {
            out.push_str("\x1b[0m");
        }
        out.push('\n');
    }

    out
}

fn parse_colored_run(run: &str) -> Option<(u8, u8, u8, &str)> {
    let bytes = run.as_bytes();
    if bytes.len() < 7 || bytes[6] != b':' {
        return None;
    }
    let r = parse_hex_byte(bytes[0], bytes[1])?;
    let g = parse_hex_byte(bytes[2], bytes[3])?;
    let b = parse_hex_byte(bytes[4], bytes[5])?;
    Some((r, g, b, &run[7..]))
}

fn parse_hex_byte(hi: u8, lo: u8) -> Option<u8> {
    let h = hex_nibble(hi)?;
    let l = hex_nibble(lo)?;
    Some((h << 4) | l)
}

fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'A'..=b'F' => Some(b - b'A' + 10),
        b'a'..=b'f' => Some(b - b'a' + 10),
        _ => None,
    }
}

fn push_glyphs(out: &mut String, text: &str, unicode: bool) {
    if unicode {
        out.push_str(text);
        return;
    }
    for ch in text.chars() {
        out.push(map_char_to_ascii(ch));
    }
}

/// Map lockup Unicode glyphs (Braille face, block wordmark, rule, middle dot)
/// to 7-bit ASCII characters preserving column width.
#[must_use]
pub fn map_char_to_ascii(ch: char) -> char {
    if ch.is_ascii() {
        return ch;
    }
    match ch {
        '█' => '#',
        '▀' => '^',
        '▄' => '_',
        '─' => '-',
        '·' => '|',
        // Braille patterns U+2800..=U+28FF: map by dot density.
        '\u{2800}'..='\u{28FF}' => {
            let bits = (ch as u32) - 0x2800;
            match bits.count_ones() {
                0 => ' ',
                1..=2 => '.',
                3..=4 => ':',
                5..=6 => '=',
                _ => '#',
            }
        }
        _ => '?',
    }
}
