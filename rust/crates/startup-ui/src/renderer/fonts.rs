use super::*;
use std::fs;
use std::pin::Pin;

const MAX_ATLAS_DIM: i32 = 8192;
const MAX_FNT_BYTES: u64 = 16 * 1024 * 1024;

impl Renderer {
    pub fn set_language(&mut self, language: &str) {
        self.fallback = matches!(language, "th" | "zh-CHT" | "zh-CHS" | "ko" | "ja");
        if matches!(language, "th" | "zh-CHT" | "zh-CHS" | "ja") {
            self.ensure_unifont();
        }
    }

    pub fn ensure_unifont(&mut self) {
        if self.fonts.contains_key("unifont") {
            return;
        }
        let dir = self.surface.pin_mut().take_deferred_font_dir();
        if dir.is_empty() {
            return;
        }
        match load_font_with_fallback(self.surface.pin_mut(), Path::new(&dir), "unifont") {
            Ok(id) => {
                self.fonts.insert("unifont".to_owned(), id);
            }
            Err(error) => {
                eprintln!("Deferred unifont load failed, keeping fallback font: {error}");
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn has_loaded_font(&self, name: &str) -> bool {
        self.fonts.contains_key(name)
    }

    pub fn font_for_text(&self, font: Font, text: &str) -> Font {
        if font != Font::NormalRaw
            && font != Font::Unifont
            && use_display(self.fallback, self.display.is_some(), text)
        {
            Font::Display
        } else {
            font
        }
    }
    pub(super) fn font_id_for_text(&self, font: Font, text: &str) -> u32 {
        self.font_id(self.font_for_text(font, text))
    }
    pub(super) fn font_id(&self, font: Font) -> u32 {
        match font {
            Font::NormalRaw => self.normal,
            Font::Normal => {
                if self.fallback {
                    self.display.unwrap_or(self.normal)
                } else {
                    self.normal
                }
            }
            Font::Medium => {
                if self.fallback {
                    self.display.unwrap_or(self.medium)
                } else {
                    self.medium
                }
            }
            Font::Pretendard => {
                if self.fallback {
                    self.display.unwrap_or(self.pretendard)
                } else {
                    self.pretendard
                }
            }
            Font::Display => self.display.unwrap_or(self.normal),
            Font::Unifont => self
                .fonts
                .get("unifont")
                .copied()
                .or(self.display)
                .unwrap_or(self.normal),
            Font::Bold | Font::SemiBold | Font::Regular => {
                let name = match font {
                    Font::Bold => "Inter-Bold",
                    Font::SemiBold => "Inter-SemiBold",
                    _ => "Inter-Regular",
                };
                let id = self.fonts.get(name).copied().unwrap_or(self.normal);
                if self.fallback {
                    self.display.unwrap_or(id)
                } else {
                    id
                }
            }
        }
    }
}

pub(super) fn font_size_and_mipmaps(name: &str) -> (i32, bool) {
    if name == "unifont" {
        (16, false)
    } else if name == "KaiGenGothicKR-Bold" {
        (48, true)
    } else {
        (200, true)
    }
}

pub(super) fn resolve_source_font(root: &Path, name: &str) -> Option<PathBuf> {
    for extension in ["ttf", "otf"] {
        let source = root.join(format!("{name}.{extension}"));
        if source.is_file() {
            return Some(source);
        }
    }
    None
}

fn parse_attr<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    for token in line.split_whitespace() {
        if let Some(rest) = token.strip_prefix(key) {
            if let Some(val) = rest.strip_prefix('=') {
                return Some(val.trim_matches('"'));
            }
        }
    }
    None
}

fn parse_i32_attr(line: &str, key: &str) -> Option<i32> {
    parse_attr(line, key)?.parse::<i32>().ok()
}

fn read_png_dimensions(path: &Path) -> Option<(i32, i32)> {
    let meta = fs::metadata(path).ok()?;
    if !meta.is_file() || meta.len() < 24 {
        return None;
    }
    let mut header = [0u8; 24];
    use std::io::Read;
    fs::File::open(path).ok()?.read_exact(&mut header).ok()?;
    if &header[0..8] != b"\x89PNG\r\n\x1a\n" || &header[12..16] != b"IHDR" {
        return None;
    }
    let w = i32::try_from(u32::from_be_bytes(header[16..20].try_into().ok()?)).ok()?;
    let h = i32::try_from(u32::from_be_bytes(header[20..24].try_into().ok()?)).ok()?;
    Some((w, h))
}

pub(super) fn validate_atlas_pair(fnt_path: &Path) -> bool {
    let Ok(meta) = fs::metadata(fnt_path) else {
        return false;
    };
    if !meta.is_file() || meta.len() == 0 || meta.len() > MAX_FNT_BYTES {
        return false;
    }
    let Ok(text) = fs::read_to_string(fnt_path) else {
        return false;
    };
    let mut scale_w = None;
    let mut scale_h = None;
    let mut pages = None;
    let mut line_height = None;
    let mut page_file: Option<&str> = None;
    let mut declared_chars = None;
    let mut valid_char_lines = 0usize;

    for line in text.lines() {
        if line.starts_with("common ") {
            line_height = parse_i32_attr(line, "lineHeight");
            scale_w = parse_i32_attr(line, "scaleW");
            scale_h = parse_i32_attr(line, "scaleH");
            pages = parse_i32_attr(line, "pages");
        } else if line.starts_with("page ") {
            if parse_i32_attr(line, "id") != Some(0) || page_file.is_some() {
                return false;
            }
            page_file = parse_attr(line, "file");
        } else if line.starts_with("chars ") {
            declared_chars = parse_i32_attr(line, "count");
        } else if line.starts_with("char ") {
            let (Some(sw), Some(sh)) = (scale_w, scale_h) else {
                return false;
            };
            let (Some(x), Some(y), Some(w), Some(h)) = (
                parse_i32_attr(line, "x"),
                parse_i32_attr(line, "y"),
                parse_i32_attr(line, "width"),
                parse_i32_attr(line, "height"),
            ) else {
                return false;
            };
            if x < 0 || y < 0 || w < 0 || h < 0 || x + w > sw || y + h > sh {
                return false;
            }
            valid_char_lines += 1;
        }
    }

    let (Some(sw), Some(sh), Some(1), Some(lh), Some(png_name), Some(declared)) = (
        scale_w,
        scale_h,
        pages,
        line_height,
        page_file,
        declared_chars,
    ) else {
        return false;
    };
    if sw <= 0
        || sh <= 0
        || sw > MAX_ATLAS_DIM
        || sh > MAX_ATLAS_DIM
        || lh <= 0
        || declared <= 0
        || valid_char_lines == 0
    {
        return false;
    }
    if png_name.is_empty()
        || png_name.contains('/')
        || png_name.contains('\\')
        || png_name.contains("..")
    {
        return false;
    }
    let Some(parent) = fnt_path.parent() else {
        return false;
    };
    let png_path = parent.join(png_name);
    let Some((pw, ph)) = read_png_dimensions(&png_path) else {
        return false;
    };
    pw == sw && ph == sh
}

pub(super) fn load_font_with_fallback(
    mut surface: Pin<&mut ffi::Surface>,
    root: &Path,
    name: &str,
) -> Result<u32, Error> {
    let (size, mipmaps) = font_size_and_mipmaps(name);
    let fnt = root.join(format!("{name}.fnt"));
    if validate_atlas_pair(&fnt) {
        let fnt_str = fnt
            .to_str()
            .ok_or(Error::Contract("font path is not UTF-8"))?;
        match surface.as_mut().font(fnt_str, size, &[], true, mipmaps) {
            Ok(id) => return Ok(id),
            Err(error) => {
                eprintln!(
                    "Font atlas failed native load ({}), falling back to source font: {error}",
                    fnt.display()
                );
            }
        }
    } else if fnt.exists() {
        eprintln!(
            "Font atlas invalid or incomplete ({}), falling back to source font",
            fnt.display()
        );
    }
    let source = resolve_source_font(root, name).unwrap_or(fnt);
    if !source.extension().is_some_and(|ext| ext == "fnt") {
        eprintln!("Loading source font: {}", source.display());
    }
    let points = font_points(name);
    let source_str = source
        .to_str()
        .ok_or(Error::Contract("font path is not UTF-8"))?;
    Ok(surface.font(
        source_str,
        size,
        &points,
        source.extension().is_some_and(|ext| ext == "fnt"),
        mipmaps,
    )?)
}

pub(super) fn font_points(name: &str) -> Vec<i32> {
    let mut points: Vec<_> = (32..127).collect();
    points.extend(
        "–‑✓×°§•X⚙✕◀▶✔⌫⇧␣○●↳çêüñ–‑✓×°§•€£¥"
            .chars()
            .map(|c| c as i32),
    );
    if matches!(name, "unifont" | "KaiGenGothicKR-Bold") {
        points.extend(0xAC00..0xD7A4);
        points.extend(0x1100..0x1200);
        points.extend(0x3130..0x3190);
    }
    points.sort_unstable();
    points.dedup();
    points
}

fn use_display(locale: bool, available: bool, text: &str) -> bool {
    available
        && (locale
            || text.chars().any(|c| {
                matches!(
                    c,
                    '\u{1100}'..='\u{11ff}' | '\u{3130}'..='\u{318f}' | '\u{ac00}'..='\u{d7a3}'
                )
            }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boot_font_points_omit_27584_eager_cjk_range() {
        let pts = font_points("KaiGenGothicKR-Bold");
        assert!(pts.contains(&(0xAC00)));
        assert!(pts.contains(&(0x3131)));
        assert!(!pts.contains(&(0x4E00)));
        assert!(!pts.contains(&(0x6F22)));
        assert!(!pts.contains(&(0x3400)));
    }

    #[test]
    fn validate_atlas_pair_checks_header_basename_coords_and_png_dimensions() {
        let dir = tempfile::tempdir().unwrap();
        let fnt = dir.path().join("Sample.fnt");
        let png = dir.path().join("Sample.png");
        let mut png_bytes = Vec::new();
        png_bytes.extend_from_slice(b"\x89PNG\r\n\x1a\n");
        png_bytes.extend_from_slice(&13u32.to_be_bytes());
        png_bytes.extend_from_slice(b"IHDR");
        png_bytes.extend_from_slice(&256u32.to_be_bytes());
        png_bytes.extend_from_slice(&128u32.to_be_bytes());
        png_bytes.extend_from_slice(&[8, 6, 0, 0, 0]);
        fs::write(&png, &png_bytes).unwrap();
        let valid_fnt = "\
info face=\"Sample\" size=-48
common lineHeight=48 base=40 scaleW=256 scaleH=128 pages=1
page id=0 file=\"Sample.png\"
chars count=1
char id=65 x=0 y=0 width=20 height=20 xoffset=0 yoffset=0 xadvance=20 page=0 chnl=15
";
        fs::write(&fnt, valid_fnt).unwrap();
        assert!(validate_atlas_pair(&fnt));

        // Out-of-bounds glyph coordinates rejected.
        fs::write(
            &fnt,
            valid_fnt.replace("x=0 y=0 width=20", "x=250 y=0 width=20"),
        )
        .unwrap();
        assert!(!validate_atlas_pair(&fnt));

        // Path traversal basename rejected.
        fs::write(&fnt, valid_fnt.replace("Sample.png", "../Sample.png")).unwrap();
        assert!(!validate_atlas_pair(&fnt));

        // Multi-page rejected.
        fs::write(&fnt, valid_fnt.replace("pages=1", "pages=2")).unwrap();
        assert!(!validate_atlas_pair(&fnt));

        // Missing PNG rejected.
        fs::write(&fnt, valid_fnt).unwrap();
        fs::remove_file(&png).unwrap();
        assert!(!validate_atlas_pair(&fnt));
    }

    #[test]
    fn real_repo_six_atlases_pass_pair_validation() {
        let fonts = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../openpilot/selfdrive/assets/fonts");
        for stem in [
            "Inter-Medium",
            "Inter-Bold",
            "Inter-SemiBold",
            "Inter-Regular",
            "unifont",
            "KaiGenGothicKR-Bold",
        ] {
            assert!(
                validate_atlas_pair(&fonts.join(format!("{stem}.fnt"))),
                "{stem}.fnt failed validation"
            );
        }
    }

    #[test]
    fn xvfb_atlas_deferred_unifont_fallback_and_lazy_glyphs() {
        if std::env::var_os("DISPLAY").is_none() {
            return;
        }
        std::env::set_var("OFFSCREEN", "1");
        let repo_assets =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");

        // 1. ko boot skips eager unifont load, keeps Font::Unifont priority, and transitions all locales.
        {
            let mut r = Renderer::new(
                Config {
                    big: false,
                    large_viewport: false,
                    pc: true,
                    scale: 1.0,
                },
                &repo_assets,
                false,
                "ko",
            )
            .expect("ko renderer init");
            assert!(!r.has_loaded_font("unifont"));
            assert!(r.has_loaded_font("KaiGenGothicKR-Bold"));
            assert_eq!(r.font_for_text(Font::Unifont, "한국어"), Font::Unifont);
            assert_eq!(r.font_for_text(Font::Normal, "한국어"), Font::Display);

            // Language transitions: ko -> en -> ja -> zh-CHS -> zh-CHT -> th -> ko.
            r.set_language("en");
            assert!(!r.has_loaded_font("unifont"));
            assert_eq!(r.font_for_text(Font::Normal, "Settings 123"), Font::Normal);
            assert_eq!(r.font_for_text(Font::Normal, "한글 Mixed"), Font::Display);

            r.set_language("ja");
            assert!(r.has_loaded_font("unifont"));
            let unifont_id = r.font_id(Font::Unifont);
            r.ensure_unifont(); // idempotent second call
            assert_eq!(r.font_id(Font::Unifont), unifont_id);

            for (lang, sample) in [
                ("ja", "日本語 設定 東京"),
                ("zh-CHS", "简体中文 龙"),
                ("zh-CHT", "繁體中文 漢"),
                ("th", "ภาษาไทย"),
                ("ko", "한국어 123 ABC ⚙"),
            ] {
                r.set_language(lang);
                let sz = r.measure(Font::Normal, sample, 48.0, 0.0);
                assert!(sz.x > 0.0 && sz.y > 0.0, "zero measure for {lang}");
                r.begin();
                r.text(TextDraw {
                    font: Font::Normal,
                    text: sample,
                    position: Point { x: 10.0, y: 10.0 },
                    size: 48.0,
                    spacing: 0.0,
                    color: 0xFFFF_FFFF,
                })
                .unwrap();
                r.end();
            }

            // Dynamic missing glyphs (Jamo, CJK, Thai, symbols, and unmapped PUA) use bounded lazy cache.
            for text in [
                "ㄱㄴㄷ ᄀᄂᄃ",
                "漢東京龙語設定",
                "ภาษาไทย ⚙✕✔",
                "Unmapped \u{E000} test",
            ] {
                let sz = r.measure(Font::Display, text, 48.0, 0.0);
                assert!(sz.x > 0.0 && sz.y > 0.0, "zero measure for {text}");
                r.begin();
                r.text(TextDraw {
                    font: Font::Display,
                    text,
                    position: Point { x: 10.0, y: 80.0 },
                    size: 48.0,
                    spacing: 0.0,
                    color: 0xFFFF_FFFF,
                })
                .unwrap();
                r.end();
            }
            assert!(
                r.surface.lazy_atlas_count() <= 2,
                "lazy atlas count exceeded bound: {}",
                r.surface.lazy_atlas_count()
            );
        }

        // 2. Spinner mode skips unifont even if ensure_unifont is called, and handles missing PNG via TTF fallback.
        {
            let tmp = tempfile::tempdir().unwrap();
            let tmp_fonts = tmp.path().join("fonts");
            fs::create_dir_all(&tmp_fonts).unwrap();
            for entry in fs::read_dir(repo_assets.join("fonts")).unwrap() {
                let entry = entry.unwrap();
                if entry.file_type().unwrap().is_file() {
                    fs::copy(entry.path(), tmp_fonts.join(entry.file_name())).unwrap();
                }
            }
            for png in ["img_spinner_comma.png", "img_spinner_track.png"] {
                fs::copy(repo_assets.join(png), tmp.path().join(png)).unwrap();
            }
            // Remove Inter-Medium.png, corrupt KaiGenGothicKR-Bold.png, corrupt unifont.fnt.
            fs::remove_file(tmp_fonts.join("Inter-Medium.png")).unwrap();
            fs::write(tmp_fonts.join("KaiGenGothicKR-Bold.png"), b"not-a-png").unwrap();
            fs::write(
                tmp_fonts.join("unifont.fnt"),
                "info face=\"unifont\" size=-16\ncommon scaleW=16 scaleH=16 pages=2\n",
            )
            .unwrap();

            let mut spin = Renderer::new(
                Config {
                    big: false,
                    large_viewport: false,
                    pc: true,
                    scale: 1.0,
                },
                tmp.path(),
                true,
                "ko",
            )
            .expect("spinner fallback init");
            spin.ensure_unifont();
            assert!(!spin.has_loaded_font("unifont"));
            let sz = spin.measure(Font::Normal, "booting 100%", 48.0, 0.0);
            assert!(sz.x > 0.0 && sz.y > 0.0);
            drop(spin);

            let mut ui = Renderer::new(
                Config {
                    big: false,
                    large_viewport: false,
                    pc: true,
                    scale: 1.0,
                },
                tmp.path(),
                false,
                "ko",
            )
            .expect("ui corrupt atlas fallback init");
            ui.set_language("ja");
            assert!(ui.has_loaded_font("unifont"));
            let sz = ui.measure(Font::Normal, "한국어 English 東京", 48.0, 0.0);
            assert!(sz.x > 0.0 && sz.y > 0.0);
            ui.begin();
            ui.text(TextDraw {
                font: Font::Unifont,
                text: "日本語 ภาษาไทย",
                position: Point { x: 10.0, y: 10.0 },
                size: 32.0,
                spacing: 0.0,
                color: 0xFFFF_FFFF,
            })
            .unwrap();
            ui.end();
        }
    }
}
