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
            Ok(font) => {
                report_fonts(&self.surface, &[("unifont", font)]);
                self.fonts.insert("unifont".to_owned(), font.id);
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
            && font != Font::PretendardRaw
            && font != Font::BoldRaw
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
            Font::PretendardRaw => self.pretendard,
            Font::BoldRaw => self.fonts.get("Inter-Bold").copied().unwrap_or(self.normal),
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

/// Parses a `.fnt` file whose shape and image size are what the renderer expects.
pub(super) fn read_atlas(fnt_path: &Path) -> Option<ffi::FontAtlas> {
    let Ok(meta) = fs::metadata(fnt_path) else {
        return None;
    };
    if !meta.is_file() || meta.len() == 0 || meta.len() > MAX_FNT_BYTES {
        return None;
    }
    let Ok(text) = fs::read_to_string(fnt_path) else {
        return None;
    };
    let mut stage = 0u8; // 0: info -> 1: common -> 2: page -> 3: chars -> 4: char...
    let mut info_size: Option<i32> = None;
    let mut scale_w = None;
    let mut scale_h = None;
    let mut pages = None;
    let mut line_height = None;
    let mut base = None;
    let mut page_file: Option<&str> = None;
    let mut declared_chars = None;
    let mut glyphs = Vec::new();
    let mut seen_ids = std::collections::HashSet::new();

    for line in text.lines() {
        if line.starts_with("info ") {
            if stage != 0 {
                return None;
            }
            let size = parse_i32_attr(line, "size")?;
            if size == 0 || size.checked_abs().is_none_or(|s| s > 4096) {
                return None;
            }
            info_size = Some(size);
            stage = 1;
        } else if line.starts_with("common ") {
            if stage != 1 {
                return None;
            }
            line_height = parse_i32_attr(line, "lineHeight");
            base = parse_i32_attr(line, "base");
            scale_w = parse_i32_attr(line, "scaleW");
            scale_h = parse_i32_attr(line, "scaleH");
            pages = parse_i32_attr(line, "pages");
            stage = 2;
        } else if line.starts_with("page ") {
            if stage != 2 || parse_i32_attr(line, "id") != Some(0) {
                return None;
            }
            page_file = parse_attr(line, "file");
            stage = 3;
        } else if line.starts_with("chars ") {
            if stage != 3 {
                return None;
            }
            declared_chars = parse_i32_attr(line, "count");
            stage = 4;
        } else if line.starts_with("char ") {
            if stage != 4 {
                return None;
            }
            let (Some(_), Some(sw), Some(sh), Some(1), Some(_), Some(_), Some(_)) = (
                info_size,
                scale_w,
                scale_h,
                pages,
                line_height,
                page_file,
                declared_chars,
            ) else {
                return None;
            };
            let (Some(id), Some(x), Some(y), Some(w), Some(h)) = (
                parse_i32_attr(line, "id"),
                parse_i32_attr(line, "x"),
                parse_i32_attr(line, "y"),
                parse_i32_attr(line, "width"),
                parse_i32_attr(line, "height"),
            ) else {
                return None;
            };
            let (Some(xoffset), Some(yoffset), Some(xadvance)) = (
                parse_i32_attr(line, "xoffset"),
                parse_i32_attr(line, "yoffset"),
                parse_i32_attr(line, "xadvance"),
            ) else {
                return None;
            };
            if parse_i32_attr(line, "page") != Some(0) {
                return None;
            }
            if !(0..=0x10_FFFF).contains(&id) || !seen_ids.insert(id) {
                return None;
            }
            let (Some(right), Some(bottom)) = (x.checked_add(w), y.checked_add(h)) else {
                return None;
            };
            if x < 0 || y < 0 || w < 0 || h < 0 || right > sw || bottom > sh {
                return None;
            }
            if xoffset.checked_abs().is_none_or(|v| v > MAX_ATLAS_DIM)
                || yoffset.checked_abs().is_none_or(|v| v > MAX_ATLAS_DIM)
                || !(0..=MAX_ATLAS_DIM).contains(&xadvance)
            {
                return None;
            }
            glyphs.push(ffi::AtlasGlyph {
                value: id,
                x,
                y,
                width: w,
                height: h,
                offset_x: xoffset,
                offset_y: yoffset,
                advance: xadvance,
            });
        } else if stage == 4
            && (line.is_empty() || line.starts_with("kernings ") || line.starts_with("kerning "))
        {
            continue;
        } else {
            return None;
        }
    }

    if stage != 4 {
        return None;
    }

    let (
        Some(_),
        Some(sw),
        Some(sh),
        Some(1),
        Some(lh),
        Some(base_val),
        Some(png_name),
        Some(declared),
    ) = (
        info_size,
        scale_w,
        scale_h,
        pages,
        line_height,
        base,
        page_file,
        declared_chars,
    )
    else {
        return None;
    };
    let Ok(declared_usize) = usize::try_from(declared) else {
        return None;
    };
    if sw <= 0
        || sh <= 0
        || sw > MAX_ATLAS_DIM
        || sh > MAX_ATLAS_DIM
        || lh <= 0
        || lh > MAX_ATLAS_DIM
        || !(0..=MAX_ATLAS_DIM).contains(&base_val)
        || declared_usize == 0
        || declared_usize > 131_072
        || glyphs.len() != declared_usize
    {
        return None;
    }
    if png_name.is_empty()
        || png_name.contains('/')
        || png_name.contains('\\')
        || png_name.contains("..")
        || !png_name
            .rsplit('.')
            .next()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("png"))
    {
        return None;
    }
    let parent = fnt_path.parent()?;
    let png_path = parent.join(png_name);
    let (pw, ph) = read_png_dimensions(&png_path)?;
    if (pw, ph) != (sw, sh) {
        return None;
    }
    Some(ffi::FontAtlas {
        image: png_path.to_str()?.to_owned(),
        base_size: lh,
        width: sw,
        height: sh,
        glyphs,
    })
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LoadedFont {
    pub id: u32,
    method: &'static str,
}

/// GPU bytes of a font texture, counting its mip levels.
fn texture_bytes(texture: ffi::FontTexture) -> u64 {
    const GRAYSCALE: i32 = 1;
    let pixel = if texture.format == GRAYSCALE { 1 } else { 2 };
    let side = |full: i32, level: i32| u64::try_from((full >> level).max(1)).unwrap_or(0);
    (0..texture.mipmaps)
        .map(|level| side(texture.width, level) * side(texture.height, level) * pixel)
        .sum()
}

/// One line naming how each font was uploaded, so a device log shows which path it took.
pub(super) fn report_fonts(surface: &ffi::Surface, fonts: &[(&str, LoadedFont)]) {
    let mut total = 0;
    let mut line = String::from("Font textures:");
    for (name, font) in fonts {
        let Ok(texture) = surface.font_texture(font.id) else {
            continue;
        };
        total += texture_bytes(texture);
        line += &format!(
            " {name}={} {}x{}x{};",
            font.method, texture.width, texture.height, texture.mipmaps
        );
    }
    eprintln!(
        "{line} {:.1} MiB; alpha draw check {}",
        total as f64 / f64::from(1 << 20),
        surface.alpha_check_result()
    );
}

pub(super) fn load_mici_spinner_font(
    surface: Pin<&mut ffi::Surface>,
    root: &Path,
    name: &str,
    size: i32,
    include_korean: bool,
) -> Result<LoadedFont, Error> {
    let Some(source) = resolve_source_font(root, name) else {
        return load_font_with_fallback(surface, root, name);
    };
    let mut points: Vec<i32> = (32..127).collect();
    if include_korean {
        const BOOT_KO: &str = "네트워크없음시동준비중런타임패키지확인각업데이트새버전시작주행모델목록내려받는검증완료대기초후재시도압축푸는기존파일사용실패미적용현재실행끝연결오류경고복구잠시만기다려주세요캐빈채워져요변경불가초기화저장읽기쓰기장치부팅화면로딩진행률가나다라마바사아자차카타파하거너더러머버서어저처커터퍼허고노도로모보소오조초코토포호구누두루무부수우주추쿠투푸후그느드르므브스으즈츠크트프흐기니디리미비시이지치키티피히…·–";
        points.extend(BOOT_KO.chars().map(|c| c as i32));
    }
    points.sort_unstable();
    points.dedup();
    let source_str = source
        .to_str()
        .ok_or(Error::Contract("font path is not UTF-8"))?;
    match surface.font(source_str, size, &points, false, true) {
        Ok(id) => Ok(LoadedFont {
            id,
            method: "subset",
        }),
        Err(error) => {
            eprintln!("Compact spinner font {name} failed ({error}), falling back");
            Err(error.into())
        }
    }
}

pub(super) fn load_font_with_fallback(
    mut surface: Pin<&mut ffi::Surface>,
    root: &Path,
    name: &str,
) -> Result<LoadedFont, Error> {
    let (size, mipmaps) = font_size_and_mipmaps(name);
    let fnt = root.join(format!("{name}.fnt"));
    if let Some(atlas) = read_atlas(&fnt) {
        for (alpha, method) in [(true, "alpha"), (false, "gray-alpha")] {
            if alpha && !surface.as_mut().alpha_textures() {
                continue;
            }
            match surface.as_mut().font_atlas(&atlas, alpha, mipmaps) {
                Ok(id) => return Ok(LoadedFont { id, method }),
                Err(error) => eprintln!("Font {name} not loaded as {method}: {error}"),
            }
        }
        let fnt_str = fnt
            .to_str()
            .ok_or(Error::Contract("font path is not UTF-8"))?;
        match surface.as_mut().font(fnt_str, size, &[], true, mipmaps) {
            Ok(id) => {
                return Ok(LoadedFont {
                    id,
                    method: "legacy",
                })
            }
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
    let Some(source) = resolve_source_font(root, name) else {
        return Err(Error::Contract(
            "source font unavailable after atlas validation failure",
        ));
    };
    eprintln!("Loading source font: {}", source.display());
    let points = font_points(name);
    let source_str = source
        .to_str()
        .ok_or(Error::Contract("font path is not UTF-8"))?;
    let id = surface.font(source_str, size, &points, false, mipmaps)?;
    Ok(LoadedFont {
        id,
        method: "source",
    })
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
    fn read_atlas_checks_header_basename_coords_and_png_dimensions() {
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
        assert!(read_atlas(&fnt).is_some());

        // Out-of-bounds glyph coordinates rejected.
        fs::write(
            &fnt,
            valid_fnt.replace("x=0 y=0 width=20", "x=250 y=0 width=20"),
        )
        .unwrap();
        assert!(read_atlas(&fnt).is_none());

        // Path traversal basename rejected.
        fs::write(&fnt, valid_fnt.replace("Sample.png", "../Sample.png")).unwrap();
        assert!(read_atlas(&fnt).is_none());

        // Multi-page rejected.
        fs::write(&fnt, valid_fnt.replace("pages=1", "pages=2")).unwrap();
        assert!(read_atlas(&fnt).is_none());

        // Missing PNG rejected.
        fs::write(&fnt, valid_fnt).unwrap();
        fs::remove_file(&png).unwrap();
        assert!(read_atlas(&fnt).is_none());

        // Restore PNG for Major 3 regression checks:
        fs::write(&png, &png_bytes).unwrap();
        // 1. Declared chars count mismatch (2 vs 1 actual char line).
        fs::write(&fnt, valid_fnt.replace("chars count=1", "chars count=2")).unwrap();
        assert!(read_atlas(&fnt).is_none());
        // 2. i32 overflow on x + width (must return false cleanly, never panic).
        fs::write(
            &fnt,
            valid_fnt.replace("x=0 y=0 width=20", "x=10 y=0 width=2147483647"),
        )
        .unwrap();
        assert!(read_atlas(&fnt).is_none());
        // 3. i32 overflow on y + height (must return false cleanly, never panic).
        fs::write(
            &fnt,
            valid_fnt
                .replace("height=20", "height=2147483647")
                .replace("y=0", "y=5"),
        )
        .unwrap();
        assert!(read_atlas(&fnt).is_none());
        // 4. Duplicate glyph id rejected.
        let dup_fnt = format!(
            "{valid_fnt}char id=65 x=20 y=0 width=20 height=20 xoffset=0 yoffset=0 xadvance=20 page=0 chnl=15\n"
        )
        .replace("chars count=1", "chars count=2");
        fs::write(&fnt, dup_fnt).unwrap();
        assert!(read_atlas(&fnt).is_none());
        // 5. Invalid negative xadvance rejected.
        fs::write(&fnt, valid_fnt.replace("xadvance=20", "xadvance=-1")).unwrap();
        assert!(read_atlas(&fnt).is_none());
        // 6. Header out of order (char before chars, common/page swapped, info/common swapped, page/chars swapped) rejected.
        for bad_order in [
            "\
info face=\"Sample\" size=-48
common lineHeight=48 base=40 scaleW=256 scaleH=128 pages=1
page id=0 file=\"Sample.png\"
char id=65 x=0 y=0 width=20 height=20 xoffset=0 yoffset=0 xadvance=20 page=0 chnl=15
chars count=1
",
            "\
info face=\"Sample\" size=-48
page id=0 file=\"Sample.png\"
common lineHeight=48 base=40 scaleW=256 scaleH=128 pages=1
chars count=1
char id=65 x=0 y=0 width=20 height=20 xoffset=0 yoffset=0 xadvance=20 page=0 chnl=15
",
            "\
common lineHeight=48 base=40 scaleW=256 scaleH=128 pages=1
info face=\"Sample\" size=-48
page id=0 file=\"Sample.png\"
chars count=1
char id=65 x=0 y=0 width=20 height=20 xoffset=0 yoffset=0 xadvance=20 page=0 chnl=15
",
            "\
info face=\"Sample\" size=-48
common lineHeight=48 base=40 scaleW=256 scaleH=128 pages=1
chars count=1
page id=0 file=\"Sample.png\"
char id=65 x=0 y=0 width=20 height=20 xoffset=0 yoffset=0 xadvance=20 page=0 chnl=15
",
        ] {
            fs::write(&fnt, bad_order).unwrap();
            assert!(
                read_atlas(&fnt).is_none(),
                "must reject out-of-order headers:\n{bad_order}"
            );
        }
    }

    #[test]
    fn real_repo_six_atlases_pass_pair_validation() {
        let fonts =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets/fonts");
        for stem in [
            "Inter-Medium",
            "Inter-Bold",
            "Inter-SemiBold",
            "Inter-Regular",
            "unifont",
            "KaiGenGothicKR-Bold",
        ] {
            assert!(
                read_atlas(&fonts.join(format!("{stem}.fnt"))).is_some(),
                "{stem}.fnt failed validation"
            );
        }
    }

    /// A driver can store the swizzle, answer that it is set, and still draw without it.
    #[test]
    fn a_driver_that_ignores_the_swizzle_gets_gray_alpha_atlases() {
        const CHILD: &str = "STARTUP_UI_TEST_IGNORED_SWIZZLE";
        if std::env::var_os("DISPLAY").is_none() {
            return;
        }
        if std::env::var_os(CHILD).is_some() {
            let assets =
                Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
            let config = Config {
                big: false,
                large_viewport: false,
                pc: true,
                scale: 1.0,
            };
            let mut r = Renderer::new(config, &assets, true, "en").unwrap();
            let font = load_font_with_fallback(
                r.surface.pin_mut(),
                &assets.join("fonts"),
                "Inter-Regular",
            )
            .unwrap();
            assert_eq!(font.method, "gray-alpha");
            println!("result: {}", r.surface.alpha_check_result());
            return;
        }
        let directory = tempfile::tempdir().unwrap();
        let built = std::process::Command::new("cc")
            .args(["-shared", "-fPIC", "-o"])
            .arg(directory.path().join("libGLESv2.so"))
            .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("native/ignored_swizzle_fixture.c"))
            .status()
            .unwrap();
        assert!(built.success());
        let mut libraries = directory.path().as_os_str().to_owned();
        if let Some(rest) = std::env::var_os("LD_LIBRARY_PATH") {
            libraries.push(":");
            libraries.push(rest);
        }
        let output = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["a_driver_that_ignores_the_swizzle", "--nocapture"])
            .env(CHILD, "1")
            .env("OFFSCREEN", "1")
            .env("LD_LIBRARY_PATH", libraries)
            .output()
            .unwrap();
        let text = String::from_utf8_lossy(&output.stdout);
        assert!(output.status.success(), "{output:?}");
        if text.contains("result: unsupported") {
            eprintln!("ignored swizzle not covered: this GL context has no swizzle");
        } else {
            assert!(text.contains("result: drawn wrong"), "{text}");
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
            assert_eq!(
                r.font_id_for_text(Font::PretendardRaw, "120"),
                r.fonts["Pretendard-SemiBold"]
            );
            assert_eq!(
                r.font_id_for_text(Font::Pretendard, "어린이"),
                r.fonts["KaiGenGothicKR-Bold"]
            );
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

        // 3. Major 1 regression: two brand-new CJK glyphs drawn in separate draw calls within ONE frame
        //    must BOTH produce bright pixels (render batch flushed before replacing old lazy atlas texture).
        {
            let mut r = Renderer::new_window(
                Window {
                    config: Config {
                        big: false,
                        large_viewport: false,
                        pc: true,
                        scale: 1.0,
                    },
                    dimensions: (512.0, 128.0),
                    title: "LazyGlyphPixelTest".into(),
                    spinner: false,
                    language: "ko".into(),
                },
                &repo_assets,
            )
            .expect("pixel test renderer init");
            r.surface.pin_mut().render_target(512, 128).unwrap();
            r.begin();
            r.clear(0x0000_00FF).unwrap();
            r.text(TextDraw {
                font: Font::Display,
                text: "漢",
                position: Point { x: 40.0, y: 24.0 },
                size: 64.0,
                spacing: 0.0,
                color: 0xFFFF_FFFF,
            })
            .unwrap();
            r.text(TextDraw {
                font: Font::Display,
                text: "京",
                position: Point { x: 260.0, y: 24.0 },
                size: 64.0,
                spacing: 0.0,
                color: 0xFFFF_FFFF,
            })
            .unwrap();
            r.end();
            let pixels = r.surface.capture_pixels().unwrap();
            assert_eq!(pixels.len(), 512 * 128 * 4);
            let mut left_bright = 0usize;
            let mut right_bright = 0usize;
            for y in 0..128usize {
                for x in 0..512usize {
                    let off = (y * 512 + x) * 4;
                    if pixels[off] > 128 && pixels[off + 1] > 128 && pixels[off + 2] > 128 {
                        if (20..180).contains(&x) {
                            left_bright += 1;
                        } else if (220..380).contains(&x) {
                            right_bright += 1;
                        }
                    }
                }
            }
            assert!(
                left_bright >= 50,
                "first lazy CJK glyph disappeared before batch flush: left_bright={left_bright}, right_bright={right_bright}"
            );
            assert!(
                right_bright >= 50,
                "second lazy CJK glyph missing: left_bright={left_bright}, right_bright={right_bright}"
            );
        }

        // 4. Major 3 regression: corrupt FNT (mismatched chars count) + missing TTF/OTF
        //    must NEVER be handed to Raylib LoadFont, and Renderer falls back safely to default font.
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
            let corrupt_fnt = fs::read_to_string(tmp_fonts.join("Inter-Medium.fnt"))
                .unwrap()
                .replace("chars count=219", "chars count=220");
            fs::write(tmp_fonts.join("Inter-Medium.fnt"), corrupt_fnt).unwrap();
            for ext in ["ttf", "otf"] {
                let p = tmp_fonts.join(format!("Inter-Medium.{ext}"));
                if p.exists() {
                    fs::remove_file(p).unwrap();
                }
            }

            let mut r = Renderer::new(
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
            .expect("renderer must survive missing TTF + corrupt FNT via safe default fallback");
            assert!(
                !r.has_loaded_font("Inter-Medium"),
                "corrupt Inter-Medium.fnt must not be loaded when TTF is absent"
            );
            assert!(
                load_font_with_fallback(r.surface.pin_mut(), &tmp_fonts, "Inter-Medium").is_err(),
                "load_font_with_fallback must return Err instead of passing corrupt FNT to Raylib"
            );
            let sz = r.measure(Font::NormalRaw, "Fallback OK", 32.0, 0.0);
            assert!(sz.x > 0.0 && sz.y > 0.0);
        }

        // 5. Major 1 (re-review) regression: swapping `common` and `page` lines in real `Inter-Medium.fnt`
        //    must be rejected by validator and safely fall back to TTF (or default font when TTF absent)
        //    without passing the malformed FNT to Raylib (which would SIGSEGV).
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
            let fnt_path = tmp_fonts.join("Inter-Medium.fnt");
            let mut lines: Vec<String> = fs::read_to_string(&fnt_path)
                .unwrap()
                .lines()
                .map(str::to_owned)
                .collect();
            assert!(lines[1].starts_with("common ") && lines[2].starts_with("page "));
            lines.swap(1, 2);
            fs::write(&fnt_path, format!("{}\n", lines.join("\n"))).unwrap();
            assert!(
                read_atlas(&fnt_path).is_none(),
                "swapped common/page Inter-Medium.fnt must be rejected"
            );

            // 5a. With Inter-Medium.ttf present -> safe fallback to TTF without SIGSEGV.
            let r_ttf = Renderer::new(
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
            .expect("swapped common/page FNT must safely fall back to TTF");
            assert!(r_ttf.has_loaded_font("Inter-Medium"));
            let sz = r_ttf.measure(Font::NormalRaw, "TTF Fallback OK", 32.0, 0.0);
            assert!(sz.x > 0.0 && sz.y > 0.0);
            drop(r_ttf);

            // 5b. Without Inter-Medium.ttf -> never passed to Raylib, safe fallback to default font.
            for ext in ["ttf", "otf"] {
                let p = tmp_fonts.join(format!("Inter-Medium.{ext}"));
                if p.exists() {
                    fs::remove_file(p).unwrap();
                }
            }
            let mut r_def = Renderer::new(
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
            .expect("swapped common/page FNT without TTF must safely fall back to default font");
            assert!(!r_def.has_loaded_font("Inter-Medium"));
            assert!(
                load_font_with_fallback(r_def.surface.pin_mut(), &tmp_fonts, "Inter-Medium")
                    .is_err()
            );
            let sz = r_def.measure(Font::NormalRaw, "Default Fallback OK", 32.0, 0.0);
            assert!(sz.x > 0.0 && sz.y > 0.0);
        }

        // 6. Every atlas loading method must keep raylib's glyph metrics and draw the same pixels.
        {
            const METHODS: [&str; 3] = ["legacy", "gray-alpha", "alpha"];
            const LINES: [(&str, f32); 4] = [
                ("Speed 123 km/h  @#&%$ (){}[]", 14.0),
                ("AaGgQq 0123456789 .,:;!?+-=/", 40.0),
                ("한글 설정 값 훑더 English", 48.0),
                ("88 갑", 176.0),
            ];
            let mut r = Renderer::new_window(
                Window {
                    config: Config {
                        big: false,
                        large_viewport: false,
                        pc: true,
                        scale: 1.0,
                    },
                    dimensions: (1024.0, 360.0),
                    title: "AtlasMethodTest".into(),
                    spinner: true,
                    language: "ko".into(),
                },
                &repo_assets,
            )
            .expect("atlas method test renderer init");
            r.surface.pin_mut().render_target(1024, 360).unwrap();
            let alpha_supported = r.surface.pin_mut().alpha_textures();
            assert_eq!(alpha_supported, r.surface.alpha_check_result() == "passed");
            for name in [
                "Inter-Regular",
                "Pretendard-SemiBold",
                "KaiGenGothicKR-Bold",
                "unifont",
            ] {
                let path = repo_assets.join(format!("fonts/{name}.fnt"));
                let atlas = read_atlas(&path).unwrap();
                let (size, mipmaps) = font_size_and_mipmaps(name);
                let mut expected: Option<(ffi::FontTexture, Vec<ffi::Point>, Vec<u8>)> = None;
                for method in METHODS {
                    if method == "alpha" && !alpha_supported {
                        eprintln!("alpha atlas not covered: this GL context has no swizzle");
                        continue;
                    }
                    let mut surface = r.surface.pin_mut();
                    let font = if method == "legacy" {
                        surface
                            .as_mut()
                            .font(path.to_str().unwrap(), size, &[], true, mipmaps)
                    } else {
                        surface
                            .as_mut()
                            .font_atlas(&atlas, method == "alpha", mipmaps)
                    }
                    .unwrap();
                    let texture = r.surface.font_texture(font).unwrap();
                    let sizes = LINES
                        .map(|(text, size)| r.surface.measure(font, text, size, 0.0).unwrap())
                        .to_vec();
                    r.begin();
                    r.clear(0x1020_40FF).unwrap();
                    let mut y = 4.0;
                    for (text, size) in LINES {
                        r.surface
                            .pin_mut()
                            .text(font, text, ffi::Point { x: 8.0, y }, size, 0.0, 0xFFC0_80FF)
                            .unwrap();
                        y += size * 1.2;
                    }
                    r.end();
                    let pixels = r.surface.capture_pixels().unwrap();
                    let Some((full, wanted_sizes, wanted)) = &expected else {
                        assert!(
                            pixels.chunks(4).any(|pixel| pixel[0] > 200),
                            "{name} drew nothing"
                        );
                        expected = Some((texture, sizes, pixels));
                        continue;
                    };
                    let same = |a: &ffi::Point, b: &ffi::Point| (a.x, a.y) == (b.x, b.y);
                    assert!(
                        sizes.iter().zip(wanted_sizes).all(|(a, b)| same(a, b)),
                        "{name} {method} text size"
                    );
                    assert_eq!(texture.mipmaps, full.mipmaps, "{name} {method}");
                    assert!(texture.height < full.height, "{name} {method}");
                    let worst = pixels.iter().zip(wanted).map(|(a, b)| a.abs_diff(*b)).max();
                    eprintln!("{name} {method}: worst channel difference {worst:?}");
                    assert!(worst <= Some(2), "{name} {method}: {worst:?}");
                }
            }
        }
    }

    #[test]
    fn mici_spinner_renders_dynamic_korean_error_glyphs_via_lazy_fallback() {
        if std::env::var_os("DISPLAY").is_none() {
            return;
        }
        let repo_assets =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
        let cfg = Config {
            big: false,
            large_viewport: false,
            pc: true,
            scale: 1.0,
        };
        let mut r = Renderer::new(cfg, &repo_assets, true, "ko").expect("mici spinner renderer");
        r.surface.pin_mut().render_target(536, 240).unwrap();

        let render_status = |r: &mut Renderer, msg: &str| -> Vec<u8> {
            let mut sp = crate::spinner::Spinner::default();
            sp.set_text(msg, cfg, r).unwrap();
            r.begin();
            r.clear(crate::draw::BLACK).unwrap();
            sp.render(cfg, "no network", 0.05, r).unwrap();
            r.end();
            r.surface.capture_pixels().unwrap()
        };

        let real_err = render_status(
            &mut r,
            "Runtime update failed: 권한 거부: starting the installed version abc1234",
        );
        let qmark_err = render_status(
            &mut r,
            "Runtime update failed: ?? 거부: starting the installed version abc1234",
        );
        assert!(
            r.surface.lazy_atlas_count() >= 1,
            "mici spinner must lazily load fallback glyphs for missing Korean error text"
        );
        assert_ne!(
            real_err, qmark_err,
            "dynamic Korean error reason must not collapse into question marks"
        );

        let real_unknown = render_status(&mut r, "알 수 없는 문제: 통신 끊김");
        let qmark_unknown = render_status(&mut r, "? 수 없는 ??: ?? ??");
        assert_ne!(
            real_unknown, qmark_unknown,
            "unknown Korean status must not collapse into question marks"
        );
    }
}
