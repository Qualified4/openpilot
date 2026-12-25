use crate::{
    bridge::ffi,
    config::Config,
    draw::{Draw, TextDraw},
    geometry::{Point, Rect},
    text::{Font, Measure},
    Error,
};
use std::{
    collections::HashMap,
    marker::PhantomData,
    path::{Path, PathBuf},
    rc::Rc,
};
#[derive(Clone, Copy, Debug)]
pub struct TextureOptions {
    pub width: Option<i32>,
    pub height: Option<i32>,
    pub premultiply: bool,
    pub keep_aspect: bool,
    pub flip_x: bool,
}
impl Default for TextureOptions {
    fn default() -> Self {
        Self {
            width: None,
            height: None,
            premultiply: false,
            keep_aspect: true,
            flip_x: false,
        }
    }
}
pub struct Window {
    pub config: Config,
    pub dimensions: (f32, f32),
    pub title: String,
    pub spinner: bool,
    pub language: String,
}
pub struct Renderer {
    texture_releases: Rc<std::cell::RefCell<Vec<u32>>>,
    resource_releases: Rc<std::cell::RefCell<Vec<resources::Release>>>,
    pub(crate) surface: cxx::UniquePtr<ffi::Surface>,
    pub config: Config,
    pub(crate) dimensions: (f32, f32),
    pub(crate) polygon_shader: Option<u32>,
    camera_shaders: [Option<u32>; 4],
    normal: u32,
    medium: u32,
    pretendard: u32,
    display: Option<u32>,
    fallback: bool,
    fonts: HashMap<String, u32>,
    comma: Option<u32>,
    track: Option<u32>,
    _thread: PhantomData<Rc<()>>,
}
impl Renderer {
    pub fn new(
        config: Config,
        assets: &Path,
        spinner: bool,
        language: &str,
    ) -> Result<Self, Error> {
        Self::new_window(
            Window {
                config,
                dimensions: (config.width(), config.height()),
                title: if spinner {
                    "Spinner".into()
                } else {
                    "Text Viewer".into()
                },
                spinner,
                language: language.into(),
            },
            assets,
        )
    }
    pub fn new_window(window: Window, assets: &Path) -> Result<Self, Error> {
        let Window {
            config,
            dimensions,
            title,
            spinner,
            language,
        } = window;
        if !dimensions.0.is_finite()
            || !dimensions.1.is_finite()
            || dimensions.0 <= 0.0
            || dimensions.1 <= 0.0
        {
            return Err(Error::Contract(
                "window dimensions must be finite and positive",
            ));
        }
        let scaled = |value: f32| {
            let value = crate::number::integer(value * config.scale)?;
            Ok::<_, Error>(value + value % 2)
        };
        let mut surface = ffi::create(
            scaled(dimensions.0)?,
            scaled(dimensions.1)?,
            &title,
            32 | if std::env::var("ENABLE_VSYNC").as_deref() == Ok("1") {
                64
            } else {
                0
            },
        )?;
        surface
            .pin_mut()
            .target_fps(if std::env::var("OFFSCREEN").as_deref() == Ok("1") {
                0
            } else {
                20
            });
        if config.scale != 1.0 {
            surface
                .pin_mut()
                .render_target(scaled(dimensions.0)?, scaled(dimensions.1)?)?;
        }
        let normal_name = if config.big {
            "Inter-Regular"
        } else {
            "Inter-Medium"
        };
        let font_dir = assets.join("fonts");
        let load_unifont_eager =
            !spinner && matches!(language.as_str(), "ja" | "zh-CHS" | "zh-CHT" | "th");
        let mut fonts = HashMap::new();
        let mut loaded = Vec::new();
        if spinner && !config.large_viewport {
            for (name, size, korean) in [
                (normal_name, 40, false),
                ("Inter-Bold", 64, false),
                ("Pretendard-SemiBold", 40, true),
            ] {
                if fonts.contains_key(name) {
                    continue;
                }
                match load_mici_spinner_font(surface.pin_mut(), &font_dir, name, size, korean)
                    .or_else(|_| load_font_with_fallback(surface.pin_mut(), &font_dir, name))
                {
                    Ok(font) => {
                        fonts.insert(name, font.id);
                        loaded.push((name, font));
                    }
                    Err(error) => {
                        eprintln!("Font {name} unavailable, using safe fallback: {error}");
                    }
                }
            }
        } else {
            let names = if spinner {
                vec![normal_name, "Pretendard-SemiBold"]
            } else {
                let mut list = vec![
                    normal_name,
                    "Inter-Medium",
                    "Inter-Bold",
                    "Inter-SemiBold",
                    "Pretendard-SemiBold",
                    "Inter-Regular",
                    "KaiGenGothicKR-Bold",
                ];
                if load_unifont_eager {
                    list.push("unifont");
                }
                list
            };
            for name in names {
                if fonts.contains_key(name) {
                    continue;
                }
                match load_font_with_fallback(surface.pin_mut(), &font_dir, name) {
                    Ok(font) => {
                        fonts.insert(name, font.id);
                        loaded.push((name, font));
                    }
                    Err(error) => {
                        eprintln!("Font {name} unavailable, using safe fallback: {error}");
                    }
                }
            }
        }
        report_fonts(&surface, &loaded);
        if !spinner {
            let primary_src = resolve_source_font(&font_dir, "KaiGenGothicKR-Bold")
                .and_then(|p| p.to_str().map(str::to_owned))
                .unwrap_or_default();
            let secondary_src = resolve_source_font(&font_dir, "unifont")
                .and_then(|p| p.to_str().map(str::to_owned))
                .unwrap_or_default();
            surface.pin_mut().set_fallback_sources(
                &primary_src,
                48,
                true,
                &secondary_src,
                16,
                false,
            );
            if !load_unifont_eager {
                if let Some(dir) = font_dir.to_str() {
                    surface.pin_mut().set_deferred_font_dir(dir);
                }
            }
        } else if !config.large_viewport {
            let primary_src = resolve_source_font(&font_dir, "Pretendard-SemiBold")
                .or_else(|| resolve_source_font(&font_dir, "KaiGenGothicKR-Bold"))
                .and_then(|p| p.to_str().map(str::to_owned))
                .unwrap_or_default();
            let secondary_src = resolve_source_font(&font_dir, "unifont")
                .and_then(|p| p.to_str().map(str::to_owned))
                .unwrap_or_default();
            surface.pin_mut().set_fallback_sources(
                &primary_src,
                40,
                true,
                &secondary_src,
                16,
                false,
            );
        }
        let normal = match fonts.get(normal_name).copied() {
            Some(id) => id,
            None => surface.pin_mut().default_font()?,
        };
        let medium = *fonts.get("Inter-Medium").unwrap_or(&normal);
        let pretendard = *fonts.get("Pretendard-SemiBold").unwrap_or(&normal);
        let display = if spinner && !config.large_viewport {
            fonts.get("Pretendard-SemiBold").copied()
        } else {
            fonts.get("KaiGenGothicKR-Bold").copied()
        };
        let mut renderer = Self {
            texture_releases: Rc::default(),
            resource_releases: Rc::default(),
            camera_shaders: [None; 4],
            surface,
            config,
            dimensions,
            polygon_shader: None,
            normal,
            medium,
            pretendard,
            display,
            fallback: matches!(language.as_str(), "th" | "zh-CHT" | "zh-CHS" | "ko" | "ja"),
            fonts: fonts
                .into_iter()
                .map(|(name, id)| (name.to_owned(), id))
                .collect(),
            comma: None,
            track: None,
            _thread: PhantomData,
        };
        if spinner && config.large_viewport {
            let size = crate::number::integer(config.spinner().texture)?;
            match renderer.load_texture(&assets.join("img_spinner_comma.png"), size, false) {
                Ok(id) => renderer.comma = Some(id),
                Err(error) => eprintln!("Spinner logo unavailable, continuing boot: {error}"),
            }
            match renderer.load_texture(&assets.join("img_spinner_track.png"), size, true) {
                Ok(id) => renderer.track = Some(id),
                Err(error) => eprintln!("Spinner track unavailable, continuing boot: {error}"),
            }
        }
        Ok(renderer)
    }
}
mod assets;
mod fonts;
mod frame;
mod paint;
use fonts::{
    load_font_with_fallback, load_mici_spinner_font, report_fonts, resolve_source_font,
};
use paint::convert;

mod camera;
mod dynamic;
pub use dynamic::{DecodedImage, DynamicTexture};
mod raw;
pub use raw::{RawImage, RawTextDraw, RawTextPaint, TextureFilter};
mod overlay;
mod resources;
mod three_d;
mod two_d;
use resources::vector;
pub use resources::{
    MeshResource, ModelPaint, ModelResource, RenderTarget, ShaderResource, TargetInfo, TargetPaint,
    Vector3,
};
pub use three_d::{Camera3D, PointBuffer3D};
pub use two_d::{PointBuffer2D, RawPoint};
