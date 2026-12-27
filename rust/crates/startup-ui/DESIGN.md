# Startup UI source contract

For large viewports (`tici`/`tizi`, `BIG=1`) and `TextWindow`, the unchanged
`openpilot/system/ui/{spinner,text}.py` and their application, scroll-panel,
Widget and Button implementations remain the visual reference.

For the `mici` (536×240) boot spinner, the layout uses the approved Cavin fill
boot design ("캐빈이 채워져요"): the Cavin mark on the left (`118,106`, scale
`1.75`), holding a white steering wheel arc with two orange hands that stay
visible at every progress level, fills from bottom to top in orange (`#ffb066`–`#f4772a`) over a dark
brown base (`#2a1a10`, stroke `#6b3d1c`) with always-visible sprout leaves,
face plate, and mint eyes that stay closed as a rounded line (`2.4` logo units,
~60% gently breathing brightness) while waiting/0%, open along
`smoothstep(p * 1.02)` up to `20.0` at 100%, and blink occasionally only once
fully open (or open smoothly over ~0.4s if boot finishes without progress). The
legacy rotating green ring is removed on `mici`. Right-column text shows
`Cavin` (50 bold), `Pilot` (26), localized Korean boot status (19, wrapped up
to two lines inside `x 224–516` with `...` overflow truncation; unknown strings
pass through verbatim and error details are never dropped), and percentage (17,
only while progress is active and below 100%). The network label sits at top
right (`516,26`, right-aligned, 15, `#9a9a9a`), mapping `no network` to
`네트워크 없음`. Web/React/Lighthouse and external design-gallery
recommendations do not apply to this existing raylib surface.

## Layout and tokens

Logical viewport is 2160×1080 when hardware is tici/tizi or BIG=1; otherwise
536×240. BIG alone controls FONT_SCALE (1.242 vs 1.16), NORMAL Inter font weight
(Regular vs Medium), and TextWindow layout. Preserve the source distinction.
SCALE changes the even-sized physical framebuffer and input/scissor coordinates.
The source auto-scale is min(monitor/logical)*0.95, clamped to at least 0.3 when
monitor space is insufficient; it is otherwise 1.

Spinner large/small: texture 360/140; bar 1000×20 / 268×10; wrapped gap 50/10;
center gap 150/20; horizontal margin 100/20; text 96/28; line height 104/32;
IP 72/36 at top36/12; status48/28, gap14/4. Logo and track use original images;
track alpha is premultiplied, assets resized preserving aspect, bilinear filtered.
Background black, text/progress white, track darkgray(55), IP(230,230,230,235),
status lightgray(200). The ring rotates360 degrees/sec, retaining source frame time.

TextWindow BIG/small: margin50/20, spacing40/30, text72/25, lineheight80/25,
button310×160 /150×80. IP large-viewport/small: size50/18, reserved band80/28.
The body alone scrolls and is scissored; IP and button stay fixed. Content starts
at its bottom. Button bottom-right, radius10, white2px border, black fill,
Inter-Medium text(228), centered with source floor positioning and font scale.
Its label is Exit on PC, Reboot on board. Preserve the source IP measurement/draw
font-size distinction and fixed layout even where its spacing is imperfect.

## Typography and resources

Prefer existing .fnt atlas, then matching .ttf, then .otf, then original missing
.fnt fallback. An atlas is uploaded as alpha only, cut to the 256-row step below its
last glyph, and sampled as white through a texture swizzle. Each window first draws a
small sample over a color and reads it back; where that or the swizzle fails, the atlas
stays gray+alpha, and raylib's own LoadFont is the last resort. raylib's per-glyph image
copies are dropped, so ImageDrawText must not be used with these fonts. The "Font
textures:" log line names the path and size of each font and the result of that check. Source glyph sets: ASCII32..126 for ordinary fonts, plus Hangul
AC00..D7A3 and Han4E00..9FFF/3400..4DBF for DISPLAY/UNIFONT. Raster sizes200,
DISPLAY48, UNIFONT16. Generate mipmaps/trilinear filtering except UNIFONT.
Spinner loads NORMAL+Pretendard on large viewports, and adds Inter-Bold and
KaiGenGothicKR-Bold on `mici` for the Cavin title and Korean boot status;
TextWindow loads source font weights. Missing fonts or images fall back safely
so boot is never blocked.
Font fallback uses DISPLAY only for th/zh-CHT/zh-CHS/ko/ja and if loaded.
Assets and fonts remain original licensed external files; no substituted artwork.

## States and interaction

Spinner stdin accepts available newline records and stops each read batch at a
blank line/EOF. Digits latch clamped0..100 progress; text updates last status,
wrapping only before progress first becomes active. Progress retains last status;
status collapses whitespace and binary-search truncates with literal three dots.
Wrap behavior preserves source indentation, paragraph blanks and hyphen splits.

Scroll uses wheel50px, drag threshold12px, offset filter tau0.1, velocity filter
0.05 at20FPS, exponential friction5/sec, out-of-bounds movement /3 and stronger
friction, settle tolerance0.01. Button tracks press-start inside, cancels outside,
permits reentry, and fires only on release inside after a tracked press. Slot0 is
the active button/scroll input. PC events update each frame; board input follows
the source two-slot140Hz polling/evdev boundary. Exit/reboot follows request-close.
Network label is current IPv4:6999 or `no network`; five-second monitor retains
last IP for two failures and clears on the third. UI timing/policy is unchanged.

## Verification and limitations

Compare original source policy and actual raylib rendering in an isolated X server,
including small/large geometry, progress/status, error text/scroll and exit input.
Screenshots must show actual drawn text/textures/controls, never a pasted reference.
External raylib/GL/EGL/DRM, fonts/assets and board input ABI remain explicit; generic
host rendering is not AGNOS/device acceptance. Parent reviews screenshots independently.
