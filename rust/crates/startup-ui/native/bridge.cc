#include "bridge.h"
#include "openpilot-startup-ui/src/bridge.rs.h"
#include "rlgl.h"
#include <algorithm>
#include <fstream>
#include <mutex>
#include <clocale>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#if defined(__GLIBC__)
#include <sys/stat.h>
#endif
bool openpilot_raylib_symbol_available(const char *name);
bool openpilot_sample_as_alpha(unsigned int texture);
uint32_t openpilot_active_framebuffer();
bool openpilot_active_viewport(int *viewport);
bool openpilot_active_scissor(bool *enabled, int *box);
namespace startup_ui {
bool try_process_locale(rust::Str candidate) {
  const std::string name(candidate);
  if(name.find('\0')!=std::string::npos)throw std::runtime_error("locale contains NUL");
  return std::setlocale(LC_ALL,name.c_str())!=nullptr;
}
static void log_callback(int level,const char *format,va_list arguments) noexcept {
  try {
    va_list copy;
    va_copy(copy,arguments);
    int count=vsnprintf(nullptr,0,format,copy);
    va_end(copy);
    if (count<0) {
      trace_log(level,{reinterpret_cast<const uint8_t *>(format),std::strlen(format)});
      return;
    }
    std::vector<char> text(size_t(count)+1);
    vsnprintf(text.data(),text.size(),format,arguments);
    trace_log(level,{reinterpret_cast<const uint8_t *>(text.data()),size_t(count)});
  } catch (...) {
    // External C callbacks must not propagate C++ exceptions through raylib.
    std::fputs("raylib log formatting failed\n",stderr);
  }
}
static std::mutex window_mutex;
static bool window_owned = false;
static ::Color color(uint32_t value) {
  return {uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16),
          uint8_t(value >> 24)};
}
static ::Rectangle rectangle(Rect value) {
  return {value.x, value.y, value.width, value.height};
}
Image::Image(const char *path) : value(LoadImage(path)) {
  if (!value.data)
    throw std::runtime_error("raylib image load failed");
}
Image::Image(rust::Str extension, rust::Slice<const uint8_t> bytes) {
  if (bytes.empty() || bytes.size() > size_t(std::numeric_limits<int>::max()))
    throw std::runtime_error("invalid encoded image size");
  value = LoadImageFromMemory(std::string(extension).c_str(), bytes.data(), int(bytes.size()));
  if (!value.data) throw std::runtime_error("raylib encoded image load failed");
}
Image::Image(int32_t width, int32_t height, uint32_t tint) {
  if (width <= 0 || height <= 0) throw std::runtime_error("blank image dimensions must be positive");
  value = GenImageColor(width,height,color(tint));
  if (!value.data) throw std::runtime_error("raylib image allocation failed");
}
Image::~Image() { UnloadImage(value); }
Image::Image(::Texture2D texture) : value(LoadImageFromTexture(texture)) {
  if(!value.data)throw std::runtime_error("texture readback failed");
}
int32_t Image::width() const { return value.width; }
int32_t Image::height() const { return value.height; }
int32_t Image::format() const {return value.format;}
void Image::rgba_format() {ImageFormat(&value,PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);}
void Image::flip_vertical() {ImageFlipVertical(&value);}
rust::Slice<const uint8_t> Image::rgba_view() const {
  if(!value.data || value.width<=0 || value.height<=0 || value.format!=PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)throw std::runtime_error("image is not RGBA");
  const uint64_t size=uint64_t(value.width)*uint64_t(value.height)*4;
  if(size>uint64_t(std::numeric_limits<std::ptrdiff_t>::max()))throw std::runtime_error("image RGBA size overflow");
  return {static_cast<const uint8_t *>(value.data),size_t(size)};
}
rust::Vec<uint8_t> Image::encode(rust::Str extension) const {
  int size=0;auto *data=ExportImageToMemory(value,std::string(extension).c_str(),&size);
  struct Guard {unsigned char *value;~Guard(){MemFree(value);}} guard{data};
  if(!data || size<=0)throw std::runtime_error("image memory encode failed");
  rust::Vec<uint8_t> encoded;encoded.reserve(size);
  for(int i=0;i<size;++i)encoded.push_back(data[i]);
  return encoded;
}
void Image::export_file(rust::Str path) const {if(!ExportImage(value,std::string(path).c_str()))throw std::runtime_error("image export failed");}
rust::Vec<uint8_t> Image::rgba() {
  ImageFormat(&value, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
  if (!value.data || value.width <= 0 || value.height <= 0 || value.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
    throw std::runtime_error("image RGBA conversion failed");
  const uint64_t size = uint64_t(value.width) * uint64_t(value.height) * 4;
  if (size > SIZE_MAX) throw std::runtime_error("image RGBA size overflow");
  rust::Vec<uint8_t> result;
  result.reserve(size_t(size));
  const auto *data = static_cast<const uint8_t *>(value.data);
  for (size_t index = 0; index < size_t(size); ++index) result.push_back(data[index]);
  return result;
}
void Image::premultiply() { ImageAlphaPremultiply(&value); }
void Image::flip_horizontal() { ImageFlipHorizontal(&value); }
void Image::resize(int32_t width, int32_t height) {
  if (width > 0 && height > 0)
    ImageResize(&value, width, height);
}
Surface::Surface(int32_t width, int32_t height, rust::Str title,
                 uint32_t flags, int32_t level, bool apply_flags) {
  std::lock_guard<std::mutex> lock(window_mutex);
  if (window_owned)
    throw std::runtime_error("raylib window already owned");
  SetTraceLogLevel(level);
  SetTraceLogCallback(log_callback);
  if(apply_flags)SetConfigFlags(flags);
  InitWindow(width, height, std::string(title).c_str());
  if (!IsWindowReady())
    throw std::runtime_error("raylib window initialization failed");
  try {openpilot_active_framebuffer();} catch (...) {CloseWindow();throw;}
  window_owned = true;
}
Surface::~Surface() {
  std::lock_guard<std::mutex> lock(window_mutex);
  for (auto &model : models) if (model.meshCount > 0) UnloadModel(model);
  for (auto &mesh : meshes) if (mesh.vertexCount > 0) UnloadMesh(mesh);
  for (auto &value : targets) if (value.id) UnloadRenderTexture(value);
  for (auto &texture : textures)
    if (texture.id) UnloadTexture(texture);
  const uint32_t default_tex = GetFontDefault().texture.id;
  for (size_t index = 0; index < fonts.size(); ++index) {
    if (int64_t(index) != default_font_index && fonts[index].texture.id != 0 &&
        fonts[index].texture.id != default_tex) {
      UnloadFont(fonts[index]);
    }
  }
  for (auto *lazy : {&lazy_primary, &lazy_secondary}) {
    if (lazy->font.texture.id != 0 && lazy->font.texture.id != default_tex) {
      UnloadFont(lazy->font);
      lazy->font = {};
    }
  }
  for (auto &shader : shaders)
    if (shader.id) UnloadShader(shader);
  if (target.id)
    UnloadRenderTexture(target);
  if (shader.id)
    UnloadShader(shader);
  if (IsWindowReady())
    CloseWindow();
  window_owned = false;
}
uint32_t Surface::texture(Image &image, int32_t logical_width,
                          int32_t logical_height) {
  auto value = LoadTextureFromImage(image.value);
  SetTextureFilter(value, TEXTURE_FILTER_BILINEAR);
  SetTextureWrap(value, TEXTURE_WRAP_CLAMP);
  if (logical_width > 0 && logical_height > 0) {
    value.width = logical_width;
    value.height = logical_height;
  }
  textures.push_back(value);
  return textures.size() - 1;
}
void Surface::clear(uint32_t tint) noexcept { ClearBackground(color(tint)); }
uint32_t Surface::default_font() {
  if (default_font_index < 0) {
    default_font_index = int64_t(fonts.size());
    fonts.push_back(GetFontDefault());
  }
  return uint32_t(default_font_index);
}
void Surface::font_bilinear(uint32_t index) {
  SetTextureFilter(fonts.at(index).texture, TEXTURE_FILTER_BILINEAR);
}
void Surface::rectangle_rec(Rect rect, uint32_t tint) {
  DrawRectangleRec(rectangle(rect), color(tint));
}
void Surface::rectangle_lines_ex(Rect rect, float thickness, uint32_t tint) {
  DrawRectangleLinesEx(rectangle(rect), thickness, color(tint));
}
void Surface::triangle(Point a, Point b, Point c, uint32_t tint) {
  DrawTriangle({a.x,a.y}, {b.x,b.y}, {c.x,c.y}, color(tint));
}
void Surface::push_matrix() { rlPushMatrix(); }
void Surface::pop_matrix() { rlPopMatrix(); }
void Surface::scale(float x,float y,float z) { rlScalef(x,y,z); }
// Optional symbol: a raylib build without it draws upright instead of failing to start.
void Surface::rotate(float degrees) {
  static const bool available = openpilot_raylib_symbol_available("rlRotatef");
  if (available) rlRotatef(degrees, 0, 0, 1);
}
void Surface::translate(float x,float y,float z) { rlTranslatef(x,y,z); }
void Surface::begin_capture() {
  if (!target.id) throw std::runtime_error("capture render target missing");
  BeginTextureMode(target);
}
void Surface::end_capture() { EndTextureMode(); }
TargetInfo Surface::capture_info() const {if(!target.id)throw std::runtime_error("capture target missing");return {target.id,target.texture.id,target.texture.width,target.texture.height};}
void Surface::capture_draw(TexturePaint paint) {if(!target.id)throw std::runtime_error("capture target missing");DrawTexturePro(target.texture,rectangle(paint.source),rectangle(paint.destination),{paint.origin.x,paint.origin.y},paint.rotation,color(paint.tint));}
void Surface::frame_begin() {BeginDrawing();}
void Surface::capture_filter(int32_t filter) {if(!target.id)throw std::runtime_error("capture target missing");SetTextureFilter(target.texture,filter);}
std::unique_ptr<Image> Surface::capture_image() const {if(!target.id)throw std::runtime_error("capture target missing");rlDrawRenderBatchActive();return std::make_unique<Image>(target.texture);}
std::unique_ptr<Image> Surface::target_image(uint32_t index) const {const auto value=targets.at(index);if(!value.id)throw std::runtime_error("render target released");rlDrawRenderBatchActive();return std::make_unique<Image>(value.texture);}
void Surface::text_batch(rust::Str text,rust::Slice<const TextPaint> paints) {
  const auto encoded=std::string(text);
  for(const auto &paint:paints) draw_text_indexed(paint.font,encoded,{paint.position.x,paint.position.y},paint.size,paint.spacing,color(paint.color));
}
void Surface::frame_end() {EndDrawing();}
void Surface::texture_filter(uint32_t index, int32_t filter) {
  const auto value = textures.at(index);
  if (!value.id) throw std::runtime_error("texture has been released");
  SetTextureFilter(value, filter);
}
void Surface::texture_size(uint32_t index,int32_t width,int32_t height) {auto &value=textures.at(index);if(!value.id || width<=0 || height<=0)throw std::runtime_error("invalid logical texture dimensions");value.width=width;value.height=height;}
void Surface::uniform_texture(uint32_t shader_index,rust::Str name,uint32_t texture_index) {const auto shader=shaders.at(shader_index);const auto texture=textures.at(texture_index);if(!shader.id || !texture.id)throw std::runtime_error("shader texture released");SetShaderValueTexture(shader,GetShaderLocation(shader,std::string(name).c_str()),texture);}
static ::Vector3 vector3(Vector3 value) { return {value.x,value.y,value.z}; }
static ::Camera3D camera3d(Camera3D value) { return {vector3(value.position),vector3(value.target),vector3(value.up),value.fovy,value.projection}; }
Points3D::Points3D(rust::Slice<const float> input) {
  if (input.size() % 3 || input.size()/3 > size_t(std::numeric_limits<int>::max())) throw std::runtime_error("invalid 3D point buffer");
  values.reserve(input.size()/3);
  for (size_t index=0;index<input.size();index+=3) values.push_back({input[index],input[index+1],input[index+2]});
}
Points2D::Points2D(uint32_t capacity) {
  if(capacity>uint32_t(std::numeric_limits<int>::max()))throw std::runtime_error("2D point capacity exceeds native range");
  values.resize(capacity);
}
void Points2D::update(rust::Slice<const Point> points) {
  if(points.size()>values.size())throw std::runtime_error("2D point update exceeds retained capacity");
  for(size_t index=0;index<points.size();++index)values[index]={points[index].x,points[index].y};
  length=points.size();
}
std::unique_ptr<Points2D> points2d(uint32_t capacity) {return std::make_unique<Points2D>(capacity);}
void Surface::strip2d(const Points2D &points,uint32_t offset,uint32_t count,uint32_t tint) {
  if(uint64_t(offset)+count>points.length || count>uint32_t(std::numeric_limits<int>::max()))throw std::runtime_error("2D point draw exceeds uploaded range");
  if(count>=3) {if(!strip2d_available())throw std::runtime_error("2D triangle strip primitive is unavailable");DrawTriangleStrip(points.values.data()+offset,int(count),color(tint));}
}
bool Surface::strip2d_available() const {return openpilot_raylib_symbol_available("DrawTriangleStrip");}
void Surface::mode3d_begin(Camera3D camera) { BeginMode3D(camera3d(camera)); }
void Surface::mode3d_end() { EndMode3D(); }
void Surface::viewport(int32_t x,int32_t y,int32_t width,int32_t height) { rlViewport(x,y,width,height); }
void Surface::triangle3d(Vector3 a,Vector3 b,Vector3 c,uint32_t tint) { DrawTriangle3D(vector3(a),vector3(b),vector3(c),color(tint)); }
void Surface::line3d(Vector3 a,Vector3 b,uint32_t tint) { DrawLine3D(vector3(a),vector3(b),color(tint)); }
void Surface::sphere(Vector3 center,float radius,int32_t rings,int32_t slices,uint32_t tint) { DrawSphereEx(vector3(center),radius,rings,slices,color(tint)); }
void Surface::cube_v(Vector3 center,Vector3 size,uint32_t tint) { DrawCubeV(vector3(center),vector3(size),color(tint)); }
bool Surface::strip_available() const {return openpilot_raylib_symbol_available("DrawTriangleStrip3D");}
void Surface::strip3d(const Points3D &points,uint32_t tint) {if(!strip_available())throw std::runtime_error("triangle strip primitive unavailable");DrawTriangleStrip3D(points.values.data(),int(points.values.size()),color(tint));}
Point Surface::world_to_screen(Vector3 point,Camera3D camera,int32_t width,int32_t height) const { auto value=GetWorldToScreenEx(vector3(point),camera3d(camera),width,height); return {value.x,value.y}; }
void Surface::culling(bool enabled) { if (enabled) rlEnableBackfaceCulling(); else rlDisableBackfaceCulling(); }
void Surface::vertices_begin(int32_t mode) { rlBegin(mode); }
void Surface::vertex3(Vector3 point) { rlVertex3f(point.x,point.y,point.z); }
void Surface::color4(uint32_t tint) { auto value=color(tint); rlColor4ub(value.r,value.g,value.b,value.a); }
void Surface::vertices_end() { rlEnd(); }
uint32_t Surface::target_create(int32_t width,int32_t height) {
  if (width<=0 || height<=0) throw std::runtime_error("render target dimensions must be positive");
  // LoadRenderTexture leaves framebuffer 0 bound; keep whatever the caller was drawing into
  const auto previous=openpilot_active_framebuffer();
  rlDrawRenderBatchActive();
  auto value=LoadRenderTexture(width,height);
  rlEnableFramebuffer(previous);
  if (!value.id) throw std::runtime_error("render target allocation failed");
  for (size_t index=0;index<targets.size();++index) if (!targets[index].id) {targets[index]=value;return index;}
  targets.push_back(value);return targets.size()-1;
}
uint32_t Surface::overlay_create(int32_t width,int32_t height) {
  if(width<=0 || height<=0)throw std::runtime_error("overlay dimensions must be positive");
  auto value=LoadRenderTexture(width,height);
  // Preserve partial/zero allocation metadata so the Rust owner can fall back
  // once and release every allocated attachment, as the source does.
  for(size_t index=0;index<targets.size();++index)if(!targets[index].id && !targets[index].texture.id && !targets[index].depth.id){targets[index]=value;return index;}
  targets.push_back(value);return targets.size()-1;
}
uint32_t Surface::framebuffer() const {return openpilot_active_framebuffer();}
bool Surface::overlay_complete(uint32_t index) const {
  const auto value=targets.at(index);
  return value.id && value.texture.id && rlFramebufferComplete(value.id);
}
void Surface::framebuffer_bind(uint32_t framebuffer) {rlEnableFramebuffer(framebuffer);}
void Surface::render_flush() {rlDrawRenderBatchActive();}
void Surface::coverage_begin() {
  ClearBackground(BLANK);
  rlSetBlendFactorsSeparate(0x0302,0x0303,1,0x0303,0x8006,0x8006);
  BeginBlendMode(BLEND_CUSTOM_SEPARATE);
}
void Surface::overlay_composite(uint32_t index,float width,float height) {
  const auto value=targets.at(index);
  if(!value.id || !value.texture.id)throw std::runtime_error("overlay target unavailable");
  BeginBlendMode(BLEND_ALPHA_PREMULTIPLY);
  DrawTexturePro(value.texture,{0,0,float(value.texture.width),-float(value.texture.height)},{0,0,width,height},{0,0},0,WHITE);
  EndBlendMode();
}
void Surface::target_release(uint32_t index) { auto &value=targets.at(index); if (value.id || value.texture.id || value.depth.id) UnloadRenderTexture(value); value={}; }
void Surface::target_begin(uint32_t index) { const auto value=targets.at(index); if (!value.id) throw std::runtime_error("render target released"); BeginTextureMode(value); }
void Surface::external_target_begin(TargetInfo info) {
  if(!info.framebuffer || !info.texture || info.width<=0 || info.height<=0)throw std::runtime_error("invalid external render target");
  RenderTexture2D value{};value.id=info.framebuffer;value.texture={info.texture,info.width,info.height,1,PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
  BeginTextureMode(value);
}
void Surface::target_end() { EndTextureMode(); }
// Draw into a render target in the middle of a frame without raylib's texture mode: EndTextureMode
// returns to framebuffer 0 and the window's viewport, not to the target the frame is drawing into
// (the device's rotated output), so bind directly and restore the caller's state afterwards.
void Surface::offscreen_begin(uint32_t index) {
  const auto value=targets.at(index);
  if (!value.id) throw std::runtime_error("render target released");
  if (offscreen.active) throw std::runtime_error("offscreen pass already open");
  rlDrawRenderBatchActive();
  offscreen.framebuffer = openpilot_active_framebuffer();
  offscreen.has_viewport = openpilot_active_viewport(offscreen.viewport);
  offscreen.projection = rlGetMatrixProjection();
  offscreen.modelview = rlGetMatrixModelview();
  // the frame's scissor box is in its own target's pixels: it would clip the larger target
  offscreen.has_scissor = openpilot_active_scissor(&offscreen.scissor_on, offscreen.scissor);
  if (offscreen.has_scissor) rlDisableScissorTest();
  offscreen.active = true;
  offscreen.height = value.texture.height;
  const float w = float(value.texture.width), h = float(value.texture.height);
  rlEnableFramebuffer(value.id);
  rlViewport(0, 0, value.texture.width, value.texture.height);
  ::Matrix ortho{};  // rlOrtho(0, w, h, 0, 0, 1), as raylib sets up a 2D target
  ortho.m0 = 2.0f / w;
  ortho.m5 = -2.0f / h;
  ortho.m10 = -2.0f;
  ortho.m12 = -1.0f;
  ortho.m13 = 1.0f;
  ortho.m14 = -1.0f;
  ortho.m15 = 1.0f;
  ::Matrix identity{};
  identity.m0 = identity.m5 = identity.m10 = identity.m15 = 1.0f;
  rlSetMatrixProjection(ortho);
  rlSetMatrixModelview(identity);
  ClearBackground(BLANK);
}
void Surface::offscreen_end() {
  if (!offscreen.active) return;
  rlDrawRenderBatchActive();
  rlEnableFramebuffer(offscreen.framebuffer);
  if (offscreen.has_viewport)
    rlViewport(offscreen.viewport[0], offscreen.viewport[1], offscreen.viewport[2], offscreen.viewport[3]);
  rlSetMatrixProjection(offscreen.projection);
  rlSetMatrixModelview(offscreen.modelview);
  if (offscreen.has_scissor && offscreen.scissor_on) {
    rlEnableScissorTest();
    rlScissor(offscreen.scissor[0], offscreen.scissor[1], offscreen.scissor[2], offscreen.scissor[3]);
  } else {
    rlDisableScissorTest();  // a box left open inside the pass must not clip the frame
  }
  offscreen.active = false;
}
TargetInfo Surface::target_info(uint32_t index) const { const auto value=targets.at(index);if(!value.id)throw std::runtime_error("render target released");return {value.id,value.texture.id,value.texture.width,value.texture.height}; }
rust::Vec<uint8_t> Surface::target_pixels(uint32_t index,bool flip_vertical) const {
  const auto value=targets.at(index);if(!value.id)throw std::runtime_error("render target released");
  rlDrawRenderBatchActive(); auto image=LoadImageFromTexture(value.texture);
  if(!image.data)throw std::runtime_error("target readback failed");
  struct Guard {::Image &value;~Guard(){UnloadImage(value);}} guard{image};
  if(flip_vertical)ImageFlipVertical(&image);
  if(image.format!=PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)ImageFormat(&image,PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
  const auto length=uint64_t(image.width)*uint64_t(image.height)*4;
  rust::Vec<uint8_t> bytes;bytes.reserve(length);const auto *data=static_cast<const uint8_t *>(image.data);
  for(uint64_t i=0;i<length;++i) bytes.push_back(data[i]);
  return bytes;
}
void Surface::target_draw(uint32_t index,TexturePaint paint) {const auto value=targets.at(index);if(!value.id)throw std::runtime_error("render target released");DrawTexturePro(value.texture,rectangle(paint.source),rectangle(paint.destination),{paint.origin.x,paint.origin.y},paint.rotation,color(paint.tint));}
void Surface::target_filter(uint32_t index,int32_t filter) { const auto value=targets.at(index);if(!value.id)throw std::runtime_error("render target released");SetTextureFilter(value.texture,filter); }
uint32_t Surface::mesh_create(rust::Slice<const float> vertices,rust::Slice<const float> normals,rust::Slice<const uint8_t> colors) {
  if(vertices.size()<9 || vertices.size()%9 || vertices.size()!=normals.size() || colors.size()!=vertices.size()/3*4 || vertices.size()>size_t(std::numeric_limits<unsigned int>::max()/sizeof(float)))throw std::runtime_error("invalid mesh buffers");
  ::Mesh mesh{};mesh.vertexCount=int(vertices.size()/3);mesh.triangleCount=mesh.vertexCount/3;
  mesh.vertices=static_cast<float *>(MemAlloc(vertices.size()*sizeof(float)));mesh.normals=static_cast<float *>(MemAlloc(normals.size()*sizeof(float)));mesh.colors=static_cast<unsigned char *>(MemAlloc(colors.size()));
  if(!mesh.vertices || !mesh.normals || !mesh.colors){MemFree(mesh.vertices);MemFree(mesh.normals);MemFree(mesh.colors);throw std::runtime_error("mesh allocation failed");}
  std::memcpy(mesh.vertices,vertices.data(),vertices.size()*sizeof(float));std::memcpy(mesh.normals,normals.data(),normals.size()*sizeof(float));std::memcpy(mesh.colors,colors.data(),colors.size());
  struct Guard {::Mesh *value;~Guard(){if(value)UnloadMesh(*value);}} guard{&mesh};
  for(size_t index=0;index<meshes.size();++index)if(meshes[index].vertexCount==0){meshes[index]=mesh;guard.value=nullptr;return index;}
  meshes.push_back(mesh);guard.value=nullptr;return meshes.size()-1;
}
void Surface::mesh_upload(uint32_t index,bool dynamic) {
  auto &value=meshes.at(index);if(value.vertexCount<=0)throw std::runtime_error("mesh released");
  if(value.vboId)throw std::runtime_error("mesh already uploaded");
  UploadMesh(&value,dynamic);
}
void Surface::mesh_release(uint32_t index) {auto &value=meshes.at(index);if(value.vertexCount>0){UnloadMesh(value);value={};}}
uint32_t Surface::model_from_mesh(uint32_t mesh_index) {
  auto &mesh=meshes.at(mesh_index);if(mesh.vertexCount<=0 || !mesh.vboId)throw std::runtime_error("mesh not uploaded");
  auto value=LoadModelFromMesh(mesh);mesh={};
  if(!IsModelValid(value)){UnloadModel(value);throw std::runtime_error("model allocation failed");}
  struct Guard {::Model *value;~Guard(){if(value)UnloadModel(*value);}} guard{&value};
  for(size_t index=0;index<models.size();++index)if(models[index].meshCount==0){models[index]=value;guard.value=nullptr;return index;}
  models.push_back(value);guard.value=nullptr;return models.size()-1;
}
void Surface::model_release(uint32_t index) {auto &value=models.at(index);if(value.meshCount>0){UnloadModel(value);value={};}}
void Surface::model_draw(uint32_t index,ModelPaint paint) {auto value=models.at(index);if(value.meshCount==0)throw std::runtime_error("model released");DrawModelEx(value,vector3(paint.position),vector3(paint.rotation_axis),paint.rotation_angle,vector3(paint.scale),color(paint.tint));}
void Surface::shader_begin(uint32_t index) {auto value=shaders.at(index);if(!value.id)throw std::runtime_error("shader released");BeginShaderMode(value);}
void Surface::shader_end() {EndShaderMode();}
void Surface::blend_custom(int32_t source,int32_t destination,int32_t equation) {rlSetBlendFactors(source,destination,equation);BeginBlendMode(BLEND_CUSTOM);}
void Surface::blend_end() {EndBlendMode();}
void Surface::texture_release(uint32_t index) noexcept {
  if (index < textures.size() && textures[index].id) {
    UnloadTexture(textures[index]);
    textures[index] = {};
  }
}
uint32_t Surface::pixel_texture(int32_t width, int32_t height, rust::Slice<const uint8_t> rgba) {
  if (width <= 0 || height <= 0 || uint64_t(width)*uint64_t(height)*4 != rgba.size())
    throw std::runtime_error("invalid RGBA texture dimensions");
  ::Image image{const_cast<uint8_t *>(rgba.data()), width, height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
  auto value=LoadTextureFromImage(image);
  if (!value.id) throw std::runtime_error("RGBA texture upload failed");
  for (size_t index=0;index<textures.size();++index) if (!textures[index].id) {textures[index]=value;return index;}
  textures.push_back(value);
  return textures.size()-1;
}
void Surface::smooth_texture(uint32_t texture) {
  const auto value = textures.at(texture);
  SetTextureFilter(value, TEXTURE_FILTER_BILINEAR);
  SetTextureWrap(value, TEXTURE_WRAP_CLAMP);
}
void Surface::pixel_update(uint32_t index,rust::Slice<const uint8_t> rgba) {
  const auto value=textures.at(index);
  if(!value.id || value.format!=PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 || uint64_t(value.width)*uint64_t(value.height)*4!=rgba.size()) throw std::runtime_error("invalid RGBA texture update");
  UpdateTexture(value,rgba.data());
}
void Surface::ring(Ring ring) {
  DrawRing({ring.center.x, ring.center.y}, ring.inner, ring.outer, ring.start, ring.end, ring.segments, color(ring.color));
}
namespace {
constexpr size_t kMaxLazyCodepoints = 2048;

uint16_t read_be16(const uint8_t *p) {
  return uint16_t((uint16_t(p[0]) << 8) | uint16_t(p[1]));
}
uint32_t read_be32(const uint8_t *p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
         (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

bool valid_loaded_font(const ::Font &value, uint32_t default_tex) {
  return value.texture.id != 0 && value.texture.id != default_tex &&
         value.texture.width > 0 && value.texture.height > 0 &&
         value.baseSize > 0 && value.glyphCount > 0 &&
         value.recs != nullptr && value.glyphs != nullptr;
}

void build_glyph_lookup(const ::Font &font, std::unordered_map<int, int> &index,
                        const ::GlyphInfo *&glyphs_ptr, int &count, int &fallback) {
  glyphs_ptr = font.glyphs;
  count = font.glyphCount;
  fallback = 0;
  index.clear();
  index.reserve(size_t(font.glyphCount) * 2);
  for (int i = 0; i < font.glyphCount; ++i) {
    if (font.glyphs[i].value == 63) fallback = i;
    index.emplace(font.glyphs[i].value, i);
  }
}

void load_sfnt_cmap(const std::string &path,
                    std::vector<std::pair<uint32_t, uint32_t>> &out) {
  out.clear();
  if (path.empty()) return;
  std::ifstream in(path, std::ios::binary);
  if (!in) return;
  in.seekg(0, std::ios::end);
  const auto end_pos = in.tellg();
  if (end_pos < 12 || end_pos > 64 * 1024 * 1024) return;
  std::vector<uint8_t> data(static_cast<size_t>(end_pos));
  in.seekg(0, std::ios::beg);
  if (!in.read(reinterpret_cast<char *>(data.data()), end_pos)) return;

  const size_t n = data.size();
  const uint16_t num_tables = read_be16(data.data() + 4);
  if (12 + size_t(num_tables) * 16 > n) return;
  uint32_t cmap_off = 0, cmap_len = 0;
  for (uint16_t i = 0; i < num_tables; ++i) {
    const size_t rec = 12 + size_t(i) * 16;
    if (std::memcmp(data.data() + rec, "cmap", 4) == 0) {
      cmap_off = read_be32(data.data() + rec + 8);
      cmap_len = read_be32(data.data() + rec + 12);
      break;
    }
  }
  if (cmap_off == 0 || size_t(cmap_off) + 4 > n || size_t(cmap_off) + size_t(cmap_len) > n) return;
  const uint16_t subtables = read_be16(data.data() + cmap_off + 2);
  if (size_t(cmap_off) + 4 + size_t(subtables) * 8 > n) return;

  uint32_t fmt12 = 0, fmt4 = 0;
  for (uint16_t i = 0; i < subtables; ++i) {
    const size_t rec = size_t(cmap_off) + 4 + size_t(i) * 8;
    const uint16_t platform = read_be16(data.data() + rec);
    const uint16_t encoding = read_be16(data.data() + rec + 2);
    const uint32_t rel = read_be32(data.data() + rec + 4);
    if (size_t(cmap_off) + size_t(rel) + 2 > n) continue;
    const uint32_t abs_off = cmap_off + rel;
    const uint16_t fmt = read_be16(data.data() + abs_off);
    if (fmt == 12 && ((platform == 3 && encoding == 10) || (platform == 0 && encoding >= 3))) {
      fmt12 = abs_off;
    } else if (fmt == 4 && ((platform == 3 && encoding == 1) || platform == 0) && fmt4 == 0) {
      fmt4 = abs_off;
    }
  }

  std::vector<std::pair<uint32_t, uint32_t>> raw;
  if (fmt12 != 0 && size_t(fmt12) + 16 <= n) {
    const uint32_t num_groups = read_be32(data.data() + fmt12 + 12);
    if (size_t(fmt12) + 16 + size_t(num_groups) * 12 <= n) {
      raw.reserve(num_groups);
      for (uint32_t g = 0; g < num_groups; ++g) {
        const size_t pos = size_t(fmt12) + 16 + size_t(g) * 12;
        const uint32_t s = read_be32(data.data() + pos);
        const uint32_t e = read_be32(data.data() + pos + 4);
        const uint32_t gid = read_be32(data.data() + pos + 8);
        if (s <= e) {
          if (gid != 0) raw.emplace_back(s, e);
          else if (s < e) raw.emplace_back(s + 1, e);
        }
      }
    }
  } else if (fmt4 != 0 && size_t(fmt4) + 14 <= n) {
    const uint16_t seg_count = read_be16(data.data() + fmt4 + 6) / 2;
    const size_t end_off = size_t(fmt4) + 14;
    const size_t start_off = end_off + size_t(seg_count) * 2 + 2;
    const size_t delta_off = start_off + size_t(seg_count) * 2;
    const size_t range_off = delta_off + size_t(seg_count) * 2;
    if (range_off + size_t(seg_count) * 2 <= n) {
      for (uint16_t i = 0; i < seg_count; ++i) {
        const uint16_t e = read_be16(data.data() + end_off + size_t(i) * 2);
        const uint16_t s = read_be16(data.data() + start_off + size_t(i) * 2);
        if (s == 0xFFFF && e == 0xFFFF) break;
        if (s > e) continue;
        const uint16_t delta = read_be16(data.data() + delta_off + size_t(i) * 2);
        const uint16_t roff = read_be16(data.data() + range_off + size_t(i) * 2);
        if (roff == 0) {
          uint32_t run_start = 0;
          bool in_run = false;
          for (uint32_t cp = s; cp <= e; ++cp) {
            const uint16_t gid = uint16_t((cp + delta) & 0xFFFF);
            if (gid != 0) {
              if (!in_run) { run_start = cp; in_run = true; }
            } else if (in_run) {
              raw.emplace_back(run_start, cp - 1);
              in_run = false;
            }
          }
          if (in_run) raw.emplace_back(run_start, e);
        } else {
          uint32_t run_start = 0;
          bool in_run = false;
          for (uint32_t cp = s; cp <= e; ++cp) {
            const size_t entry = range_off + size_t(i) * 2 + size_t(roff) + size_t(cp - s) * 2;
            uint16_t gid = 0;
            if (entry + 2 <= n) {
              gid = read_be16(data.data() + entry);
              if (gid != 0) gid = uint16_t((gid + delta) & 0xFFFF);
            }
            if (gid != 0) {
              if (!in_run) { run_start = cp; in_run = true; }
            } else if (in_run) {
              raw.emplace_back(run_start, cp - 1);
              in_run = false;
            }
          }
          if (in_run) raw.emplace_back(run_start, e);
        }
      }
    }
  }
  if (raw.empty()) return;
  std::sort(raw.begin(), raw.end());
  out.push_back(raw[0]);
  for (size_t i = 1; i < raw.size(); ++i) {
    if (raw[i].first <= out.back().second + 1) {
      if (raw[i].second > out.back().second) out.back().second = raw[i].second;
    } else {
      out.push_back(raw[i]);
    }
  }
}

bool cmap_contains(const std::vector<std::pair<uint32_t, uint32_t>> &ranges, int32_t cp) {
  if (cp < 0 || ranges.empty()) return false;
  const uint32_t u = uint32_t(cp);
  auto it = std::upper_bound(
      ranges.begin(), ranges.end(), u,
      [](uint32_t val, const std::pair<uint32_t, uint32_t> &r) { return val < r.first; });
  if (it == ranges.begin()) return false;
  --it;
  return u >= it->first && u <= it->second;
}

// Same decoding as raylib GetCodepointNext.
int next_codepoint(const char *ptr, int *bytes) {
  int codepoint = 0x3f;
  *bytes = 1;
  if (0xf0 == (0xf8 & ptr[0])) {
    if (((ptr[1] & 0xC0) ^ 0x80) || ((ptr[2] & 0xC0) ^ 0x80) || ((ptr[3] & 0xC0) ^ 0x80)) return codepoint;
    codepoint = ((0x07 & ptr[0]) << 18) | ((0x3f & ptr[1]) << 12) | ((0x3f & ptr[2]) << 6) | (0x3f & ptr[3]);
    *bytes = 4;
  } else if (0xe0 == (0xf0 & ptr[0])) {
    if (((ptr[1] & 0xC0) ^ 0x80) || ((ptr[2] & 0xC0) ^ 0x80)) return codepoint;
    codepoint = ((0x0f & ptr[0]) << 12) | ((0x3f & ptr[1]) << 6) | (0x3f & ptr[2]);
    *bytes = 3;
  } else if (0xc0 == (0xe0 & ptr[0])) {
    if ((ptr[1] & 0xC0) ^ 0x80) return codepoint;
    codepoint = ((0x1f & ptr[0]) << 6) | (0x3f & ptr[1]);
    *bytes = 2;
  } else if (0x00 == (0x80 & ptr[0])) {
    codepoint = ptr[0];
  }
  return codepoint;
}
}  // namespace

// Text is drawn from the texture alone, so raylib's per-glyph pixel copies are dead weight.
static void drop_glyph_images(::Font &font) {
  for (int i = 0; i < font.glyphCount; ++i) {
    UnloadImage(font.glyphs[i].image);
    font.glyphs[i].image = {};
  }
}

// Draws `texture`, one row holding `alphas`, over nothing and over a color, and compares both
// with white text of those alphas. A driver may store the swizzle yet sample without it, which
// puts an opaque box behind every glyph. Over a black background that box cannot be seen.
bool Surface::draws_as_alpha(const ::Texture &texture, const std::vector<uint8_t> &alphas) {
  constexpr ::Color kColor = {32, 96, 224, 255};
  constexpr int kTolerance = 8;  // Rounding; an ignored swizzle is off by 64 or more.
  const int count = int(alphas.size());
  const float width = float(count);
  const uint32_t index = target_create(count * 2, 1);
  rust::Vec<uint8_t> pixels;
  try {
    offscreen_begin(index);
    DrawRectangleRec({width, 0, width, 1}, kColor);
    for (const float x : {0.0f, width})
      DrawTexturePro(texture, {0, 0, width, 1}, {x, 0, width, 1}, {0, 0}, 0, WHITE);
    offscreen_end();
    pixels = target_pixels(index, false);
  } catch (...) {
    target_release(index);
    throw;
  }
  target_release(index);
  for (int x = 0; x < count * 2; ++x) {
    const ::Color under = x < count ? BLANK : kColor;
    const int alpha = alphas[size_t(x % count)];
    const auto blended = [alpha](int over, int below) {
      return (over * alpha + below * (255 - alpha)) / 255;
    };
    const int wanted[] = {blended(255, under.r), blended(255, under.g), blended(255, under.b),
                          blended(alpha, under.a)};
    for (int channel = 0; channel < 4; ++channel)
      if (std::abs(int(pixels.at(size_t(x * 4 + channel))) - wanted[channel]) > kTolerance) return false;
  }
  return true;
}

// Decided once per window. Any failure means the gray+alpha path, never the end of the process.
bool Surface::alpha_textures() noexcept {
  if (alpha_check == AlphaCheck::NotRun) {
    alpha_check = AlphaCheck::Unsupported;
    ::Texture probe = {};
    try {
      std::vector<uint8_t> alphas = {0, 85, 170, 255};
      probe = LoadTextureFromImage(
          {alphas.data(), int(alphas.size()), 1, 1, PIXELFORMAT_UNCOMPRESSED_GRAYSCALE});
      if (probe.id && openpilot_sample_as_alpha(probe.id))
        alpha_check = draws_as_alpha(probe, alphas) ? AlphaCheck::Passed : AlphaCheck::DrawnWrong;
    } catch (const std::exception &error) {
      std::fprintf(stderr, "Alpha texture check failed: %s\n", error.what());
    } catch (...) {
    }
    if (probe.id) UnloadTexture(probe);
  }
  return alpha_check == AlphaCheck::Passed;
}

rust::Str Surface::alpha_check_result() const {
  switch (alpha_check) {
    case AlphaCheck::NotRun: return "not run";
    case AlphaCheck::Unsupported: return "unsupported";
    case AlphaCheck::DrawnWrong: return "drawn wrong";
    case AlphaCheck::Passed: return "passed";
  }
  return "unknown";
}

FontTexture Surface::font_texture(uint32_t index) const {
  const auto &texture = fonts.at(index).texture;
  return {texture.width, texture.height, texture.mipmaps, texture.format};
}

// raylib's LoadFont for a `.fnt` pair, without the parts of the atlas text never samples:
// the empty rows at the bottom, the gray channel (always 255) and one image copy per glyph.
uint32_t Surface::font_atlas(const FontAtlas &atlas, bool alpha, bool mipmaps) {
  // Whole multiples keep the first eight mip levels identical to those of the full image.
  constexpr int kRowStep = 256;
  std::unique_ptr<::Image, void (*)(::Image *)> image(
      new ::Image(LoadImage(std::string(atlas.image).c_str())),
      [](::Image *value) { UnloadImage(*value); delete value; });
  if (!image->data || image->width != atlas.width || image->height != atlas.height ||
      image->format != PIXELFORMAT_UNCOMPRESSED_GRAY_ALPHA || image->mipmaps != 1)
    throw std::runtime_error("font atlas is not a GRAY_ALPHA image");
  int bottom = 0;
  for (const auto &glyph : atlas.glyphs) bottom = std::max(bottom, glyph.y + glyph.height);
  const int rows = std::min(atlas.height, (bottom / kRowStep + 1) * kRowStep);
  if (alpha) {
    auto *pixels = static_cast<uint8_t *>(image->data);
    const size_t count = size_t(atlas.width) * size_t(rows);
    uint8_t gray = 255;
    for (size_t i = 0; i < count; ++i) {
      gray &= pixels[i * 2];
      pixels[i] = pixels[i * 2 + 1];
    }
    if (gray != 255) throw std::runtime_error("font atlas uses its gray channel");
  }
  ::Image used = *image;
  used.height = rows;
  if (alpha) used.format = PIXELFORMAT_UNCOMPRESSED_GRAYSCALE;
  ::Font value = {};
  value.texture = LoadTextureFromImage(used);
  image.reset();
  if (!value.texture.id) throw std::runtime_error("font atlas upload failed");
  if (alpha && !openpilot_sample_as_alpha(value.texture.id)) {
    UnloadTexture(value.texture);
    throw std::runtime_error("font atlas alpha sampling rejected");
  }
  if (mipmaps) {
    GenTextureMipmaps(&value.texture);
    if (value.texture.mipmaps <= 1) {
      UnloadTexture(value.texture);
      throw std::runtime_error("font atlas mipmaps unavailable at this height");
    }
    SetTextureFilter(value.texture, TEXTURE_FILTER_TRILINEAR);
  }
  // UnloadFont releases both arrays with raylib's allocator, so they must come from it.
  const size_t count = atlas.glyphs.size();
  value.baseSize = atlas.base_size;
  value.glyphCount = int(count);
  value.recs = static_cast<::Rectangle *>(MemAlloc(unsigned(count * sizeof(::Rectangle))));
  value.glyphs = static_cast<::GlyphInfo *>(MemAlloc(unsigned(count * sizeof(::GlyphInfo))));
  if (!value.recs || !value.glyphs) {
    UnloadTexture(value.texture);
    MemFree(value.recs);
    MemFree(value.glyphs);
    throw std::runtime_error("font atlas glyph allocation failed");
  }
  for (size_t i = 0; i < count; ++i) {
    const auto &glyph = atlas.glyphs[i];
    value.recs[i] = {float(glyph.x), float(glyph.y), float(glyph.width), float(glyph.height)};
    value.glyphs[i] = {glyph.value, glyph.offset_x, glyph.offset_y, glyph.advance, {}};
  }
  fonts.push_back(value);
  return fonts.size() - 1;
}

uint32_t Surface::font(rust::Str path, int32_t size,
                       rust::Slice<const int32_t> points, bool atlas,
                       bool mipmaps) {
  const uint32_t default_tex = GetFontDefault().texture.id;
  std::vector<int> owned(points.begin(), points.end());
  auto value = atlas ? LoadFont(std::string(path).c_str())
                     : LoadFontEx(std::string(path).c_str(), size, owned.data(),
                                  int(owned.size()));
  if (!valid_loaded_font(value, default_tex)) {
    if (value.texture.id != 0 && value.texture.id != default_tex) {
      UnloadFont(value);
    }
    throw std::runtime_error(atlas ? "raylib font atlas load failed"
                                   : "raylib source font load failed");
  }
  drop_glyph_images(value);
  if (mipmaps && value.texture.id) {
    GenTextureMipmaps(&value.texture);
    SetTextureFilter(value.texture, TEXTURE_FILTER_TRILINEAR);
  }
  fonts.push_back(value);
  return fonts.size() - 1;
}

void Surface::set_fallback_sources(rust::Str primary_path, int32_t primary_size, bool primary_mipmaps,
                                   rust::Str secondary_path, int32_t secondary_size, bool secondary_mipmaps) {
  lazy_primary.path = std::string(primary_path);
  lazy_primary.size = primary_size;
  lazy_primary.mipmaps = primary_mipmaps;
  lazy_secondary.path = std::string(secondary_path);
  lazy_secondary.size = secondary_size;
  lazy_secondary.mipmaps = secondary_mipmaps;
}

void Surface::set_deferred_font_dir(rust::Str dir) {
  deferred_font_dir = std::string(dir);
}

rust::String Surface::take_deferred_font_dir() {
  rust::String out(deferred_font_dir);
  deferred_font_dir.clear();
  return out;
}

uint32_t Surface::lazy_atlas_count() const {
  uint32_t count = 0;
  if (lazy_primary.font.texture.id) ++count;
  if (lazy_secondary.font.texture.id) ++count;
  return count;
}

Surface::GlyphLookup &Surface::ensure_lookup(uint32_t font_index) const {
  const ::Font &font = fonts.at(font_index);
  auto &lookup = glyph_lookup[font_index];
  if (lookup.glyphs != font.glyphs || lookup.count != font.glyphCount) {
    build_glyph_lookup(font, lookup.index, lookup.glyphs, lookup.count, lookup.fallback);
  }
  return lookup;
}

bool Surface::ensure_lazy_glyphs(uint32_t font_index, const std::string &text) const {
  const auto &lookup = ensure_lookup(font_index);
  bool any_missing = false;
  bool dirty_primary = false;
  bool dirty_secondary = false;
  const char *bytes = text.c_str();
  const int size = int(text.size());
  for (int i = 0; i < size && bytes[i];) {
    int count = 0;
    const int cp = next_codepoint(&bytes[i], &count);
    i += count;
    if (cp == '\n' || cp == ' ' || cp == '\t') continue;
    if (lookup.index.find(cp) != lookup.index.end()) continue;
    any_missing = true;
    if (lazy_tried.size() >= kMaxLazyCodepoints || !lazy_tried.insert(cp).second) {
      continue;
    }
    if (!lazy_primary.path.empty()) {
      if (!lazy_primary.cmap_loaded) {
        load_sfnt_cmap(lazy_primary.path, lazy_primary.cmap_ranges);
        lazy_primary.cmap_loaded = true;
      }
      if (cmap_contains(lazy_primary.cmap_ranges, cp)) {
        lazy_primary.codepoints.push_back(cp);
        dirty_primary = true;
        continue;
      }
    }
    if (!lazy_secondary.path.empty()) {
      if (!lazy_secondary.cmap_loaded) {
        load_sfnt_cmap(lazy_secondary.path, lazy_secondary.cmap_ranges);
        lazy_secondary.cmap_loaded = true;
      }
      if (cmap_contains(lazy_secondary.cmap_ranges, cp)) {
        lazy_secondary.codepoints.push_back(cp);
        dirty_secondary = true;
      }
    }
  }
  auto rebuild = [](LazySource &src) {
    if (src.codepoints.empty() || src.path.empty()) return;
    const uint32_t default_tex = GetFontDefault().texture.id;
    ::Font next = LoadFontEx(src.path.c_str(), src.size, src.codepoints.data(),
                             int(src.codepoints.size()));
    if (!valid_loaded_font(next, default_tex)) {
      if (next.texture.id != 0 && next.texture.id != default_tex) {
        UnloadFont(next);
      }
      return;
    }
    drop_glyph_images(next);
    if (src.mipmaps) {
      GenTextureMipmaps(&next.texture);
      SetTextureFilter(next.texture, TEXTURE_FILTER_TRILINEAR);
    }
    if (src.font.texture.id != 0 && src.font.texture.id != default_tex) {
      rlDrawRenderBatchActive();
      UnloadFont(src.font);
    }
    src.font = next;
    build_glyph_lookup(src.font, src.lookup.index, src.lookup.glyphs,
                       src.lookup.count, src.lookup.fallback);
  };
  if (dirty_primary) rebuild(lazy_primary);
  if (dirty_secondary) rebuild(lazy_secondary);
  return any_missing;
}

std::pair<const ::Font *, int> Surface::resolve_glyph(uint32_t font_index, int codepoint) const {
  const ::Font &primary = fonts.at(font_index);
  const auto &lookup = ensure_lookup(font_index);
  auto found = lookup.index.find(codepoint);
  if (found != lookup.index.end()) {
    return {&primary, found->second};
  }
  if (lazy_primary.font.texture.id != 0) {
    auto f1 = lazy_primary.lookup.index.find(codepoint);
    if (f1 != lazy_primary.lookup.index.end()) {
      return {&lazy_primary.font, f1->second};
    }
  }
  if (lazy_secondary.font.texture.id != 0) {
    auto f2 = lazy_secondary.lookup.index.find(codepoint);
    if (f2 != lazy_secondary.lookup.index.end()) {
      return {&lazy_secondary.font, f2->second};
    }
  }
  return {&primary, primary.glyphs[0].value == codepoint ? 0 : lookup.fallback};
}

Point Surface::measure(uint32_t font_index, rust::Str text, float fontSize,
                       float spacing) const {
  const ::Font &font = fonts.at(font_index);
  const std::string owned(text);
  if (font.texture.id == 0 || font.baseSize <= 0 || font.glyphCount <= 0 ||
      !font.recs || !font.glyphs || !ensure_lazy_glyphs(font_index, owned)) {
    auto value = MeasureTextEx(font, owned.c_str(), fontSize, spacing);
    return {value.x, value.y};
  }
  float maxWidth = 0.0f;
  float lineWidth = 0.0f;
  float lineHeight = fontSize;
  const char *bytes = owned.c_str();
  const int size = int(owned.size());
  int lineChars = 0;
  for (int i = 0; i < size && bytes[i];) {
    int count = 0;
    const int cp = next_codepoint(&bytes[i], &count);
    i += count;
    if (cp == '\n') {
      if (lineChars > 0) {
        lineWidth += float(lineChars - 1) * spacing;
      }
      if (lineWidth > maxWidth) maxWidth = lineWidth;
      lineWidth = 0.0f;
      lineChars = 0;
      lineHeight += fontSize + 2.0f;
    } else {
      auto [resolved, idx] = resolve_glyph(font_index, cp);
      const float scale = fontSize / float(resolved->baseSize);
      if (resolved->glyphs[idx].advanceX == 0) {
        lineWidth += float(resolved->recs[idx].width) * scale;
      } else {
        lineWidth += float(resolved->glyphs[idx].advanceX) * scale;
      }
      ++lineChars;
    }
  }
  if (lineChars > 0) {
    lineWidth += float(lineChars - 1) * spacing;
  }
  if (lineWidth > maxWidth) maxWidth = lineWidth;
  return {maxWidth, lineHeight};
}

void Surface::text(uint32_t font, rust::Str text, Point position, float size,
                   float spacing, uint32_t tint) {
  draw_text_indexed(font, std::string(text), {position.x, position.y}, size,
                    spacing, color(tint));
}

// DrawTextEx and DrawTextCodepoint from the pinned raylib, with indexed lookup and bounded lazy glyph fallback.
void Surface::draw_text_indexed(uint32_t font_index, const std::string &text, ::Vector2 position,
                                float fontSize, float spacing, ::Color tint) {
  const ::Font &font = fonts.at(font_index);
  if (font.texture.id == 0 || font.baseSize <= 0 || font.glyphCount <= 0 || !font.recs || !font.glyphs) {
    DrawTextEx(font, text.c_str(), position, fontSize, spacing, tint);
    return;
  }
  const bool use_lazy = ensure_lazy_glyphs(font_index, text);
  const auto &lookup = ensure_lookup(font_index);
  float offsetX = 0.0f, offsetY = 0.0f;
  const char *bytes = text.c_str();
  const int size = int(text.size());
  for (int i = 0; i < size && bytes[i];) {
    int count = 0;
    const int codepoint = next_codepoint(&bytes[i], &count);
    if (codepoint == '\n') {
      offsetY += fontSize + 2;  // raylib textLineSpacing default; never changed here
      offsetX = 0.0f;
    } else {
      const ::Font *resolved = &font;
      int index = 0;
      if (use_lazy) {
        auto pair = resolve_glyph(font_index, codepoint);
        resolved = pair.first;
        index = pair.second;
      } else {
        auto found = lookup.index.find(codepoint);
        index = (found != lookup.index.end())
                    ? found->second
                    : (font.glyphs[0].value == codepoint ? 0 : lookup.fallback);
      }
      const float scale = fontSize / float(resolved->baseSize);
      const float padding = float(resolved->glyphPadding);
      if (codepoint != ' ' && codepoint != '\t') {
        const auto &rec = resolved->recs[index];
        const auto &info = resolved->glyphs[index];
        ::Rectangle destination = {position.x + offsetX + info.offsetX * scale - padding * scale,
                                   position.y + offsetY + info.offsetY * scale - padding * scale,
                                   (rec.width + 2.0f * padding) * scale, (rec.height + 2.0f * padding) * scale};
        ::Rectangle source = {rec.x - padding, rec.y - padding, rec.width + 2.0f * padding, rec.height + 2.0f * padding};
        DrawTexturePro(resolved->texture, source, destination, {0, 0}, 0.0f, tint);
      }
      if (resolved->glyphs[index].advanceX == 0) offsetX += float(resolved->recs[index].width) * scale + spacing;
      else offsetX += float(resolved->glyphs[index].advanceX) * scale + spacing;
    }
    i += count;
  }
}
void Surface::draw_texture(uint32_t texture, Rect rect, Point origin,
                           float rotation) {
  auto value = textures.at(texture);
  DrawTexturePro(value, {0, 0, float(value.width), float(value.height)},
                 rectangle(rect), {origin.x, origin.y}, rotation, WHITE);
}
void Surface::tinted_texture(uint32_t texture, Rect source, Rect destination, Point origin, float rotation, uint32_t tint) {
  DrawTexturePro(textures.at(texture), rectangle(source), rectangle(destination), {origin.x,origin.y}, rotation, color(tint));
}
void Surface::circle(Point center, float radius, uint32_t tint) { DrawCircleV({center.x,center.y},radius,color(tint)); }
void Surface::circle_lines(int32_t x, int32_t y, float radius, uint32_t tint) { DrawCircleLines(x,y,radius,color(tint)); }
void Surface::circle_gradient(Point center, float radius, uint32_t inner, uint32_t outer) { DrawCircleGradient({center.x,center.y},radius,color(inner),color(outer)); }
void Surface::gradient(Rect rect, uint32_t top_left, uint32_t bottom_left, uint32_t top_right, uint32_t bottom_right) {
  DrawRectangleGradientEx(rectangle(rect), color(top_left), color(bottom_left), color(top_right), color(bottom_right));
}
void Surface::line(Point start, Point end, float thick, uint32_t tint) { DrawLineEx({start.x,start.y},{end.x,end.y},thick,color(tint)); }
void Surface::integer_line(int32_t x1, int32_t y1, int32_t x2, int32_t y2, uint32_t tint) { DrawLine(x1,y1,x2,y2,color(tint)); }
void Surface::default_text(rust::Str text, int32_t x, int32_t y, int32_t size, uint32_t tint) {
  const std::string owned(text);
  DrawText(owned.c_str(),x,y,size,color(tint));
}
void Surface::rounded_segments(Rect rect, float roundness, int32_t segments, uint32_t tint, bool border) {
  if (border) DrawRectangleRoundedLinesEx(rectangle(rect), roundness, segments, 2, color(tint));
  else DrawRectangleRounded(rectangle(rect), roundness, segments, color(tint));
}
int32_t Surface::measure_default(rust::Str text, int32_t size) const {
  const std::string owned(text);
  return MeasureText(owned.c_str(), size);
}
void Surface::rounded_outline(Rect rect, float roundness, int32_t segments, float thickness, uint32_t tint) {
  DrawRectangleRoundedLinesEx(rectangle(rect), roundness, segments, thickness, color(tint));
}
void Surface::rounded(Rect rect, float roundness, uint32_t tint, bool border) {
  if (border)
    DrawRectangleRoundedLinesEx(rectangle(rect), roundness, 10, 2, color(tint));
  else
    DrawRectangleRounded(rectangle(rect), roundness, 10, color(tint));
}
void Surface::scissor(Rect rect, bool enabled) {
  // inside an offscreen pass raylib's BeginScissorMode flips against the frame's height, not the
  // bound target's, so the box lands off the target and clips everything away
  if (offscreen.active) {
    rlDrawRenderBatchActive();
    if (enabled) {
      rlEnableScissorTest();
      rlScissor(int(rect.x), offscreen.height - int(rect.y + rect.height), int(rect.width), int(rect.height));
    } else {
      rlDisableScissorTest();
    }
    return;
  }
  if (enabled)
    BeginScissorMode(int(rect.x), int(rect.y), int(rect.width),
                     int(rect.height));
  else
    EndScissorMode();
}
void Surface::render_target(int32_t width, int32_t height) {
  if (target.id) return;
  const auto previous=openpilot_active_framebuffer();
  rlDrawRenderBatchActive();
  target = LoadRenderTexture(width, height);
  rlEnableFramebuffer(previous);
  if (!target.id)
    throw std::runtime_error("raylib render texture failed");
  SetTextureFilter(target.texture, TEXTURE_FILTER_BILINEAR);
}
void Surface::begin(float scale) {
  frame_target=target;
  frame_open=true;
  if (frame_target.id)
    BeginTextureMode(frame_target);
  else
    BeginDrawing();
  ClearBackground(BLACK);
  if (scale != 1) {
    rlPushMatrix();
    rlScalef(scale, scale, 1);
  }
}
void Surface::finish_content(float scale) {
  if (scale != 1)
    rlPopMatrix();
  if (frame_target.id) {
    EndTextureMode();
    BeginDrawing();
    ClearBackground(BLACK);
    if (shader.id) BeginShaderMode(shader);
    DrawTexturePro(
        frame_target.texture,
        {0, 0, float(frame_target.texture.width), -float(frame_target.texture.height)},
        {0, 0, float(frame_target.texture.width), float(frame_target.texture.height)},
        {0, 0}, 0, WHITE);
    if (shader.id) EndShaderMode();
  }
}
// Remote capture for devices whose panel cannot be looked at: touch
// /tmp/ui_screenshot.req and the next frame is saved to /tmp/ui_screenshot.png.
// The request is checked at most once per second; each new mtime is one capture,
// so a request file owned by another user (and not removable here) fires once.
static void capture_if_requested() {
  static double checked = -1;
  static struct timespec handled = {};
  double now = GetTime();
  if (checked >= 0 && now - checked < 1.0) return;
  checked = now;
  struct stat request;
  if (stat("/tmp/ui_screenshot.req", &request) != 0) return;
  if (request.st_mtim.tv_sec == handled.tv_sec && request.st_mtim.tv_nsec == handled.tv_nsec) return;
  handled = request.st_mtim;
  rlDrawRenderBatchActive();
  auto image = LoadImageFromScreen();
  ExportImage(image, "/tmp/ui_screenshot.png");
  UnloadImage(image);
}
void Surface::present() { capture_if_requested(); EndDrawing(); frame_open=false; }
void Surface::end(float scale) { finish_content(scale); present(); }
bool Surface::has_render_target() const { return target.id != 0; }
bool Surface::has_capture_frame() const {return frame_target.id != 0;}
void Surface::release_render_target() {
  if(frame_open)throw std::runtime_error("render target release during a frame");
  if(target.id)UnloadRenderTexture(target);
  target={};frame_target={};
}
void Surface::burn_in(rust::Str vertex, rust::Str fragment) {
  if (shader.id) return;
  shader = LoadShaderFromMemory(std::string(vertex).c_str(), std::string(fragment).c_str());
  if (!shader.id) throw std::runtime_error("burn-in shader failed");
}
static rust::Vec<uint8_t> read_texture_pixels(::Texture texture) {
  rlDrawRenderBatchActive();
  auto image = LoadImageFromTexture(texture);
  if (!image.data) throw std::runtime_error("recording texture readback failed");
  struct ImageGuard { ::Image value; ~ImageGuard() { UnloadImage(value); } } guard{image};
  if (image.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 || image.width <= 0 || image.height <= 0)
    throw std::runtime_error("recording image is not RGBA");
  auto count=uint64_t(image.width)*uint64_t(image.height)*4;
  rust::Vec<uint8_t> bytes;
  bytes.reserve(count);
  const auto *pixels=static_cast<const uint8_t *>(image.data);
  for (uint64_t i=0; i<count; ++i) bytes.push_back(pixels[i]);
  return bytes;
}
rust::Vec<uint8_t> Surface::capture_pixels() const {
  if (!target.id) throw std::runtime_error("capture render target missing");
  return read_texture_pixels(target.texture);
}
rust::Vec<uint8_t> Surface::capture_frame_pixels() const {
  if (!frame_target.id) throw std::runtime_error("recording frame target missing");
  return read_texture_pixels(frame_target.texture);
}
void Surface::set_title(rust::Str title) { SetWindowTitle(std::string(title).c_str()); }
int32_t Surface::fps() const { return GetFPS(); }
void Surface::draw_fps(int32_t x, int32_t y) { DrawFPS(x,y); }
int32_t Surface::key_pressed() const { return GetKeyPressed(); }
int32_t Surface::char_pressed() const { return GetCharPressed(); }
bool Surface::key_down(int32_t key) const { return IsKeyDown(key); }
bool Surface::key_started(int32_t key) const { return IsKeyPressed(key); }
void Surface::exit_key(int32_t key) { SetExitKey(key); }
bool Surface::mouse_pressed(int32_t button) const { return IsMouseButtonPressed(button); }
Point Surface::mouse_position() const { auto position=GetMousePosition();return {position.x,position.y}; }

void Surface::screenshot(rust::Str path) const {
  rlDrawRenderBatchActive();
  auto image =
      target.id ? LoadImageFromTexture(target.texture) : LoadImageFromScreen();
  if (target.id)
    ImageFlipVertical(&image);
  bool saved = ExportImage(image, std::string(path).c_str());
  UnloadImage(image);
  if (!saved)
    throw std::runtime_error("screenshot export failed");
}
void Surface::screen_screenshot(rust::Str path) const {
  rlDrawRenderBatchActive();auto image=LoadImageFromScreen();bool saved=ExportImage(image,std::string(path).c_str());UnloadImage(image);if(!saved)throw std::runtime_error("screen export failed");
}
void Surface::rectangle_lines(int32_t x,int32_t y,int32_t width,int32_t height,uint32_t tint){DrawRectangleLines(x,y,width,height,color(tint));}
bool Surface::should_close() const { return WindowShouldClose(); }
void Surface::target_fps(int32_t fps) { SetTargetFPS(fps); }
float Surface::frame_time() const { return GetFrameTime(); }
double Surface::time() const { return GetTime(); }
Sample Surface::sample(int32_t slot) const {
  auto point = GetTouchPosition(slot);
  return {point.x, point.y, IsMouseButtonDown(slot)};
}
float Surface::wheel() const { return GetMouseWheelMove(); }
void poll_input() { PollInputEvents(); }
Sample sample_input(int32_t slot) {
  auto point = GetTouchPosition(slot);
  return {point.x, point.y, IsMouseButtonDown(slot)};
}
std::unique_ptr<Surface> create(int32_t width, int32_t height, rust::Str title,
                                uint32_t flags) {
  return std::make_unique<Surface>(width, height, title, flags);
}
std::unique_ptr<Surface> create_with_trace(int32_t width,int32_t height,rust::Str title,uint32_t flags,int32_t level) {return std::make_unique<Surface>(width,height,title,flags,level);}
std::unique_ptr<Surface> create_inheriting_flags(int32_t width,int32_t height,rust::Str title,int32_t level) {return std::make_unique<Surface>(width,height,title,0,level,false);}
void trace_level(int32_t level) {SetTraceLogLevel(level);}
Point monitor() {
  std::lock_guard<std::mutex> lock(window_mutex);
  if (window_owned)
    throw std::runtime_error("raylib window already owned");
  InitWindow(1, 1, "");
  Point point{float(GetMonitorWidth(0)), float(GetMonitorHeight(0))};
  CloseWindow();
  return point;
}
std::unique_ptr<Image> image(rust::Str path) {
  return std::make_unique<Image>(std::string(path).c_str());
}
std::unique_ptr<Image> image_encoded(rust::Str extension, rust::Slice<const uint8_t> bytes) {
  return std::make_unique<Image>(extension, bytes);
}
std::unique_ptr<Image> image_blank(int32_t width, int32_t height, uint32_t tint) {
  return std::make_unique<Image>(width,height,tint);
}
std::unique_ptr<Points3D> points3d(rust::Slice<const float> values) {return std::make_unique<Points3D>(values);}
void export_rgba(int32_t width, int32_t height, rust::Slice<const uint8_t> bytes, rust::Str path) {
  if (width <= 0 || height <= 0 || uint64_t(width) * uint64_t(height) * 4 != bytes.size()) throw std::runtime_error("RGBA export dimensions mismatch");
  ::Image image{const_cast<uint8_t *>(bytes.data()),width,height,1,PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
  if (!ExportImage(image, std::string(path).c_str())) throw std::runtime_error("RGBA export failed");
}
} // namespace startup_ui
