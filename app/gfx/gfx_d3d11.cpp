// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Direct3D 11 back end (Windows). Used for Intel graphics, whose older OpenGL drivers (ig75icd64) fault or hang on the first draw after a Remote
// Desktop reconnect, also in a context made after it (#783). Direct3D tells when the display or the driver went away (Present, device removed),
// and everything here can then be made again. gfx_gl.cpp asks d3d11Wanted() before the window is made; every other GPU stays on OpenGL.
// DECT2_GFX=gl or d3d11 in the environment picks one by hand (d3d11 also without a GPU: Windows' software renderer).
// d3d11.dll, dxgi.dll and d3dcompiler_47.dll are loaded at run time: without them OpenGL is used.
#include "gfx_d3d11.h"
#include "render_caps.h"
#include "tex_shrink.h"
#include "../platform/power.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <dxgi1_2.h>
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace gfx {
namespace {

template <class T> void drop(T*& p) { if (p) { p->Release(); p = nullptr; } }

const char* const kUiHlsl = R"HLSL(
cbuffer P : register(b0) { float4 map; };   // xy: scale, zw: offset
struct VI { float2 p : POSITION; float2 t : TEXCOORD0; float4 c : COLOR0; };
struct PI { float4 p : SV_POSITION; float4 c : COLOR0; float2 t : TEXCOORD0; };
SamplerState s0 : register(s0);
Texture2D t0 : register(t0);
PI vs(VI i) { PI o; o.p = float4(i.p * map.xy + map.zw, 0, 1); o.c = i.c; o.t = i.t; return o; }
float4 ps(PI i) : SV_Target { return i.c * t0.Sample(s0, i.t); }
)HLSL";

// NV12 -> RGB, the same maths as the OpenGL and Metal versions (limited/full range, BT.601/709, optional comb removal for interlaced pictures)
const char* const kYuvHlsl = R"HLSL(
cbuffer P : register(b0) { float4 prm; };   // x: BT.709, y: full range, z: deinterlace, w: picture height
Texture2D<float> Y : register(t0);
Texture2D<float2> UV : register(t1);
float4 vs(uint id : SV_VertexID) : SV_POSITION { float2 p = float2((id << 1) & 2, id & 2); return float4(p * 2.0 - 1.0, 0, 1); }
float4 ps(float4 pos : SV_POSITION) : SV_Target {
    int2 g = int2(pos.xy);
    int H = (int)prm.w;
    float y = Y.Load(int3(g, 0));
    if (prm.z > 0.5) {
        float ya = Y.Load(int3(g.x, max(g.y - 1, 0), 0));
        float yb = Y.Load(int3(g.x, min(g.y + 1, H - 1), 0));
        float comb = (y - ya) * (y - yb);
        y = lerp(y, 0.5 * (ya + yb), clamp((comb - 0.0008) / 0.004, 0.0, 1.0));
    }
    float2 c = UV.Load(int3(g / 2, 0));
    if (prm.y < 0.5) { y = (y - 16.0 / 255.0) * (255.0 / 219.0); c = (c - 128.0 / 255.0) * (255.0 / 224.0); }
    else c -= 0.5;
    float3 rgb;
    if (prm.x > 0.5) rgb = float3(y + 1.5748 * c.y, y - 0.1873 * c.x - 0.4681 * c.y, y + 1.8556 * c.x);
    else rgb = float3(y + 1.402 * c.y, y - 0.344136 * c.x - 0.714136 * c.y, y + 1.772 * c.x);
    return float4(saturate(rgb), 1.0);
}
)HLSL";

struct Dx {
    ID3D11Device* dev = nullptr;
    ID3D11DeviceContext* ctx = nullptr;
    IDXGIFactory* factory = nullptr;
    ID3D11VertexShader *uiVs = nullptr, *yuvVs = nullptr;
    ID3D11PixelShader *uiPs = nullptr, *yuvPs = nullptr;
    ID3D11InputLayout* layout = nullptr;
    ID3D11Buffer *cb = nullptr, *vb = nullptr, *ib = nullptr;
    ID3D11BlendState* blend = nullptr;
    ID3D11RasterizerState *raster = nullptr, *rasterFull = nullptr;
    ID3D11DepthStencilState* depth = nullptr;
    ID3D11SamplerState* sampler = nullptr;
    UINT vbBytes = 0, ibBytes = 0;
    int maxTex = 8192;
    std::string name;
    bool software = false;
    bool lost = false;    // the device went away: nothing is drawn until recover() has made a new one
};
Dx g;
std::vector<IUnknown*> gBin;   // what this frame's draw data may still point at: released at the start of the next frame

void toBin(IUnknown* p) { if (p) gBin.push_back(p); }
void emptyBin() { for (IUnknown* p : gBin) p->Release(); gBin.clear(); }

// A failed call: true when it means the device is gone
bool deviceGone(HRESULT hr) {
    if (SUCCEEDED(hr)) return false;
    if (hr == DXGI_ERROR_DEVICE_REMOVED || hr == DXGI_ERROR_DEVICE_RESET || hr == DXGI_ERROR_DEVICE_HUNG || (g.dev && g.dev->GetDeviceRemovedReason() != S_OK)) {
        if (!g.lost) fprintf(stderr, "graphics: Direct3D lost the display (0x%08lx)\n", (unsigned long)hr);
        g.lost = true;
        return true;
    }
    return false;
}

using CreateDeviceFn = HRESULT(WINAPI*)(IDXGIAdapter*, D3D_DRIVER_TYPE, HMODULE, UINT, const D3D_FEATURE_LEVEL*, UINT, UINT, ID3D11Device**, D3D_FEATURE_LEVEL*, ID3D11DeviceContext**);
using CreateFactoryFn = HRESULT(WINAPI*)(REFIID, void**);
using CompileFn = HRESULT(WINAPI*)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO*, ID3DInclude*, LPCSTR, LPCSTR, UINT, UINT, ID3DBlob**, ID3DBlob**);

template <class F> F entry(const wchar_t* dll, const char* fn) {
    HMODULE m = LoadLibraryExW(dll, nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
    return m ? (F)(void*)GetProcAddress(m, fn) : nullptr;
}

ID3DBlob* compile(const char* src, const char* fn, const char* target) {
    static const CompileFn f = entry<CompileFn>(L"d3dcompiler_47.dll", "D3DCompile");
    if (!f) return nullptr;
    ID3DBlob *code = nullptr, *err = nullptr;
    const HRESULT hr = f(src, std::strlen(src), nullptr, nullptr, nullptr, fn, target, 0, 0, &code, &err);
    if (FAILED(hr)) fprintf(stderr, "graphics: Direct3D shader %s: %s\n", fn, err ? (const char*)err->GetBufferPointer() : "not compiled");
    drop(err);
    return code;
}

void dropDevice() {
    drop(g.uiVs); drop(g.yuvVs); drop(g.uiPs); drop(g.yuvPs); drop(g.layout); drop(g.cb); drop(g.vb); drop(g.ib); drop(g.blend); drop(g.raster); drop(g.rasterFull);
    drop(g.depth); drop(g.sampler); drop(g.factory);
    if (g.ctx) { g.ctx->ClearState(); g.ctx->Flush(); }
    drop(g.ctx); drop(g.dev);
    g.vbBytes = g.ibBytes = 0;
}

bool makeDevice(bool software) {
    static const CreateDeviceFn create = entry<CreateDeviceFn>(L"d3d11.dll", "D3D11CreateDevice");
    if (!create) return false;
    const D3D_FEATURE_LEVEL want[] = {D3D_FEATURE_LEVEL_11_0, D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0};
    D3D_FEATURE_LEVEL got{};
    if (FAILED(create(nullptr, software ? D3D_DRIVER_TYPE_WARP : D3D_DRIVER_TYPE_HARDWARE, nullptr, D3D11_CREATE_DEVICE_SINGLETHREADED, want, 3, D3D11_SDK_VERSION, &g.dev, &got, &g.ctx))) return false;
    g.software = software;
    g.maxTex = got >= D3D_FEATURE_LEVEL_11_0 ? 16384 : 8192;
    if (const char* e = getenv("DECT2_MAX_TEXTURE")) { const int m = atoi(e); if (m >= 256 && m < g.maxTex) g.maxTex = m; }   // as in gfx_gl.cpp (#284)
    IDXGIDevice1* dd = nullptr;
    IDXGIAdapter* ad = nullptr;
    if (SUCCEEDED(g.dev->QueryInterface(__uuidof(IDXGIDevice1), (void**)&dd))) {
        dd->SetMaximumFrameLatency(1);
        if (SUCCEEDED(dd->GetAdapter(&ad))) {
            DXGI_ADAPTER_DESC d{};
            char n[300] = "";
            if (SUCCEEDED(ad->GetDesc(&d))) WideCharToMultiByte(CP_UTF8, 0, d.Description, -1, n, sizeof n, nullptr, nullptr);
            g.name = n;
            ad->GetParent(__uuidof(IDXGIFactory), (void**)&g.factory);
        }
    }
    drop(ad); drop(dd);

    ID3DBlob *v = compile(kUiHlsl, "vs", "vs_4_0"), *p = compile(kUiHlsl, "ps", "ps_4_0"), *yv = compile(kYuvHlsl, "vs", "vs_4_0"), *yp = compile(kYuvHlsl, "ps", "ps_4_0");
    bool ok = g.factory && v && p && yv && yp;
    if (ok) {
        const D3D11_INPUT_ELEMENT_DESC il[] = {
            {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT, 0, (UINT)offsetof(ImDrawVert, pos), D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, (UINT)offsetof(ImDrawVert, uv), D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"COLOR", 0, DXGI_FORMAT_R8G8B8A8_UNORM, 0, (UINT)offsetof(ImDrawVert, col), D3D11_INPUT_PER_VERTEX_DATA, 0}};
        ok = SUCCEEDED(g.dev->CreateVertexShader(v->GetBufferPointer(), v->GetBufferSize(), nullptr, &g.uiVs)) &&
             SUCCEEDED(g.dev->CreatePixelShader(p->GetBufferPointer(), p->GetBufferSize(), nullptr, &g.uiPs)) &&
             SUCCEEDED(g.dev->CreateVertexShader(yv->GetBufferPointer(), yv->GetBufferSize(), nullptr, &g.yuvVs)) &&
             SUCCEEDED(g.dev->CreatePixelShader(yp->GetBufferPointer(), yp->GetBufferSize(), nullptr, &g.yuvPs)) &&
             SUCCEEDED(g.dev->CreateInputLayout(il, 3, v->GetBufferPointer(), v->GetBufferSize(), &g.layout));
    }
    drop(v); drop(p); drop(yv); drop(yp);
    if (ok) {
        D3D11_BUFFER_DESC b{};
        b.ByteWidth = 16; b.Usage = D3D11_USAGE_DEFAULT; b.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        D3D11_BLEND_DESC bl{};
        bl.RenderTarget[0] = {TRUE, D3D11_BLEND_SRC_ALPHA, D3D11_BLEND_INV_SRC_ALPHA, D3D11_BLEND_OP_ADD, D3D11_BLEND_ONE, D3D11_BLEND_INV_SRC_ALPHA, D3D11_BLEND_OP_ADD, D3D11_COLOR_WRITE_ENABLE_ALL};
        D3D11_RASTERIZER_DESC r{};
        r.FillMode = D3D11_FILL_SOLID; r.CullMode = D3D11_CULL_NONE; r.DepthClipEnable = TRUE; r.ScissorEnable = TRUE;
        D3D11_RASTERIZER_DESC rf = r;
        rf.ScissorEnable = FALSE;
        D3D11_DEPTH_STENCIL_DESC ds{};   // no depth, no stencil
        ds.DepthFunc = D3D11_COMPARISON_ALWAYS;
        ds.FrontFace = ds.BackFace = {D3D11_STENCIL_OP_KEEP, D3D11_STENCIL_OP_KEEP, D3D11_STENCIL_OP_KEEP, D3D11_COMPARISON_ALWAYS};
        D3D11_SAMPLER_DESC s{};
        s.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        s.AddressU = s.AddressV = s.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        s.ComparisonFunc = D3D11_COMPARISON_ALWAYS;
        s.MaxLOD = D3D11_FLOAT32_MAX;
        ok = SUCCEEDED(g.dev->CreateBuffer(&b, nullptr, &g.cb)) && SUCCEEDED(g.dev->CreateBlendState(&bl, &g.blend)) && SUCCEEDED(g.dev->CreateRasterizerState(&r, &g.raster)) &&
             SUCCEEDED(g.dev->CreateRasterizerState(&rf, &g.rasterFull)) && SUCCEEDED(g.dev->CreateDepthStencilState(&ds, &g.depth)) && SUCCEEDED(g.dev->CreateSamplerState(&s, &g.sampler));
    }
    if (!ok) { dropDevice(); return false; }
    g.lost = false;
    return true;
}

// ---- pictures ------------------------------------------------------------------------------------------------------------------------

ID3D11ShaderResourceView* makeTexture(DXGI_FORMAT f, int w, int h, const void* px, int rowBytes, bool target = false) {
    if (!g.dev || g.lost || w <= 0 || h <= 0) return nullptr;
    D3D11_TEXTURE2D_DESC d{};
    d.Width = (UINT)w; d.Height = (UINT)h; d.MipLevels = d.ArraySize = 1; d.Format = f; d.SampleDesc.Count = 1;
    d.Usage = D3D11_USAGE_DEFAULT; d.BindFlags = D3D11_BIND_SHADER_RESOURCE | (target ? D3D11_BIND_RENDER_TARGET : 0);
    const D3D11_SUBRESOURCE_DATA init{px, (UINT)rowBytes, 0};
    ID3D11Texture2D* t = nullptr;
    ID3D11ShaderResourceView* v = nullptr;
    const HRESULT hr = g.dev->CreateTexture2D(&d, px ? &init : nullptr, &t);
    if (FAILED(hr)) { if (!deviceGone(hr)) fprintf(stderr, "graphics: no %dx%d texture (0x%08lx)\n", w, h, (unsigned long)hr); return nullptr; }
    deviceGone(g.dev->CreateShaderResourceView(t, nullptr, &v));
    drop(t);
    return v;
}

void upload(ID3D11ShaderResourceView* v, int x, int y, int w, int h, const void* px, int rowBytes) {
    if (!v || g.lost || w <= 0 || h <= 0) return;
    ID3D11Resource* r = nullptr;
    v->GetResource(&r);
    const D3D11_BOX box{(UINT)x, (UINT)y, 0, (UINT)(x + w), (UINT)(y + h), 1};
    g.ctx->UpdateSubresource(r, 0, &box, px, (UINT)rowBytes, 0);
    drop(r);
}

struct DxImage;
struct DxVideo;
struct DxSurface;
std::vector<DxImage*> gImages;   // every live one, to make them again on a new device
std::vector<DxVideo*> gVideos;
std::vector<DxSurface*> gSurfaces;
template <class T> void forget(std::vector<T*>& v, T* p) { v.erase(std::find(v.begin(), v.end(), p)); }

struct DxImage : Image {
    ID3D11ShaderResourceView* tex = nullptr;
    int lw, lh, pw, ph;          // the size asked for and the size of the texture (tex_shrink.h)
    std::vector<uint32_t> tmp;
    std::vector<uint32_t> keep;  // the picture: a lost device cannot be read back
    DxImage(int w, int h, uint32_t fill) : lw(w), lh(h), pw(texshrink::side(w, g.maxTex)), ph(texshrink::side(h, g.maxTex)), keep((size_t)pw * ph, fill) {
        if (pw != lw || ph != lh) fprintf(stderr, "graphics: a %dx%d picture is larger than this GPU's %d pixel limit, kept at %dx%d\n", lw, lh, g.maxTex, pw, ph);
        remake();
        gImages.push_back(this);
    }
    ~DxImage() override { forget(gImages, this); toBin(tex); }
    void remake() { drop(tex); tex = makeTexture(DXGI_FORMAT_R8G8B8A8_UNORM, pw, ph, keep.data(), pw * 4); }
    ImTextureID texture() const override { return (ImTextureID)(intptr_t)tex; }
    void update(int x, int y, int w, int h, const uint32_t* rgba) override {
        pictureChanged();
        int X0 = x, X1 = x + w, Y0 = y, Y1 = y + h;
        if (pw != lw || ph != lh) {
            if (!texshrink::shrink(rgba, x, y, w, h, lw, lh, pw, ph, tmp, X0, X1, Y0, Y1)) return;
            rgba = tmp.data();
        }
        if (X0 < 0 || Y0 < 0 || X1 > pw || Y1 > ph || X1 <= X0 || Y1 <= Y0) return;
        for (int r = Y0; r < Y1; r++) std::memcpy(&keep[(size_t)r * pw + X0], rgba + (size_t)(r - Y0) * (X1 - X0), (size_t)(X1 - X0) * 4);
        upload(tex, X0, Y0, X1 - X0, Y1 - Y0, rgba, (X1 - X0) * 4);
    }
};

void setParams(float a, float b, float c, float d) {
    const float v[4] = {a, b, c, d};
    g.ctx->UpdateSubresource(g.cb, 0, nullptr, v, 0, 0);
}

struct DxVideo : Video {
    int w, h;
    ID3D11ShaderResourceView *out = nullptr, *yTex = nullptr, *uvTex = nullptr;
    ID3D11RenderTargetView* rt = nullptr;
    DxVideo(int w_, int h_) : w(w_), h(h_) { make(); gVideos.push_back(this); }
    ~DxVideo() override { forget(gVideos, this); toBin(out); drop(yTex); drop(uvTex); drop(rt); }
    void make() {
        out = makeTexture(DXGI_FORMAT_R8G8B8A8_UNORM, w, h, nullptr, 0, true);
        yTex = makeTexture(DXGI_FORMAT_R8_UNORM, w, h, nullptr, 0);
        uvTex = makeTexture(DXGI_FORMAT_R8G8_UNORM, w / 2, h / 2, nullptr, 0);
        if (!out) return;
        ID3D11Resource* r = nullptr;
        out->GetResource(&r);
        deviceGone(g.dev->CreateRenderTargetView(r, nullptr, &rt));
        drop(r);
        const float black[4] = {0, 0, 0, 1};
        if (rt) g.ctx->ClearRenderTargetView(rt, black);
    }
    void remake() { drop(out); drop(yTex); drop(uvTex); drop(rt); make(); }   // black until the next picture
    ImTextureID texture() const override { return (ImTextureID)(intptr_t)out; }
    void uploadRGBA(const uint8_t* rgba) override { pictureChanged(); upload(out, 0, 0, w, h, rgba, w * 4); }
    bool uploadNV12(const uint8_t* y, const uint8_t* uv, bool bt709, bool fullRange, bool deint) override {
        pictureChanged();
        if (g.lost) return true;   // this picture is skipped
        if (!rt || !yTex || !uvTex) return false;
        ID3D11ShaderResourceView* none[2] = {nullptr, nullptr};
        g.ctx->PSSetShaderResources(0, 2, none);   // the picture is not read while it is drawn into
        upload(yTex, 0, 0, w, h, y, w);
        upload(uvTex, 0, 0, w / 2, h / 2, uv, w);
        setParams(bt709 ? 1.f : 0.f, fullRange ? 1.f : 0.f, deint ? 1.f : 0.f, (float)h);
        const D3D11_VIEWPORT vp{0, 0, (float)w, (float)h, 0, 1};
        ID3D11ShaderResourceView* in[2] = {yTex, uvTex};
        g.ctx->OMSetRenderTargets(1, &rt, nullptr);
        g.ctx->RSSetViewports(1, &vp);
        g.ctx->RSSetState(g.rasterFull);
        g.ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        g.ctx->OMSetDepthStencilState(g.depth, 0);
        g.ctx->IASetInputLayout(nullptr);
        g.ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        g.ctx->VSSetShader(g.yuvVs, nullptr, 0);
        g.ctx->PSSetShader(g.yuvPs, nullptr, 0);
        g.ctx->PSSetConstantBuffers(0, 1, &g.cb);
        g.ctx->PSSetShaderResources(0, 2, in);
        g.ctx->Draw(3, 0);
        g.ctx->PSSetShaderResources(0, 2, none);
        ID3D11RenderTargetView* noRt = nullptr;
        g.ctx->OMSetRenderTargets(1, &noRt, nullptr);
        return true;
    }
};

// ---- ImGui's draw data ---------------------------------------------------------------------------------------------------------------

void updateTexture(ImTextureData* t) {
    if (t->Status == ImTextureStatus_WantCreate) {
        IM_ASSERT(t->Format == ImTextureFormat_RGBA32);
        ID3D11ShaderResourceView* v = makeTexture(DXGI_FORMAT_R8G8B8A8_UNORM, t->Width, t->Height, t->GetPixels(), t->GetPitch());
        if (!v) return;   // tried again with the next picture
        t->SetTexID((ImTextureID)(intptr_t)v);
        t->SetStatus(ImTextureStatus_OK);
    } else if (t->Status == ImTextureStatus_WantUpdates) {
        for (const ImTextureRect& r : t->Updates) upload((ID3D11ShaderResourceView*)(intptr_t)t->TexID, r.x, r.y, r.w, r.h, t->GetPixelsAt(r.x, r.y), t->GetPitch());
        t->SetStatus(ImTextureStatus_OK);
    } else if (t->Status == ImTextureStatus_WantDestroy && t->UnusedFrames > 0) {
        if (t->TexID != ImTextureID_Invalid) toBin((ID3D11ShaderResourceView*)(intptr_t)t->TexID);
        t->SetTexID(ImTextureID_Invalid);
        t->SetStatus(ImTextureStatus_Destroyed);
    }
}

bool room(ID3D11Buffer*& b, UINT& have, UINT need, UINT bind) {
    if (b && have >= need) return true;
    drop(b);
    D3D11_BUFFER_DESC d{};
    d.ByteWidth = have = need + need / 2 + 65536; d.Usage = D3D11_USAGE_DYNAMIC; d.BindFlags = bind; d.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    const HRESULT hr = g.dev->CreateBuffer(&d, nullptr, &b);
    if (FAILED(hr)) { have = 0; deviceGone(hr); return false; }
    return true;
}

void drawData(ImDrawData* dd) {
    if (dd->Textures) for (ImTextureData* t : *dd->Textures) if (t->Status != ImTextureStatus_OK) updateTexture(t);
    if (g.lost || dd->TotalIdxCount <= 0 || dd->DisplaySize.x <= 0 || dd->DisplaySize.y <= 0) return;
    if (!room(g.vb, g.vbBytes, (UINT)dd->TotalVtxCount * sizeof(ImDrawVert), D3D11_BIND_VERTEX_BUFFER) || !room(g.ib, g.ibBytes, (UINT)dd->TotalIdxCount * sizeof(ImDrawIdx), D3D11_BIND_INDEX_BUFFER)) return;
    D3D11_MAPPED_SUBRESOURCE mv{}, mi{};
    if (const HRESULT hr = g.ctx->Map(g.vb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv); FAILED(hr)) { deviceGone(hr); return; }
    if (const HRESULT hr = g.ctx->Map(g.ib, 0, D3D11_MAP_WRITE_DISCARD, 0, &mi); FAILED(hr)) { g.ctx->Unmap(g.vb, 0); deviceGone(hr); return; }
    auto* v = (ImDrawVert*)mv.pData;
    auto* x = (ImDrawIdx*)mi.pData;
    for (const ImDrawList* l : dd->CmdLists) {
        std::memcpy(v, l->VtxBuffer.Data, (size_t)l->VtxBuffer.Size * sizeof(ImDrawVert));
        std::memcpy(x, l->IdxBuffer.Data, (size_t)l->IdxBuffer.Size * sizeof(ImDrawIdx));
        v += l->VtxBuffer.Size; x += l->IdxBuffer.Size;
    }
    g.ctx->Unmap(g.vb, 0); g.ctx->Unmap(g.ib, 0);

    const float W = dd->DisplaySize.x * dd->FramebufferScale.x, H = dd->DisplaySize.y * dd->FramebufferScale.y;
    setParams(2 / dd->DisplaySize.x, -2 / dd->DisplaySize.y, -1 - dd->DisplayPos.x * 2 / dd->DisplaySize.x, 1 + dd->DisplayPos.y * 2 / dd->DisplaySize.y);
    const D3D11_VIEWPORT vp{0, 0, W, H, 0, 1};
    const UINT stride = sizeof(ImDrawVert), zero = 0;
    const float factor[4] = {0, 0, 0, 0};
    g.ctx->RSSetViewports(1, &vp);
    g.ctx->RSSetState(g.raster);
    g.ctx->OMSetBlendState(g.blend, factor, 0xffffffff);
    g.ctx->OMSetDepthStencilState(g.depth, 0);
    g.ctx->IASetInputLayout(g.layout);
    g.ctx->IASetVertexBuffers(0, 1, &g.vb, &stride, &zero);
    g.ctx->IASetIndexBuffer(g.ib, sizeof(ImDrawIdx) == 2 ? DXGI_FORMAT_R16_UINT : DXGI_FORMAT_R32_UINT, 0);
    g.ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    g.ctx->VSSetShader(g.uiVs, nullptr, 0);
    g.ctx->VSSetConstantBuffers(0, 1, &g.cb);
    g.ctx->PSSetShader(g.uiPs, nullptr, 0);
    g.ctx->PSSetSamplers(0, 1, &g.sampler);
    int vo = 0, io = 0;
    ID3D11ShaderResourceView* bound = nullptr;
    bool first = true;
    for (const ImDrawList* l : dd->CmdLists) {
        for (const ImDrawCmd& c : l->CmdBuffer) {
            if (c.UserCallback) { if (c.UserCallback != ImDrawCallback_ResetRenderState) c.UserCallback(l, &c); continue; }
            const float x0 = std::max(0.f, (c.ClipRect.x - dd->DisplayPos.x) * dd->FramebufferScale.x), y0 = std::max(0.f, (c.ClipRect.y - dd->DisplayPos.y) * dd->FramebufferScale.y);
            const float x1 = std::min(W, (c.ClipRect.z - dd->DisplayPos.x) * dd->FramebufferScale.x), y1 = std::min(H, (c.ClipRect.w - dd->DisplayPos.y) * dd->FramebufferScale.y);
            if (x1 <= x0 || y1 <= y0) continue;
            const D3D11_RECT sc{(LONG)x0, (LONG)y0, (LONG)x1, (LONG)y1};
            g.ctx->RSSetScissorRects(1, &sc);
            auto* t = (ID3D11ShaderResourceView*)(intptr_t)c.GetTexID();
            if (first || t != bound) { g.ctx->PSSetShaderResources(0, 1, &t); bound = t; first = false; }
            g.ctx->DrawIndexed(c.ElemCount, c.IdxOffset + (UINT)io, (INT)c.VtxOffset + vo);
        }
        vo += l->VtxBuffer.Size; io += l->IdxBuffer.Size;
    }
}

// ---- windows -------------------------------------------------------------------------------------------------------------------------

struct Chain {
    HWND hwnd = nullptr;
    IDXGISwapChain* sc = nullptr;
    ID3D11RenderTargetView* rt = nullptr;
    UINT w = 0, h = 0;
    void close() { drop(rt); drop(sc); w = h = 0; }
    bool open() {
        close();
        if (!g.dev || g.lost) return false;
        DXGI_SWAP_CHAIN_DESC d{};
        d.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        d.SampleDesc.Count = 1;
        d.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        d.OutputWindow = hwnd;
        d.Windowed = TRUE;
        d.BufferCount = 2;
        d.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
        HRESULT hr = g.factory->CreateSwapChain(g.dev, &d, &sc);
        if (FAILED(hr)) {   // before Windows 10
            d.BufferCount = 1; d.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;
            hr = g.factory->CreateSwapChain(g.dev, &d, &sc);
        }
        if (FAILED(hr)) { if (!deviceGone(hr)) fprintf(stderr, "graphics: Direct3D cannot draw in this window (0x%08lx)\n", (unsigned long)hr); return false; }
        g.factory->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER | DXGI_MWA_NO_WINDOW_CHANGES);
        return true;
    }
    bool begin(int fw, int fh, const float clear[4]) {
        if (g.lost || (!sc && !open())) return false;
        if (!rt || w != (UINT)fw || h != (UINT)fh) {
            drop(rt);
            ID3D11RenderTargetView* none = nullptr;
            g.ctx->OMSetRenderTargets(1, &none, nullptr);
            HRESULT hr = sc->ResizeBuffers(0, (UINT)fw, (UINT)fh, DXGI_FORMAT_UNKNOWN, 0);
            ID3D11Texture2D* back = nullptr;
            if (SUCCEEDED(hr)) hr = sc->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&back);
            if (SUCCEEDED(hr)) hr = g.dev->CreateRenderTargetView(back, nullptr, &rt);
            drop(back);
            if (FAILED(hr)) { deviceGone(hr); close(); return false; }
            w = (UINT)fw; h = (UINT)fh;
        }
        g.ctx->OMSetRenderTargets(1, &rt, nullptr);   // every frame: the flip model takes it off after Present
        g.ctx->ClearRenderTargetView(rt, clear);
        return true;
    }
    void end(bool wait) { const HRESULT hr = sc->Present(wait ? 1 : 0, 0); if (FAILED(hr) && !deviceGone(hr)) close(); }
};

struct DxSurface : Surface {
    Chain c;
    explicit DxSurface(HWND h) { c.hwnd = h; c.open(); gSurfaces.push_back(this); }
    ~DxSurface() override { forget(gSurfaces, this); c.close(); }
    void present(ImDrawData* dd, int fbW, int fbH) override {
        static const float black[4] = {0, 0, 0, 1};
        if (fbW <= 0 || fbH <= 0 || ::power::sessionAway() || ::power::displayMoved() || !c.begin(fbW, fbH, black)) return;
        drawData(dd);
        c.end(false);   // the main window already waits for the display
    }
};

struct DxBackend : Backend {
    Chain c;
    int fbW = 0, fbH = 0;
    float clear[4] = {0, 0, 0, 1};
    std::string version;
    double nextTry = 0;
    int tries = 0;
    explicit DxBackend(HWND h) { c.hwnd = h; }
    Image* createImage(int w, int h, uint32_t fill) override { return new DxImage(w, h, fill); }
    Video* createVideo(int w, int h) override { return new DxVideo(w, h); }
    int maxImageSize() const override { return g.maxTex; }
    void newFrame(int w, int h, const float col[4]) override { fbW = w; fbH = h; std::memcpy(clear, col, sizeof clear); emptyBin(); }
    void endFrame(ImDrawData* dd, const char* shotPath) override {
        if ((!shotPath && ::power::sessionAway()) || ::power::displayMoved() || fbW <= 0 || fbH <= 0 || !c.begin(fbW, fbH, clear)) return;
        drawData(dd);
        if (shotPath) shot(shotPath);
        c.end(!rcaps::noVsync());
        rcaps::frameDone(glfwGetTime() - rcaps::frameStart());
    }
    void shot(const char* path) {
        ID3D11Texture2D *back = nullptr, *copy = nullptr;
        if (FAILED(c.sc->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&back))) return;
        D3D11_TEXTURE2D_DESC d{};
        back->GetDesc(&d);
        d.Usage = D3D11_USAGE_STAGING; d.BindFlags = 0; d.MiscFlags = 0; d.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        D3D11_MAPPED_SUBRESOURCE m{};
        if (SUCCEEDED(g.dev->CreateTexture2D(&d, nullptr, &copy))) {
            g.ctx->CopyResource(copy, back);
            if (SUCCEEDED(g.ctx->Map(copy, 0, D3D11_MAP_READ, 0, &m))) {
                std::vector<uint8_t> px((size_t)d.Width * d.Height * 4);
                for (UINT y = 0; y < d.Height; y++) std::memcpy(&px[(size_t)y * d.Width * 4], (const uint8_t*)m.pData + (size_t)y * m.RowPitch, (size_t)d.Width * 4);
                g.ctx->Unmap(copy, 0);
                for (size_t i = 3; i < px.size(); i += 4) px[i] = 255;
                writePng(path, px.data(), (int)d.Width, (int)d.Height);
            }
        }
        drop(copy); drop(back);
    }
    void skipFrame() override { if (!g.lost && !::power::sessionAway()) g.ctx->Flush(); }
    Surface* createSurface(GLFWwindow* w) override { return new DxSurface(glfwGetWin32Window(w)); }
    const char* glText(unsigned id) const override { return id == 0x1F01 ? g.name.c_str() : id == 0x1F02 ? "Direct3D 11" : id == 0x1F00 ? "Direct3D" : nullptr; }
    void recover() override {
        static const char* test = getenv("DECT2_GL_REMAKE");   // dev: act as if the device was lost at this frame (tools/release/win_start_check.sh)
        static int frame = 0;
        if (test && ++frame == std::max(2, atoi(test))) g.lost = true;
        if (::power::displayMoved() && !g.lost && !tries) {   // a reconnect: usually the device lives on
            ::power::displaySettled();
            if (g.dev->GetDeviceRemovedReason() == S_OK) { c.close(); for (DxSurface* s : gSurfaces) s->c.close(); pictureChanged(); fprintf(stderr, "graphics: the display changed (Remote Desktop); Direct3D goes on\n"); return; }
            g.lost = true;
        }
        if (!g.lost) return;
        if (tries && glfwGetTime() < nextTry) return;
        ::power::displaySettled();   // first: a further change during this is seen on the next frame
        emptyBin();
        c.close();
        for (DxSurface* s : gSurfaces) s->c.close();
        for (ImTextureData* t : ImGui::GetPlatformIO().Textures)   // ImGui sends its fonts again
            if (t->TexID != ImTextureID_Invalid) { ((ID3D11ShaderResourceView*)(intptr_t)t->TexID)->Release(); t->SetTexID(ImTextureID_Invalid); t->SetStatus(ImTextureStatus_Destroyed); }
        dropDevice();
        tries++;
        // the GPU first; when it does not come back, Windows' software renderer, which always does
        if (!makeDevice(g.software) && (tries < 6 || !makeDevice(true))) {
            fprintf(stderr, "graphics: no Direct3D device yet, try %d; trying again\n", tries);
            nextTry = glfwGetTime() + 0.5;
            ::power::displayUnsettled();   // nothing is drawn meanwhile, the receivers go on
            return;
        }
        for (DxImage* i : gImages) i->remake();
        for (DxVideo* v : gVideos) v->remake();
        pictureChanged();
        fprintf(stderr, "graphics: new Direct3D device (%s), try %d, %d pictures sent again\n", g.name.c_str(), tries, (int)gImages.size());
        tries = 0;
    }
    void shutdown() override {
        for (ImTextureData* t : ImGui::GetPlatformIO().Textures)
            if (t->RefCount == 1 && t->TexID != ImTextureID_Invalid) { ((ID3D11ShaderResourceView*)(intptr_t)t->TexID)->Release(); t->SetTexID(ImTextureID_Invalid); t->SetStatus(ImTextureStatus_Destroyed); }
        ImGui::GetIO().BackendFlags &= ~(ImGuiBackendFlags_RendererHasVtxOffset | ImGuiBackendFlags_RendererHasTextures);
        ImGui::GetIO().BackendRendererName = nullptr;
        emptyBin();
        c.close();
        g.lost = true;   // pictures deleted after this touch nothing
    }
};

// The first display adapter is Intel's
bool intelFirst() {
    const auto make = entry<CreateFactoryFn>(L"dxgi.dll", "CreateDXGIFactory");
    IDXGIFactory* f = nullptr;
    IDXGIAdapter* a = nullptr;
    DXGI_ADAPTER_DESC d{};
    if (make && SUCCEEDED(make(__uuidof(IDXGIFactory), (void**)&f)) && SUCCEEDED(f->EnumAdapters(0, &a))) a->GetDesc(&d);
    drop(a); drop(f);
    return d.VendorId == 0x8086;
}

// a swap chain on a hidden window: a computer where that fails stays on OpenGL
bool canPresent() {
    HWND h = CreateWindowExW(WS_EX_TOOLWINDOW, L"STATIC", L"", WS_POPUP, 0, 0, 16, 16, nullptr, nullptr, GetModuleHandleW(nullptr), nullptr);
    if (!h) return false;
    Chain c;
    c.hwnd = h;
    const float black[4] = {0, 0, 0, 1};
    const bool ok = c.begin(16, 16, black);
    c.close();
    g.ctx->ClearState(); g.ctx->Flush();   // a flip-model chain lets go of its window only then
    DestroyWindow(h);
    return ok;
}

}   // namespace

bool d3d11Wanted() {
    static const bool on = [] {
        const char* e = getenv("DECT2_GFX");
        const bool asked = e && !std::strcmp(e, "d3d11");
        if (!asked && ((e && !std::strcmp(e, "gl")) || !intelFirst())) return false;
        if ((makeDevice(false) || (asked && makeDevice(true))) && canPresent()) return true;
        fprintf(stderr, "graphics: no Direct3D 11, OpenGL is used\n");
        dropDevice();
        return false;
    }();
    return on;
}

Backend* createD3d11(GLFWwindow* window) {
    auto* b = new DxBackend(glfwGetWin32Window(window));
    if (!b->c.open()) { delete b; return nullptr; }
    rcaps::detect(g.name.c_str());
    fprintf(stderr, "graphics: Direct3D 11, %s\n", g.name.c_str());
    ImGuiIO& io = ImGui::GetIO();
    io.BackendRendererName = "onair_d3d11";
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset | ImGuiBackendFlags_RendererHasTextures;
    ImGuiPlatformIO& p = ImGui::GetPlatformIO();
    p.Renderer_TextureMaxWidth = p.Renderer_TextureMaxHeight = g.maxTex;
    return b;
}

}   // namespace gfx
