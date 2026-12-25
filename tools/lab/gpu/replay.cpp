// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#include <d3d11.h>
#include <wrl/client.h>
#include <iostream>
#include <fstream>
#include <array>
#include <vector>
#include <cmath>
#include <bit>
using Microsoft::WRL::ComPtr;
#define OK(call)                                                                                             \
    do {                                                                                                     \
        HRESULT hr = (call);                                                                                 \
        if (FAILED(hr)) {                                                                                    \
            std::cerr << "D3D failed at " << __LINE__ << " " << std::hex << hr << std::endl;                 \
            return 1;                                                                                        \
        }                                                                                                    \
    } while (0)
int main(int argc, char **argv) {
    if (argc != 2)
        return 2;
    const std::string mode(argv[1]);
    if (mode != "warp" && mode != "hardware")
        return 2;

    ComPtr<ID3D11Device> d;
    ComPtr<ID3D11DeviceContext> c;
    OK(D3D11CreateDevice(nullptr, mode == "warp" ? D3D_DRIVER_TYPE_WARP : D3D_DRIVER_TYPE_HARDWARE, nullptr,
                         0, nullptr, 0, D3D11_SDK_VERSION, &d, nullptr, &c));
    ComPtr<IDXGIDevice> dxgi;
    ComPtr<IDXGIAdapter> adapter;
    DXGI_ADAPTER_DESC desc{};
    OK(d.As(&dxgi));
    OK(dxgi->GetAdapter(&adapter));
    OK(adapter->GetDesc(&desc));
    std::wcerr << L"Device " << desc.Description << std::endl;
    D3D11_BUFFER_DESC b{};
    b.ByteWidth = 8192;
    b.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    b.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
    ComPtr<ID3D11Buffer> in, out, read;
    OK(d->CreateBuffer(&b, nullptr, &in));
    b.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
    OK(d->CreateBuffer(&b, nullptr, &out));
    b.BindFlags = 0;
    b.MiscFlags = 0;
    b.Usage = D3D11_USAGE_STAGING;
    b.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    OK(d->CreateBuffer(&b, nullptr, &read));
    ComPtr<ID3D11ShaderResourceView> t;
    D3D11_SHADER_RESOURCE_VIEW_DESC td{};
    td.Format = DXGI_FORMAT_R32_TYPELESS;
    td.ViewDimension = D3D11_SRV_DIMENSION_BUFFEREX;
    td.BufferEx.NumElements = 2048;
    td.BufferEx.Flags = D3D11_BUFFEREX_SRV_FLAG_RAW;
    OK(d->CreateShaderResourceView(in.Get(), &td, &t));
    ComPtr<ID3D11UnorderedAccessView> u;
    D3D11_UNORDERED_ACCESS_VIEW_DESC ud{};
    ud.Format = DXGI_FORMAT_R32_TYPELESS;
    ud.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
    ud.Buffer.NumElements = 2048;
    ud.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
    OK(d->CreateUnorderedAccessView(out.Get(), &ud, &u));
    c->CSSetShaderResources(0, 1, t.GetAddressOf());
    c->CSSetUnorderedAccessViews(0, 1, u.GetAddressOf(), nullptr);
    int fail = 0;
    for (std::string name : {"soft", "cloth"}) {
        std::ifstream bin(name + ".bin", std::ios::binary), shader(name + ".cso", std::ios::binary);
        if (!bin || !shader) {
            std::cerr << "Missing inputs for " << name << std::endl;
            return 2;
        }
        std::vector<char> code((std::istreambuf_iterator<char>(shader)), {});
        ComPtr<ID3D11ComputeShader> cs;
        OK(d->CreateComputeShader(code.data(), code.size(), nullptr, &cs));
        c->CSSetShader(cs.Get(), nullptr, 0);
        std::array<unsigned, 2048> w{};
        std::array<unsigned, 512> state{};
        int index = 0, errors = 0, worst = 0;
        float peak = 0;
        int neg = 0;
        while (bin.read((char *)w.data(), 8192)) {
            if (!w[4] || w[4] > 32)
                return 2;
            if (w[5])
                state.fill(0);
            memcpy(w.data() + 512, state.data(), 2048);
            c->UpdateSubresource(in.Get(), 0, nullptr, w.data(), 0, 0);
            c->CopyResource(out.Get(), in.Get());
            c->Dispatch(1, 1, 1);
            c->CopyResource(read.Get(), out.Get());
            D3D11_MAPPED_SUBRESOURCE m{};
            OK(c->Map(read.Get(), 0, D3D11_MAP_READ, 0, &m));
            unsigned *src = (unsigned *)m.pData;
            memcpy(state.data(), src + 512, 2048);
            if (name == "cloth" && state[2] == 0xffffffff && w[1])
                neg++;
            for (unsigned i = 0; i < 12 * w[4]; ++i) {
                float a = std::bit_cast<float>(src[1024 + i]), b = std::bit_cast<float>(w[1536 + i]);
                float diff = fabsf(a - b);
                if (diff > peak) {
                    peak = diff;
                    worst = index;
                }
                if (!(diff < 0.0005f)) {
                    if (errors++ < 4)
                        std::cerr << name << " sample " << index << " word " << i << " GPU " << a << " CPU "
                                  << b << std::endl;
                }
            }
            c->Unmap(read.Get(), 0);
            index++;
        }
        std::cout << name << " dispatches " << index << " max absolute error " << peak << " at sample "
                  << worst << " mismatches " << errors << " signed carry events " << neg << std::endl;
        if (!bin.eof() || bin.gcount() != 0 || index != (name == "soft" ? 244 : 1184)) {
            std::cerr << "Incomplete fixture " << name << std::endl;
            return 2;
        }
        if (errors || (name == "cloth" && !neg))
            fail = 1;
    }
    return fail;
}
