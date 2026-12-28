// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#define NOMINMAX
#include <algorithm>
#include <bit>
#include <cmath>
#include <d3d11.h>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include <wrl/client.h>
using Microsoft::WRL::ComPtr;
using uint = unsigned;
#include "timing_layout.h"
#include "variants.h"

enum TimingPath { StepOnly, ReadOnly, Pair, PathCount };
using Words = std::vector<unsigned>;
void check(HRESULT hr) {
    if (FAILED(hr))
        throw std::runtime_error("D3D11 failure " + std::to_string(hr));
}
template <class T> void read(ID3D11DeviceContext *ctx, ID3D11Query *q, T &data) {
    HRESULT hr;
    while ((hr = ctx->GetData(q, &data, sizeof(data), 0)) == S_FALSE)
        Sleep(0);
    check(hr);
}
void binary(std::ifstream &f, Words &v) {
    if (!f.read(reinterpret_cast<char *>(v.data()), v.size() * 4))
        throw std::runtime_error("Incomplete fixture");
}
int main(int argc, char **argv) try {
    bool compare = argc == 2 && std::string(argv[1]) == "--compare-kernels";
    if (argc != 1 && !compare) throw std::runtime_error("Unknown benchmark option");
    ComPtr<ID3D11Device> d;
    ComPtr<ID3D11DeviceContext> c;
    check(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &d,
                            nullptr, &c));
    ComPtr<IDXGIDevice> dxgi;
    check(d.As(&dxgi));
    ComPtr<IDXGIAdapter> adapter;
    check(dxgi->GetAdapter(&adapter));
    DXGI_ADAPTER_DESC desc{};
    check(adapter->GetDesc(&desc));
    std::wcerr << desc.Description << std::endl;
    std::map<std::string, ComPtr<ID3D11ComputeShader>> shaders;
    std::wofstream adapterInfo(compare ? "kernels-device.txt" : "gpu-device.txt");
    adapterInfo.exceptions(std::ios::failbit | std::ios::badbit);
    adapterInfo << desc.Description << L" (" << desc.VendorId << L", " << desc.DeviceId << L")" << std::endl;
    std::vector<std::string> programs{"soft", "soft_read", "driven_read"};
    for (const auto* update : updates) programs.emplace_back(update);
    for (const auto& name : programs) {
        std::ifstream f(name + ".cso", std::ios::binary);
        std::vector<char> code((std::istreambuf_iterator<char>(f)), {});
        check(d->CreateComputeShader(code.data(), code.size(), nullptr, &shaders[name]));
    }
    ComPtr<ID3D11Query> start, finish, disjoint;
    D3D11_QUERY_DESC query{D3D11_QUERY_TIMESTAMP, 0};
    check(d->CreateQuery(&query, &start));
    check(d->CreateQuery(&query, &finish));
    query.Query = D3D11_QUERY_TIMESTAMP_DISJOINT;
    check(d->CreateQuery(&query, &disjoint));
    constexpr UINT inputs = TABLE_WORDS + FRAMES * SLOTS * AFFINE_FLOATS, outputs = maxGroups * GROUP_WORDS;
    ComPtr<ID3D11Buffer> in, out, staging;
    D3D11_BUFFER_DESC b{};
    b.ByteWidth = inputs * 4;
    b.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    b.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
    check(d->CreateBuffer(&b, nullptr, &in));
    b.ByteWidth = outputs * 4;
    b.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
    check(d->CreateBuffer(&b, nullptr, &out));
    b.MiscFlags = 0;
    b.BindFlags = 0;
    b.Usage = D3D11_USAGE_STAGING;
    b.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    check(d->CreateBuffer(&b, nullptr, &staging));
    D3D11_SHADER_RESOURCE_VIEW_DESC s{};
    s.Format = DXGI_FORMAT_R32_TYPELESS;
    s.ViewDimension = D3D11_SRV_DIMENSION_BUFFEREX;
    s.BufferEx.Flags = D3D11_BUFFEREX_SRV_FLAG_RAW;
    s.BufferEx.NumElements = inputs;
    ComPtr<ID3D11UnorderedAccessView> uav;
    D3D11_UNORDERED_ACCESS_VIEW_DESC u{};
    u.Format = DXGI_FORMAT_R32_TYPELESS;
    u.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
    u.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
    u.Buffer.NumElements = outputs;
    check(d->CreateUnorderedAccessView(out.Get(), &u, &uav));

    c->CSSetUnorderedAccessViews(0, 1, uav.GetAddressOf(), nullptr);
    const UINT zeros[4] = {};
    constexpr unsigned batch = GPU_BATCH;
    constexpr int warmBatches = 4, samples = RUNS * SAMPLES;
    std::cout << "bones,bodies,mode,run,sample,variant,step,read,pair\n";
    for (unsigned n : sizes) {
        for (unsigned bodies : instances) {
            unsigned groups = bodies * ((n+GROUP_BONES-1)/GROUP_BONES);
            if (compare && (n != referenceSize || bodies != 1)) continue;
            const auto prefix = std::to_string(std::min(n, GROUP_BONES)) + "-";
            std::ifstream manifest(prefix + "cases.txt");
            if (!manifest) throw std::runtime_error("Missing timing manifest");
            std::string mode, kernel;
            while (manifest >> mode >> kernel) {
                // Pick the Rust-selected update once. All driven variants share the previous read.
                ID3D11ComputeShader* program[][2] = {
                    {shaders.at(compare ? "driven" : "soft").Get(), shaders.at(compare ? "driven_read" : "soft_read").Get()},
                    {shaders.at(kernel).Get(), shaders.at("driven_read").Get()}
                };
                ComPtr<ID3D11ShaderResourceView> tables[2];
                unsigned width = AFFINE_FLOATS * std::min(n, GROUP_BONES);
                Words expected[2] = {Words(2 * width), Words(2 * width)};
                for (int k = 0; k < 2; ++k) {
                    Words input(inputs);
                    std::ifstream f(prefix + mode + (k || compare ? ".dat" : "-base.dat"), std::ios::binary);
                    binary(f,input);
                    binary(f,expected[k]);
                    D3D11_BUFFER_DESC def{};
                    in->GetDesc(&def);
                    D3D11_SUBRESOURCE_DATA content{input.data(),0,0};
                    ComPtr<ID3D11Buffer> table;
                    check(d->CreateBuffer(&def,&content,&table));
                    check(d->CreateShaderResourceView(table.Get(),&s,&tables[k]));
                }
                for (int round=-warmBatches;round<samples;round++) {
                    for (int j=0;j<2;j++) {
                        int k=(round+warmBatches+j)%2;
                        c->CSSetShaderResources(0,1,tables[k].GetAddressOf());
                        c->ClearUnorderedAccessViewUint(uav.Get(), zeros);
                        auto dispatch=[&](unsigned phase) {
                            c->CSSetShader(program[k][phase], nullptr, 0);
                            c->Dispatch(groups,1,1);
                        };
                        for (unsigned i=0;i<GPU_WARMUP;i++) dispatch(StepOnly);
                        double times[PathCount];
                        for (auto path : {StepOnly, ReadOnly, Pair}) {
                            c->Begin(disjoint.Get());
                            c->End(start.Get());
                            for (unsigned frame=0;frame<batch;frame++) {
                                if (path!=ReadOnly) dispatch(StepOnly);
                                if (path!=StepOnly) dispatch(ReadOnly);
                            }
                            c->End(finish.Get());
                            c->End(disjoint.Get());
                            D3D11_QUERY_DATA_TIMESTAMP_DISJOINT clock{};
                            UINT64 a,z;
                            read(c.Get(),disjoint.Get(),clock);
                            read(c.Get(),start.Get(),a);
                            read(c.Get(),finish.Get(),z);
                            if (clock.Disjoint||!clock.Frequency||z<=a)
                                throw std::runtime_error("Invalid timestamp");
                            times[path]=1e6*double(z-a)/clock.Frequency/batch;
                        }
                        if (round==samples-1) {
                            c->CopyResource(staging.Get(),out.Get());
                            D3D11_MAPPED_SUBRESOURCE map{};
                            check(c->Map(staging.Get(),0,D3D11_MAP_READ,0,&map));
                            auto v=static_cast<const unsigned*>(map.pData);
                            for (unsigned g=0;g<groups;g++) {
                                if (v[g*GROUP_WORDS+COUNTER]!=GPU_WARMUP+2*batch)
                                    throw std::runtime_error("Non-advancing group");
                                for (unsigned base : {CURRENT, PREVIOUS}) {
                                    unsigned offset = base == CURRENT ? 0 : width;
                                    for (unsigned i=0; i<width; ++i) {
                                        float actual = std::bit_cast<float>(v[g*GROUP_WORDS+base+i]);
                                        float cpu = std::bit_cast<float>(expected[k][offset+i]);
                                        if (!(std::abs(actual-cpu) < tolerance))
                                            throw std::runtime_error("CPU mismatch in " + mode + " at word " + std::to_string(i));
                                    }
                                }
                            }
                            c->Unmap(staging.Get(),0);
                        }
                        if (round>=0)
                            std::cout<<n<<","<<bodies<<","<<mode<<","<<round/SAMPLES<<","<<round%SAMPLES<<","<<k<<","
                                     <<times[StepOnly]<<","<<times[ReadOnly]<<","<<times[Pair]<<"\n";
                    }
                }
            }
        }
    }
} catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
