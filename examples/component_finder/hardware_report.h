#pragma once
// Local capability inventory only. Adapter discovery is not proof of CUDA,
// OpenCL or Open3D compute support, and advertised memory is not free VRAM.
// No network traffic, driver installation, compute context, or benchmarking.
#include <ostream>
#include <cstdint>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <dxgi.h>
#include <memory>
#include <string>
#endif
namespace component_finder::scan {
inline void reportHardware(std::ostream &out){
  const auto threads=std::thread::hardware_concurrency();
  out<<"Logical CPU concurrency hint: "<<threads<<(threads?"":" (unknown)")<<"\n";
#ifdef _WIN32
  constexpr uint64_t mib=1024ull*1024;
  MEMORYSTATUSEX memory{};memory.dwLength=sizeof(memory);
  if(GlobalMemoryStatusEx(&memory))out<<"System memory MiB total/available: "<<memory.ullTotalPhys/mib<<"/"<<memory.ullAvailPhys/mib<<"\n";
  const auto release=[](auto *p){if(p)p->Release();};
  IDXGIFactory1 *raw=nullptr;
  if(SUCCEEDED(CreateDXGIFactory1(__uuidof(IDXGIFactory1),reinterpret_cast<void**>(&raw)))){
    std::unique_ptr<IDXGIFactory1,decltype(release)> factory(raw,release);
    unsigned found=0;
    for(UINT i=0;i<32;++i){
      IDXGIAdapter1 *device=nullptr;
      const HRESULT hr=factory->EnumAdapters1(i,&device);
      if(hr==DXGI_ERROR_NOT_FOUND)break;
      if(FAILED(hr))break;
      std::unique_ptr<IDXGIAdapter1,decltype(release)> adapter(device,release);
      DXGI_ADAPTER_DESC1 d{};
      if(FAILED(adapter->GetDesc1(&d)))continue;
      ++found;
      char name[512]{};
      const int n=WideCharToMultiByte(CP_UTF8,0,d.Description,-1,name,int(sizeof(name)),nullptr,nullptr);
      out<<"DXGI adapter "<<i<<": "<<(n?name:"(name unavailable)")<<(d.Flags&DXGI_ADAPTER_FLAG_SOFTWARE?" (software)":" (hardware)")
         <<" | dedicated MiB "<<uint64_t(d.DedicatedVideoMemory)/mib
         <<" | shared MiB "<<uint64_t(d.SharedSystemMemory)/mib<<"\n";
    }
    if(!found)out<<"No display adapters reported.\n";
  }else out<<"DXGI inventory unavailable.\n";
#else
  out<<"GPU inventory is currently available on Windows only.\n";
#endif
  out<<"Scan registration backend: CPU. GPU reconstruction is not integrated.\n";
}
} // namespace component_finder::scan
