#pragma once
#include "locale.hpp"
#include <uowrum/progress.hpp>
#include <uowrum/project.hpp>
#include <array>
#include <bit>
#include <fstream>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winhttp.h>
#else
#include <sys/wait.h>
#include <csignal>
#include <unistd.h>
#endif

namespace desktop {
using namespace ur;
struct NetworkFile {
    const char* name;
    const char* url;
    uint64_t size;
    const char* sha256;
};
inline constexpr NetworkFile objectNetwork{"isnet-general-use.uwm",
    "https://github.com/anomalchik/UowRum/releases/download/models-v1/isnet-general-use.uwm",88094936,
    "185f335fbca9c24a0c26622eee00f741cfb4cbf75ce76eaec78e7a901d035528"};

inline std::string sha256(std::istream& in) {
    static constexpr std::array<uint32_t,64> k{
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    std::array<uint32_t,8> h{0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    auto block=[&](const unsigned char* p) {
        std::array<uint32_t,64> w;
        for (int i=0;i<16;++i) w[i]=uint32_t(p[4*i])<<24|uint32_t(p[4*i+1])<<16|uint32_t(p[4*i+2])<<8|p[4*i+3];
        for (int i=16;i<64;++i) w[i]=w[i-16]+w[i-7]+
            (std::rotr(w[i-15],7)^std::rotr(w[i-15],18)^(w[i-15]>>3))+(std::rotr(w[i-2],17)^std::rotr(w[i-2],19)^(w[i-2]>>10));
        auto [a,b,c,d,e,f,g,j]=h;
        for (int i=0;i<64;++i) {
            const auto t=j+(std::rotr(e,6)^std::rotr(e,11)^std::rotr(e,25))+((e&f)^(~e&g))+k[i]+w[i];
            const auto s=(std::rotr(a,2)^std::rotr(a,13)^std::rotr(a,22))+((a&b)^(a&c)^(b&c));
            j=g;g=f;f=e;e=d+t;d=c;c=b;b=a;a=t+s;
        }
        const uint32_t add[]{a,b,c,d,e,f,g,j};
        for (int i=0;i<8;++i) h[i]+=add[i];
    };
    std::vector<unsigned char> buffer(1<<20);
    uint64_t total=0;
    size_t n;
    do {
        in.read(reinterpret_cast<char*>(buffer.data()),std::streamsize(buffer.size()));
        n=size_t(in.gcount());total+=n;
        for (size_t i=0;i+64<=n;i+=64) block(&buffer[i]);
    } while (n==buffer.size());
    std::array<unsigned char,128> tail{};
    const size_t rest=n%64,length=rest<56?64:128;
    std::copy_n(&buffer[n-rest],rest,tail.begin());
    tail[rest]=0x80;
    for (int i=0;i<8;++i) tail[length-1-i]=uint8_t((total*8)>>(8*i));
    for (size_t i=0;i<length;i+=64) block(&tail[i]);
    std::string text;
    for (auto v:h) for (int i=28;i>=0;i-=4) text+="0123456789abcdef"[v>>i&15];
    return text;
}
inline fs::path networkPath(const NetworkFile& file) {
#ifdef _WIN32
    if (auto dir=_wgetenv(L"UOWRUM_MODELS")) return fs::path(dir)/file.name;
    if (auto home=_wgetenv(L"LOCALAPPDATA")) return fs::path(home)/"UowRum/models"/file.name;
#else
    if (auto dir=std::getenv("UOWRUM_MODELS")) return fs::path(dir)/file.name;
    if (auto home=std::getenv("XDG_DATA_HOME")) return fs::path(home)/"UowRum/models"/file.name;
    if (auto home=std::getenv("HOME")) return fs::path(home)/".local/share/UowRum/models"/file.name;
#endif
    return {};
}
inline bool installed(const NetworkFile& file) {
    std::error_code ec;
    return fs::file_size(networkPath(file),ec)==file.size && !ec;
}
inline void checkNetwork(const fs::path& path,const NetworkFile& file) {
    std::ifstream in(path,std::ios::binary);
    if (!in || fs::file_size(path)!=file.size || sha256(in)!=file.sha256) throw std::runtime_error(tr(S::err_model_check));
}
inline void download(const std::string& url,const fs::path& target,uint64_t size,const Progress& progress) {
#ifdef _WIN32
    struct Handle {
        HINTERNET value;
        ~Handle() {if (value) WinHttpCloseHandle(value);}
    };
    auto check=[](bool ok) {if (!ok) throw std::runtime_error(tr(S::err_download,"WinHTTP "+std::to_string(GetLastError())));};
    const auto address=pathFromUtf8(url).native();
    URL_COMPONENTS parts{};
    parts.dwStructSize=sizeof(parts);
    parts.dwHostNameLength=parts.dwUrlPathLength=DWORD(-1);
    check(WinHttpCrackUrl(address.c_str(),0,0,&parts));
    Handle session{WinHttpOpen(L"UowRum",WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,nullptr,nullptr,0)};
    check(session.value);
    Handle server{WinHttpConnect(session.value,std::wstring(parts.lpszHostName,parts.dwHostNameLength).c_str(),parts.nPort,0)};
    check(server.value);
    Handle request{WinHttpOpenRequest(server.value,L"GET",parts.lpszUrlPath,nullptr,nullptr,nullptr,
                                      parts.nScheme==INTERNET_SCHEME_HTTPS?WINHTTP_FLAG_SECURE:0)};
    check(request.value);
    check(WinHttpSendRequest(request.value,nullptr,0,nullptr,0,0,0) && WinHttpReceiveResponse(request.value,nullptr));
    DWORD status=0,length=sizeof(status);
    check(WinHttpQueryHeaders(request.value,WINHTTP_QUERY_STATUS_CODE|WINHTTP_QUERY_FLAG_NUMBER,nullptr,&status,&length,nullptr));
    if (status!=200) throw std::runtime_error(tr(S::err_download,"HTTP "+std::to_string(status)));
    std::ofstream out(target,std::ios::binary);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    std::vector<char> buffer(1<<18);
    uint64_t done=0;
    for (DWORD n=0;;) {
        check(WinHttpReadData(request.value,buffer.data(),DWORD(buffer.size()),&n));
        if (!n) break;
        done+=n;
        if (done>size) throw std::runtime_error(tr(S::err_model_check));
        out.write(buffer.data(),n);
        progress.count(done,size);
    }
#else
    const auto pid=fork();
    if (pid<0) throw std::runtime_error(tr(S::err_download,"fork"));
    if (!pid) {
        execlp("curl","curl","--silent","--fail","--location","--proto","=https","--max-filesize",std::to_string(size).c_str(),
               "--output",target.c_str(),url.c_str(),static_cast<char*>(nullptr));
        _exit(127);
    }
    int status=0;
    while (waitpid(pid,&status,WNOHANG)==0) {
        std::error_code ec;
        const auto done=fs::file_size(target,ec);
        try {progress.count(ec?0:done,size);} catch (...) {kill(pid,SIGTERM);waitpid(pid,&status,0);throw;}
        usleep(100000);
    }
    if (status) throw std::runtime_error(tr(S::err_download,"curl "+std::to_string(WEXITSTATUS(status))));
#endif
}
// Install from the network or from a local copy. Nothing unverified reaches the final name.
inline void installNetwork(const NetworkFile& file,const std::optional<fs::path>& source,Progress progress) {
    const auto target=networkPath(file);
    fs::create_directories(target.parent_path());
    struct Partial {
        fs::path path;
        ~Partial() {std::error_code ec;fs::remove(path,ec);}
    } temp{target.parent_path()/(std::string(file.name)+".tmp")};
    if (source) fs::copy_file(*source,temp.path,fs::copy_options::overwrite_existing);
    else download(file.url,temp.path,file.size,progress);
    checkNetwork(temp.path,file);
    progress(1);
    fs::rename(temp.path,target);
}
}
