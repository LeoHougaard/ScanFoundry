// SPDX-License-Identifier: AGPL-3.0-or-later
// INSPIRE 2 Forge's 640x512 Y16 mode via native Windows Media Foundation.
// The default probe never sends settings. --scan requests Full Field.
#include <windows.h>
#include <shlwapi.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl/client.h>
#include <io.h>
#include <fcntl.h>
#include <cstdio>
#include <string>
#include <stdexcept>
using Microsoft::WRL::ComPtr;
#include "control.h"
#include <memory>
#ifdef EMBEDDED
static bool cancelled();
static void deliver(const unsigned char*,DWORD);
#endif

void check(HRESULT hr) {
    if (FAILED(hr)) throw hr;
}

std::wstring attribute(IMFAttributes *attrs, REFGUID key) {
    WCHAR *s = nullptr;
    check(attrs->GetAllocatedString(key, &s, nullptr));
    std::wstring value(s);
    CoTaskMemFree(s);
    return value;
}

void camera(bool read, bool scan, bool info, UINT32 height, int laser, bool live) {
    ComPtr<IMFAttributes> attrs;
    check(MFCreateAttributes(&attrs, 1));
    check(attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID));
    IMFActivate **list = nullptr;
    UINT32 count = 0;
    check(MFEnumDeviceSources(attrs.Get(), &list, &count));
    ComPtr<IMFActivate> found;
    for (UINT32 i = 0; i < count; ++i) {
        auto name = attribute(list[i], MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME);
        auto path = attribute(list[i], MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK);
        if (name.find(L"INSPIRE2-REVO-DepthCam") == 0 && StrStrIW(path.c_str(), L"vid_2207&pid_110c")) {
            if (found) throw std::runtime_error("Connect only one INSPIRE 2.");
            found = list[i];
        }
        list[i]->Release();
    }
    CoTaskMemFree(list);
    if (!found) throw std::runtime_error("INSPIRE 2 USB depth camera not found.");
    ComPtr<IMFMediaSource> src;
    check(found->ActivateObject(IID_PPV_ARGS(&src)));
    ComPtr<IMFSourceReader> reader;
    check(MFCreateSourceReaderFromMediaSource(src.Get(), nullptr, &reader));
    constexpr DWORD stream = MF_SOURCE_READER_FIRST_VIDEO_STREAM;
    ComPtr<IMFMediaType> mode;
    for (DWORD i=0; ; ++i) {
        ComPtr<IMFMediaType> mt;
        HRESULT hr = reader->GetNativeMediaType(stream, i, &mt);
        if (hr == MF_E_NO_MORE_TYPES) break;
        check(hr);
        GUID subtype;
        UINT32 w,h,num,den;
        check(mt->GetGUID(MF_MT_SUBTYPE, &subtype));
        check(MFGetAttributeSize(mt.Get(), MF_MT_FRAME_SIZE, &w, &h));
        check(MFGetAttributeRatio(mt.Get(), MF_MT_FRAME_RATE, &num, &den));
        if (laser && subtype==MFVideoFormat_MJPG && w==1280 && h==1024 && num==30*den) mode=mt;
        if (!laser && subtype.Data1 == MAKEFOURCC('Y','1','6',' ')) {
            if (!read) printf("INSPIRE 2   Y16   %u x %u   %g fps\n",w,h,double(num)/den);
            if (w==640 && h==height && num==15*den) mode=mt;
        }
    }
    if (!mode) throw std::runtime_error(laser?"Stereo laser mode unavailable.":"Expected Y16 mode unavailable.");
    std::unique_ptr<Controller> control;
    if (scan || info) control=std::make_unique<Controller>();
    if (read) {
        check(reader->SetCurrentMediaType(stream, nullptr, mode.Get()));
#ifndef EMBEDDED
        _setmode(_fileno(stdout), _O_BINARY);
#endif
        bool started=false;
#ifndef EMBEDDED
        ULONGLONG end=GetTickCount64()+190000;
#endif
        // The native capture owner controls elapsed time and data limits.
        for (unsigned i=0; live || i<(scan?70u:30u); ++i) {
            if (live) {
#ifdef EMBEDDED
                if(cancelled()) break;
#else
                if(GetTickCount64()>=end)break;
                DWORD waiting=0;
                if (!PeekNamedPipe(GetStdHandle(STD_INPUT_HANDLE),nullptr,0,nullptr,&waiting,nullptr) || waiting) break;
#endif
            }
            DWORD flags=0;
            ComPtr<IMFSample> sample;
            check(reader->ReadSample(stream, 0, nullptr, &flags, nullptr, &sample));
            if (flags & (MF_SOURCE_READERF_ERROR|MF_SOURCE_READERF_ENDOFSTREAM|MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED)) break;
            if (!sample) continue;
            if (scan && !started) {
                if (laser) control->laser(laser==2);
                else control->fullField();
                started=true;
            }
            ComPtr<IMFMediaBuffer> buf;
            check(sample->ConvertToContiguousBuffer(&buf));
            BYTE *bytes=nullptr;
            DWORD n=0;
            check(buf->Lock(&bytes, nullptr, &n));
#ifdef EMBEDDED
            deliver(bytes,n);
            bool sent=true;
#else
            bool sent=laser ? (fwrite(&n,4,1,stdout)==1 && fwrite(bytes,1,n,stdout)==n)
                            : (n==640*height*2 && fwrite(bytes, 1, n, stdout)==n);
#endif
            check(buf->Unlock());
            if (!laser && n!=640*height*2) throw std::runtime_error("Unexpected Y16 length.");
            if (!sent) break;
        }
    }
    if(scan && control && control->active)control->pause();
    control.reset();
    reader.Reset();
    src.Reset();
    found->ShutdownObject();
}

#ifndef EMBEDDED
int main(int argc, char **argv) {
    try {
        check(CoInitializeEx(nullptr, COINIT_MULTITHREADED));
        check(MFStartup(MF_VERSION));
        std::string opt=argc==2 ? argv[1] : "";
        bool live=opt=="--live" || opt=="--live-alt";
        int laser=(opt=="--laser" || opt=="--live") ? 1 : (opt=="--alternate" || opt=="--live-alt") ? 2 : 0;
        bool scan=opt=="--scan" || opt=="--pair" || laser;
        camera(opt=="--read" || scan,scan,opt=="--info",opt=="--pair" ? 1024 : 512,laser,live);
        MFShutdown();
        CoUninitialize();
        return 0;
    } catch (HRESULT hr) {
        fprintf(stderr,"Media Foundation error 0x%08lx\n",static_cast<unsigned long>(hr));
    } catch (const std::exception& e) {
        fprintf(stderr,"%s\n", e.what());
    }
    return 1;
}
#endif
